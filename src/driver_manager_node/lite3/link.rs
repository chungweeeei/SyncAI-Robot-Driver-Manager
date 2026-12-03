use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use rclrs::*;

use super::super::LOG_THROTTLE;
use super::super::concurrency::{BackgroundThread, lock};
use super::super::driver::RobotDriver;
use super::super::health::SensorHealth;
use super::super::udp::{self, RECV_TIMEOUT};
use super::protocol as lite3;

// The robot stops by itself 250 ms after its last motion command; 20 Hz is its asked-for rate
const SEND_PERIOD: Duration = Duration::from_millis(50);
// The robot asks for >= 2 Hz; 5 Hz survives two lost datagrams
const HEARTBEAT_PERIOD: Duration = Duration::from_millis(200);
// UDP is lossy and a lost stop leaves the robot walking, so every stop goes out this many times
const STOP_REPEATS: u8 = 3;

/// Where the Lite3 is, where it reports to, and how long a cmd_vel is held (`Lite3Parameters`)
#[derive(Debug, Clone, Copy)]
pub struct Lite3Config {
    pub target: SocketAddr,
    pub state_addr: SocketAddr,
    pub cmd_timeout: Duration,
}

/// The link to a DEEP Robotics Lite3: a command socket connected to its motion host, and a
/// state socket bound where the robot reports to (its `network.toml`, not our source port).
///
/// Two threads, as the M20's link:
/// * `lite3_send` (20 Hz): the heartbeat, navigation mode once after the first one (velocity
///   commands are taken only in it), and the newest cmd_vel re-sent while younger than
///   `cmd_timeout`, then zero `STOP_REPEATS` times.
/// * `lite3_recv`: counts every state datagram for the monitor's telemetry row. Not parsed yet.
pub struct Lite3Link {
    shared: Arc<Shared>,
    state_addr: SocketAddr,
    _send: BackgroundThread,
    _recv: BackgroundThread,
}

struct Shared {
    socket: UdpSocket,
    config: Lite3Config,
    axis: Mutex<AxisState>,
    health: Arc<SensorHealth>,
    logger: Logger,
}

#[derive(Debug, Default)]
struct AxisState {
    velocity: Option<Velocity>,
    stops_left: u8,
}

#[derive(Debug, Clone, Copy)]
struct Velocity {
    x: f64,
    y: f64,
    yaw: f64,
    received: Instant,
}

impl Lite3Link {
    pub fn open(
        config: Lite3Config,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> io::Result<Self> {
        let socket = udp::connect(config.target)?;
        let state_socket = UdpSocket::bind(config.state_addr)?;
        state_socket.set_read_timeout(Some(RECV_TIMEOUT))?;
        // The address actually bound: a configured port 0 is an ephemeral one
        let state_addr = state_socket.local_addr()?;

        let shared = Arc::new(Shared {
            socket,
            config,
            axis: Mutex::new(AxisState::default()),
            health,
            logger,
        });
        let send = BackgroundThread::spawn("lite3_send", {
            let shared = Arc::clone(&shared);
            move |running| shared.send_loop(running)
        })?;
        let recv = BackgroundThread::spawn("lite3_recv", {
            let shared = Arc::clone(&shared);
            move |running| shared.recv_loop(&state_socket, running)
        })?;
        Ok(Self {
            shared,
            state_addr,
            _send: send,
            _recv: recv,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.shared.socket.local_addr()
    }

    pub fn state_addr(&self) -> SocketAddr {
        self.state_addr
    }
}

/// The Lite3 behind the ROS interface: stand / lie down (one toggle), ESTOP and cmd_vel
impl RobotDriver for Lite3Link {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        self.shared.axis().velocity = Some(Velocity {
            x: vx,
            y: vy,
            yaw: wz,
            received: Instant::now(),
        });
    }

    /// The current cmd_vel and its trailing stops are dropped and one zero sent first, so the
    /// robot is not still driven while it sits, stands or stops. After the toggle, navigation
    /// mode is sent again: whether standing up resets it is not known yet.
    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        let code = lite3::code_for_key(key).ok_or_else(|| {
            format!(
                "Motion key '{key}' is not supported on the Lite3 (0 / 2 stand-sit toggle, 4 ESTOP)"
            )
        })?;
        *self.shared.axis() = AxisState::default();
        for packet in lite3::velocity_commands(0.0, 0.0, 0.0) {
            self.shared.send(&packet);
        }
        self.shared.send(&lite3::simple(code, 0));
        if code == lite3::STAND_SIT {
            self.shared.send(&lite3::simple(lite3::NAV_MODE, 0));
        }
        Ok(())
    }

    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        Err(format!(
            "Policy mode {mode} is not supported on the Lite3 (no gait switch)"
        ))
    }

    /// Nothing is ever sent for a policy mode; held back anyway, as on the M20
    fn locks_policy_mode(&self) -> bool {
        true
    }
}

impl Shared {
    fn axis(&self) -> MutexGuard<'_, AxisState> {
        lock(&self.axis)
    }

    fn send(&self, packet: &[u8]) {
        let result = self.socket.send(packet);
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Lite3] send to {} failed: {e}",
                self.config.target,
            );
        }
    }

    fn send_loop(&self, running: &AtomicBool) {
        let mut next_heartbeat = Instant::now();
        let mut nav_mode_sent = false;

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();

            if now >= next_heartbeat {
                self.send(&lite3::simple(lite3::HEARTBEAT, 0));
                next_heartbeat = now + HEARTBEAT_PERIOD;
                if !nav_mode_sent {
                    self.send(&lite3::simple(lite3::NAV_MODE, 0));
                    nav_mode_sent = true;
                }
            }

            // Decided under the lock, sent outside it, so cmd_vel never waits on a send
            let packets = {
                let mut axis = self.axis();
                match axis.velocity {
                    Some(v) if now.duration_since(v.received) <= self.config.cmd_timeout => {
                        axis.stops_left = STOP_REPEATS;
                        Some(lite3::velocity_commands(v.x, v.y, v.yaw))
                    }
                    _ if axis.stops_left > 0 => {
                        axis.stops_left -= 1;
                        Some(lite3::velocity_commands(0.0, 0.0, 0.0))
                    }
                    _ => None,
                }
            };
            for packet in packets.iter().flatten() {
                self.send(packet);
            }

            thread::sleep(SEND_PERIOD);
        }
    }

    fn recv_loop(&self, socket: &UdpSocket, running: &AtomicBool) {
        let mut buf = [0u8; 2048];
        let mut heard_from: Option<SocketAddr> = None;

        while running.load(Ordering::Relaxed) {
            match socket.recv_from(&mut buf) {
                Ok((_, from)) => {
                    self.health.record_telemetry(from, false);
                    if heard_from != Some(from) {
                        log_info!(&self.logger, "[Lite3] state reports from {from}");
                        heard_from = Some(from);
                    }
                }
                Err(e) if udp::is_timeout(&e) => {}
                Err(e) => {
                    log_warn!(
                        self.logger.throttle(LOG_THROTTLE),
                        "[Lite3] state receive failed: {e}"
                    );
                    thread::sleep(RECV_TIMEOUT);
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "tests/link.rs"]
mod tests;
