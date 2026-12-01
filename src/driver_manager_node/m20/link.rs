use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use rclrs::*;
use ros_env::std_msgs::msg::UInt8;
use ros_env::syncai_common::msg::{DriverFault, DriverStatus};

use super::super::LOG_THROTTLE;
use super::super::battery::stamp_now;
use super::super::concurrency::{BackgroundThread, lock};
use super::super::driver::RobotDriver;
use super::super::health::SensorHealth;
use super::super::udp::{self, RECV_TIMEOUT};
use super::protocol as m20;
use super::status::Report;

// The manual recommends 20 Hz for axis commands (1.2.5)
const SEND_PERIOD: Duration = Duration::from_millis(50);
// The manual asks for >= 1 Hz; 2 Hz survives one lost datagram. The robot reports its status
// to whichever address:port keeps sending these, so the heartbeat is also what makes the
// receive side work.
const HEARTBEAT_PERIOD: Duration = Duration::from_millis(500);
// UDP is lossy and a lost stop leaves the robot walking, so every stop goes out this many times
// (the backend's teleop repeats its stops the same way)
const STOP_REPEATS: u8 = 3;
// Six of the robot's 2 Hz reports missed in a row. Longer than the monitor's STALE (which only
// colours a log row): `driver_status` readers act on this one.
const LINK_TIMEOUT: Duration = Duration::from_secs(3);

/// `driver_status` and the clock its samples are stamped with
pub struct DriverStatusOutput {
    pub publisher: Publisher<DriverStatus>,
    pub clock: Clock,
}

/// Where the M20 is and how cmd_vel maps onto its axis command (see `M20Parameters`)
#[derive(Debug, Clone, Copy)]
pub struct M20Config {
    pub target: SocketAddr,
    pub max_vx: f64,
    pub max_vy: f64,
    pub max_wz: f64,
    pub cmd_timeout: Duration,
}

/// The link to a DEEP Robotics Lynx M20: one UDP socket, connected to the robot, used both to
/// send and to receive (the robot reports to the heartbeat's source port).
///
/// Two threads:
/// * `m20_send` (20 Hz): the heartbeat every 500 ms, and the axis command. Unlike the G23 path,
///   which forwards each cmd_vel once and leaves stopping to the controller, this re-sends the
///   newest cmd_vel at the 20 Hz the manual asks for while it is younger than `cmd_timeout`, then
///   sends zero `STOP_REPEATS` times and goes quiet. That is a cmd_vel watchdog the G23 path does
///   not have: the manual does not say what the M20 does when axis commands stop, so a publisher
///   that dies mid-motion must not leave it walking.
/// * `m20_recv`: counts every datagram for the monitor's telemetry row and logs each change of
///   `MotionState`, `Gait` and `Charge` in the basic status report, so a stand, a lie-down, a
///   gait switch or a docking can be checked in the pane. `Charge` is also published, on each
///   change, on `charge_status`, and what the robot says of its own health (motion state,
///   emergency stops, fault codes, whether it is heard at all) on `driver_status`.
///
/// Motion-state commands (stand / lie down / ESTOP) and gait switches are sent from the
/// caller's thread, once: like the G23's motion keys, there is no acknowledgement and no retry.
pub struct M20Link {
    shared: Arc<Shared>,
    // Each stops and joins when the link drops
    _send: BackgroundThread,
    _recv: BackgroundThread,
}

struct Shared {
    socket: UdpSocket,
    config: M20Config,
    next_id: AtomicU16,
    axis: Mutex<AxisState>,
    health: Arc<SensorHealth>,
    /// `charge_status`; None in tests
    charge_status: Option<Publisher<UInt8>>,
    /// `driver_status`; None in tests
    driver_status: Option<DriverStatusOutput>,
    logger: Logger,
}

/// What the send thread owes the axis command, under one lock so that a stand / lie-down can
/// cancel both the command and its trailing stops at once
#[derive(Debug, Default)]
struct AxisState {
    /// The newest cmd_vel as ratios, and when it arrived
    velocity: Option<Velocity>,
    /// Zero commands still to send after the last cmd_vel went stale
    stops_left: u8,
}

#[derive(Debug, Clone, Copy)]
struct Velocity {
    x: f64,
    y: f64,
    yaw: f64,
    received: Instant,
}

impl M20Link {
    pub fn open(
        config: M20Config,
        health: Arc<SensorHealth>,
        charge_status: Option<Publisher<UInt8>>,
        driver_status: Option<DriverStatusOutput>,
        logger: Logger,
    ) -> io::Result<Self> {
        let socket = udp::connect(config.target)?;
        socket.set_read_timeout(Some(RECV_TIMEOUT))?;
        let recv_socket = socket.try_clone()?;

        let shared = Arc::new(Shared {
            socket,
            config,
            next_id: AtomicU16::new(0),
            axis: Mutex::new(AxisState::default()),
            health,
            charge_status,
            driver_status,
            logger,
        });

        // A failed second spawn drops the first handle, which stops and joins its thread
        let send = BackgroundThread::spawn("m20_send", {
            let shared = Arc::clone(&shared);
            move |running| shared.send_loop(running)
        })?;
        let recv = BackgroundThread::spawn("m20_recv", {
            let shared = Arc::clone(&shared);
            move |running| shared.recv_loop(&recv_socket, running)
        })?;
        Ok(Self {
            shared,
            _send: send,
            _recv: recv,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.shared.socket.local_addr()
    }

    /// Sends one motion-state switch (`MotionParam`). The current axis command and its trailing
    /// stops are dropped and one zero sent first, so the robot is not still being driven while it
    /// stands up, lies down or emergency-stops. The socket and the send thread are left as they
    /// are for every switch, the soft emergency stop included: a cmd_vel after it is forwarded
    /// again, as on the G23, where only the safety lock drops it.
    /// Standing also re-sends Regular mode first: axis commands are honoured only in it, and the
    /// robot's remote or app may have switched it since this node started.
    pub fn set_motion_state(&self, param: i32) {
        *self.shared.axis() = AxisState::default();
        self.shared.send(m20::AXIS, &m20::axis_items(0.0, 0.0, 0.0));
        if param == m20::MOTION_PARAM_STAND {
            self.shared.send(
                m20::USAGE_MODE,
                &m20::usage_mode_items(m20::USAGE_MODE_REGULAR),
            );
        }
        self.shared
            .send(m20::MOTION_STATE, &m20::motion_state_items(param));
    }

    /// Sends one gait switch (`GaitParam`), once, with no acknowledgement: the receive thread
    /// logs the `Gait` the robot then reports. The axis command is left alone — unlike a stand
    /// or lie-down, a gait switch is not a reason to stop, and the controllers' stair mode
    /// already stands still before it asks for one.
    pub fn set_gait(&self, param: i32) {
        self.shared.send(m20::GAIT, &m20::gait_items(param));
    }
}

/// The M20 behind the ROS interface. It answers the G23's own keys and modes where it has a
/// meaning for them, so a caller written for the G23 drives it unchanged, and refuses the rest
/// rather than guess.
impl RobotDriver for M20Link {
    /// The send thread forwards it at 20 Hz until it is `cmd_timeout` old
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        let c = &self.shared.config;
        let velocity = Velocity {
            x: m20::velocity_ratio(vx, c.max_vx),
            y: m20::velocity_ratio(vy, c.max_vy),
            yaw: m20::velocity_ratio(wz, c.max_wz),
            received: Instant::now(),
        };
        self.shared.axis().velocity = Some(velocity);
    }

    /// "0" stand, "2" lie down, "4" ESTOP (`m20::motion_param_for_key`); the G23's locomotion,
    /// damping and MPC keys have no M20 counterpart
    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        let param = m20::motion_param_for_key(key).ok_or_else(|| {
            format!("Motion key '{key}' is not supported on the M20 (0 stand, 2 lie down, 4 ESTOP)")
        })?;
        self.set_motion_state(param);
        Ok(())
    }

    /// A gait switch: 0 the flat (Basic) gait, 1 the stair gait (`m20::gait_param_for_policy`)
    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        let param = m20::gait_param_for_policy(mode).ok_or_else(|| {
            format!("Policy mode {mode} is not supported on the M20 (0 flat, 1 stairs)")
        })?;
        self.set_gait(param);
        Ok(format!("Gait switch sent (GaitParam {param:#06x})"))
    }

    /// A gait switch changes how the robot moves, so the lock holds it back like a motion key.
    ///
    /// `reset_safety` is left at its default: the M20's protocol has no counterpart of the G23's
    /// RESET_SAFETY, so releasing the lock sends the M20 nothing. Engaging it sends nothing
    /// either; a cmd_vel already being re-sent stops by itself `cmd_timeout` later, since the
    /// lock drops every cmd_vel after it.
    fn locks_policy_mode(&self) -> bool {
        true
    }
}

impl Shared {
    fn axis(&self) -> MutexGuard<'_, AxisState> {
        lock(&self.axis)
    }

    fn send(&self, kind: (u32, u32), items: &str) {
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let asdu = m20::asdu(kind, &m20::timestamp(secs), items);
        // Wraps at 65 535 back to 0, as the manual specifies
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        let Some(packet) = m20::packet(id, &asdu) else {
            log_error!(&self.logger, "[M20] ASDU too long to send: {asdu}");
            return;
        };
        let result = self.socket.send(&packet);
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[M20] send {kind:?} to {} failed: {e}",
                self.config.target,
            );
        }
    }

    /// Latched, so a reader that starts mid-docking gets the current phase. A value that does not
    /// fit a u8 is not one the manual defines; it is logged above and not published.
    fn publish_charge(&self, charge: i64) {
        let Some(publisher) = &self.charge_status else {
            return;
        };
        let Ok(data) = u8::try_from(charge) else {
            log_warn!(
                &self.logger,
                "[M20] Charge {charge} is not a u8; not published"
            );
            return;
        };
        if let Err(e) = publisher.publish(UInt8 { data }) {
            log_error!(&self.logger, "[M20] publish charge_status failed: {e}");
        }
    }

    /// Latched like `charge_status`. `syncai_robot_state` latches ERROR on what this carries, so
    /// a fault is also logged here, where the pane shows it beside the motion state.
    fn publish_driver_status(&self, before: &Report, report: &Report) {
        for error in report.errors.iter().filter(|e| !before.errors.contains(e)) {
            log_warn!(
                &self.logger,
                "[M20] fault {:#06x} ({}), component {:#x}",
                error.code,
                m20::error_name(error.code),
                error.component,
            );
        }
        for error in before.errors.iter().filter(|e| !report.errors.contains(e)) {
            log_info!(
                &self.logger,
                "[M20] fault {:#06x} ({}) cleared",
                error.code,
                m20::error_name(error.code),
            );
        }
        if report.hard_estop != before.hard_estop {
            log_warn!(
                &self.logger,
                "[M20] hard emergency stop {}",
                if report.hard_estop {
                    "pressed"
                } else {
                    "released"
                },
            );
        }
        if report.link_alive != before.link_alive && before.is_complete() {
            log_warn!(
                &self.logger,
                "[M20] {}",
                if report.link_alive {
                    "the robot is reporting again"
                } else {
                    "no report from the robot for 3 s: driver_status keeps its last word"
                },
            );
        }

        let Some(output) = &self.driver_status else {
            return;
        };
        if !report.is_complete() {
            return;
        }
        let motion_state = report.motion_state.unwrap_or_default();
        let msg = DriverStatus {
            stamp: stamp_now(&output.clock),
            link_alive: report.link_alive,
            // A state outside i32 is not one the robot has; -1 names none
            motion_state: i32::try_from(motion_state).unwrap_or(-1),
            motion_state_name: m20::motion_state_name(motion_state).to_owned(),
            soft_estop: report.soft_estop(),
            hard_estop: report.hard_estop,
            faults: report
                .errors
                .iter()
                .map(|error| DriverFault {
                    code: error.code,
                    component: error.component,
                    severity: if m20::error_is_warning(error.code) {
                        DriverFault::WARNING
                    } else {
                        DriverFault::PROTECTION
                    },
                    name: m20::error_name(error.code).to_owned(),
                })
                .collect(),
        };
        if let Err(e) = output.publisher.publish(msg) {
            log_error!(&self.logger, "[M20] publish driver_status failed: {e}");
        }
    }

    fn send_loop(&self, running: &AtomicBool) {
        let mut next_heartbeat = Instant::now();
        let mut regular_mode_sent = false;

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();

            if now >= next_heartbeat {
                self.send(m20::HEARTBEAT, &m20::heartbeat_items());
                next_heartbeat = now + HEARTBEAT_PERIOD;
                // Once, right after the first heartbeat (the vendor's own teleop does the same):
                // without Regular mode the robot ignores axis commands
                if !regular_mode_sent {
                    self.send(
                        m20::USAGE_MODE,
                        &m20::usage_mode_items(m20::USAGE_MODE_REGULAR),
                    );
                    regular_mode_sent = true;
                }
            }

            // Decided under the lock, sent outside it, so cmd_vel never waits on a send
            let items = {
                let mut axis = self.axis();
                let velocity = axis.velocity;
                match velocity {
                    Some(v) if now.duration_since(v.received) <= self.config.cmd_timeout => {
                        axis.stops_left = STOP_REPEATS;
                        Some(m20::axis_items(v.x, v.y, v.yaw))
                    }
                    _ if axis.stops_left > 0 => {
                        axis.stops_left -= 1;
                        Some(m20::axis_items(0.0, 0.0, 0.0))
                    }
                    _ => None,
                }
            };
            if let Some(items) = items {
                self.send(m20::AXIS, &items);
            }

            thread::sleep(SEND_PERIOD);
        }
    }

    fn recv_loop(&self, socket: &UdpSocket, running: &AtomicBool) {
        let mut buf = [0u8; 65_535];
        let mut last_state: Option<i64> = None;
        let mut last_gait: Option<i64> = None;
        let mut last_charge: Option<i64> = None;
        let mut report = Report::default();
        let mut last_heard = Instant::now();

        while running.load(Ordering::Relaxed) {
            let received = match socket.recv(&mut buf) {
                Ok(n) => Some(n),
                Err(e) if udp::is_timeout(&e) => None,
                Err(e) => {
                    // ECONNREFUSED on a connected UDP socket: nothing listens at the target yet
                    log_warn!(
                        self.logger.throttle(LOG_THROTTLE),
                        "[M20] receive from {} failed: {e}",
                        self.config.target,
                    );
                    thread::sleep(RECV_TIMEOUT);
                    None
                }
            };

            let asdu = received.and_then(|n| m20::parse_packet(&buf[..n]));
            if received.is_some() {
                self.health
                    .record_telemetry(self.config.target, asdu.is_none());
            }
            let Some(asdu) = asdu else {
                if last_heard.elapsed() > LINK_TIMEOUT {
                    let before = report.clone();
                    if report.link_lost() {
                        self.publish_driver_status(&before, &report);
                    }
                }
                continue;
            };
            last_heard = Instant::now();
            let before = report.clone();
            if report.accept(asdu) {
                self.publish_driver_status(&before, &report);
            }
            if let Some(state) = m20::reported_motion_state(asdu) {
                if last_state != Some(state) {
                    log_info!(
                        &self.logger,
                        "[M20] MotionState {state} ({})",
                        m20::motion_state_name(state),
                    );
                    last_state = Some(state);
                }
            }
            // How a set_policy_mode is checked: the robot's own word for the gait it is in
            if let Some(gait) = m20::reported_gait(asdu) {
                if last_gait != Some(gait) {
                    log_info!(&self.logger, "[M20] Gait {gait} ({})", m20::gait_name(gait));
                    last_gait = Some(gait);
                }
            }
            if let Some(charge) = m20::reported_charge(asdu) {
                if last_charge != Some(charge) {
                    log_info!(
                        &self.logger,
                        "[M20] Charge {charge} ({})",
                        m20::charge_name(charge),
                    );
                    self.publish_charge(charge);
                    last_charge = Some(charge);
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "tests/link.rs"]
mod tests;
