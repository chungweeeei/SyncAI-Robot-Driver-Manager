use std::cell::Cell;
use std::io;
use std::net::UdpSocket;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::Int32MultiArray;
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::super::battery::{self, Battery};
use super::super::health::SensorHealth;
use super::super::session::UdpSession;
use super::protocol::{self, JOINT_NAMES, NUM_DOF, Sections, Telemetry};

// Sleeps in the kernel's recv while idle, but wakes every 100 ms to check `running`
const RECV_TIMEOUT: Duration = Duration::from_millis(100);
const LOG_THROTTLE: Duration = Duration::from_secs(1);
// motor_states arrives at the controller's telemetry rate, ~200 Hz, and every subscriber pays
// for each message: syncai_robot_state folds it into a 1 Hz RobotState and the backend into a
// joint pose for the console's 3D model, so both deserialised ~200 messages a second to keep
// one. motor_states_low_rate carries every telemetry joint section that falls due on this
// period (20 Hz) for them; motor_states itself keeps the full rate for anything that needs it.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);

/// What the telemetry thread publishes, all of it the G23's: an M20 has none of these topics but
/// `battery_state`, which its battery forwarder publishes.
pub struct Publishers {
    pub imu: Publisher<IMUState>,
    pub motor_states: Publisher<MotorStates>,
    // `motor_states` thinned to MOTOR_STATES_LOW_RATE_PERIOD for the consumers that only show
    // it: syncai_robot_state (1 Hz RobotState) and the backend's 3D model
    pub motor_states_low_rate: Publisher<MotorStates>,
    pub battery_state: Publisher<BatteryState>,
    // data[0] = policy state, data[1] = motion state (see RobotLowLevelMode.msg in syncai_common)
    pub mode: Publisher<Int32MultiArray>,
}

impl Publishers {
    pub fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            imu: node.create_publisher("imu".sensor_data_qos())?,
            motor_states: node.create_publisher("motor_states".sensor_data_qos())?,
            // Same QoS as motor_states, so a subscriber moves over by changing only the name
            motor_states_low_rate: node
                .create_publisher("motor_states_low_rate".sensor_data_qos())?,
            battery_state: battery::create_battery_state(node)?,
            // Reliable depth 10, same as the C++ version: syncai_robot_state subscribes to
            // `mode` as reliable, which a best-effort publisher would not match
            mode: node.create_publisher("mode".keep_last(10))?,
        })
    }
}

/// Handle to the telemetry receive thread. The thread owns the telemetry socket and the
/// publishers; dropping the handle stops the thread and joins it, which also closes the socket.
pub struct TelemetryWorker {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl TelemetryWorker {
    pub fn spawn(
        session: UdpSession,
        publishers: Publishers,
        health: Arc<SensorHealth>,
        clock: Clock,
        logger: Logger,
    ) -> io::Result<Self> {
        session.socket.set_read_timeout(Some(RECV_TIMEOUT))?;

        let running = Arc::new(AtomicBool::new(true));
        let handle = thread::Builder::new().name("telemetry".into()).spawn({
            let running = Arc::clone(&running);
            let telemetry = TelemetryLoop {
                publishers,
                health,
                clock,
                logger,
                low_rate_due: Cell::new(None),
            };
            move || telemetry.run(&session.socket, &running)
        })?;

        Ok(Self {
            running,
            handle: Some(handle),
        })
    }
}

impl Drop for TelemetryWorker {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

struct TelemetryLoop {
    publishers: Publishers,
    health: Arc<SensorHealth>,
    clock: Clock,
    logger: Logger,
    // When the next motor_states_low_rate message is due (None: send the next one). A Cell
    // because the loop runs on &self; only the telemetry thread ever touches it.
    low_rate_due: Cell<Option<Instant>>,
}

impl TelemetryLoop {
    fn run(&self, socket: &UdpSocket, running: &AtomicBool) {
        // A UDP datagram is at most 65507 bytes
        let mut buf = vec![0u8; 65_507];

        while running.load(Ordering::Relaxed) {
            let (n, from) = match socket.recv_from(&mut buf) {
                Ok(r) => r,
                // Timed out: go back and check `running`
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::Interrupted
                    ) =>
                {
                    continue;
                }
                Err(e) => {
                    log_warn!(
                        self.logger.throttle(LOG_THROTTLE),
                        "[Telemetry] recv failed: {e}"
                    );
                    continue;
                }
            };

            // Counted whether or not any section parses: an arriving datagram is the proof that
            // the UDP link is alive, and the monitor's table shows it (with its source address)
            // in place of the per-second "Received N bytes" line this used to log
            let line = String::from_utf8_lossy(&buf[..n]);
            let (telemetry, warnings) = protocol::parse_telemetry(&line);
            self.health.record_telemetry(from, !warnings.is_empty());
            for warning in &warnings {
                log_warn!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[Telemetry] Skipping {warning}"
                );
            }

            match telemetry {
                Some(Telemetry::Battery(battery)) => self.publish_battery(&battery),
                Some(Telemetry::Sections(sections)) => self.publish_sections(&sections),
                None => {}
            }
        }
    }

    fn publish_battery(&self, battery: &Battery) {
        let msg = battery::battery_state_msg(battery, self.stamp());
        self.publish(&self.publishers.battery_state, msg, "battery_state");

        log_debug!(
            &self.logger,
            "[Telemetry] BMS soc={:.1}% V={:.2} I={:.2} T={:.1}",
            battery.soc,
            battery.voltage,
            battery.current,
            battery.temperature,
        );
    }

    fn publish_sections(&self, s: &Sections) {
        // TODO: nothing acts on a JOINT_TEMP overheat (README, "Known limitations").

        if s.has_imu() {
            let msg = IMUState {
                timestamp: self.timestamp_ns(),
                // Telemetry carries no quaternion, so derive it from RPY; identity when there
                // is no IMU_RPY section
                quaternion: s
                    .rpy
                    .map_or([1.0, 0.0, 0.0, 0.0], protocol::quaternion_from_rpy),
                gyroscope: s.omega.unwrap_or_default(),
                accelerometer: s.acc.unwrap_or_default(),
                rpy: s.rpy.unwrap_or_default(),
                // IMU temperature is not in the telemetry; left at 0
                temperature: 0,
            };
            self.publish(&self.publishers.imu, msg, "imu");
        }

        if s.has_joints() {
            let pick = |values: Option<[f32; NUM_DOF]>, i: usize| values.map_or(0.0, |v| v[i]);
            let states = JOINT_NAMES
                .iter()
                .enumerate()
                .map(|(i, name)| MotorState {
                    name: (*name).into(),
                    q: pick(s.joint_pos, i),
                    dq: pick(s.joint_vel, i),
                    // Telemetry has no acceleration section; left at 0
                    ddq: 0.0,
                    tau_est: pick(s.joint_tau, i),
                    // f32 -> i8 `as` truncates toward zero and saturates at i8::MIN / MAX
                    // (never UB, unlike the C++ static_cast); the message field is i8
                    temperature: pick(s.joint_temp, i) as i8,
                    // Out-of-range codes saturate to u16::MAX instead of wrapping into a
                    // small code that could look valid
                    error: s
                        .joint_err
                        .map_or(0, |v| u16::try_from(v[i]).unwrap_or(u16::MAX)),
                })
                .collect();
            let msg = MotorStates {
                timestamp: self.timestamp_ns(),
                states,
            };
            if self.low_rate_is_due() {
                self.publish(
                    &self.publishers.motor_states_low_rate,
                    msg.clone(),
                    "motor_states_low_rate",
                );
            }
            self.publish(&self.publishers.motor_states, msg, "motor_states");
        }

        if let Some(mode) = s.mode_state {
            let msg = Int32MultiArray {
                data: mode.to_vec(),
                ..Default::default()
            };
            self.publish(&self.publishers.mode, msg, "mode");
        }
    }

    /// Whether this joint section goes out on motor_states_low_rate too. The deadline steps by
    /// whole periods, not from the moment of sending, so jitter in the ~5 ms telemetry spacing
    /// does not stretch every period to the sample after it (below 20 Hz); after a gap longer
    /// than a period (no telemetry) it restarts from now rather than bursting to catch up.
    fn low_rate_is_due(&self) -> bool {
        let now = Instant::now();
        match self.low_rate_due.get() {
            Some(due) if now < due => false,
            Some(due) if now - due < MOTOR_STATES_LOW_RATE_PERIOD => {
                self.low_rate_due
                    .set(Some(due + MOTOR_STATES_LOW_RATE_PERIOD));
                true
            }
            _ => {
                self.low_rate_due
                    .set(Some(now + MOTOR_STATES_LOW_RATE_PERIOD));
                true
            }
        }
    }

    fn publish<T: rosidl_runtime_rs::Message>(
        &self,
        publisher: &Publisher<T>,
        msg: T,
        topic: &str,
    ) {
        if let Err(e) = publisher.publish(msg) {
            log_error!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] publish {topic} failed: {e}"
            );
        }
    }

    /// IMUState / MotorStates timestamps are **nanoseconds** (RobotState uses seconds and
    /// ArtifactState milliseconds; check the unit before doing arithmetic across messages)
    fn timestamp_ns(&self) -> u64 {
        u64::try_from(self.clock.now().nsec).unwrap_or(0)
    }

    fn stamp(&self) -> TimeMsg {
        battery::stamp_now(&self.clock)
    }
}
