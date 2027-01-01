use std::io;
use std::net::UdpSocket;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::Int32MultiArray;
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::super::LOG_THROTTLE;
use super::super::battery::{self, Battery};
use super::super::concurrency::BackgroundThread;
use super::super::health::SensorHealth;
use super::super::udp;
use super::protocol::{self, JOINT_NAMES, NUM_DOF, Sections, Telemetry};

// motor_states arrives at the controller's telemetry rate, ~200 Hz, and every subscriber pays to
// deserialise each message. motor_states_low_rate (20 Hz) is for those that only show it:
// syncai_robot_state (1 Hz RobotState) and the backend's 3D model.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);

/// The topics a G23's telemetry goes out on
struct Publishers {
    imu: Publisher<IMUState>,
    motor_states: Publisher<MotorStates>,
    // `motor_states` thinned to MOTOR_STATES_LOW_RATE_PERIOD
    motor_states_low_rate: Publisher<MotorStates>,
    battery_state: Publisher<BatteryState>,
    // data[0] = policy state, data[1] = motion state (see RobotLowLevelMode.msg in syncai_common)
    mode: Publisher<Int32MultiArray>,
}

impl Publishers {
    fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            imu: node.create_publisher("imu".sensor_data_qos())?,
            motor_states: node.create_publisher("motor_states".sensor_data_qos())?,
            // Same QoS as motor_states, so a subscriber moves over by changing only the name
            motor_states_low_rate: node
                .create_publisher("motor_states_low_rate".sensor_data_qos())?,
            battery_state: battery::create_battery_state(node)?,
            // Reliable: syncai_robot_state subscribes to `mode` as reliable, which a best-effort
            // publisher would not match
            mode: node.create_publisher("mode".keep_last(10))?,
        })
    }
}

/// Starts the telemetry receive thread, which owns the telemetry socket and the publisher:
/// dropping the handle stops and joins it, which also closes the socket.
pub fn spawn(
    socket: UdpSocket,
    publisher: TelemetryPublisher,
    health: Arc<SensorHealth>,
    logger: Logger,
) -> io::Result<BackgroundThread> {
    socket.set_read_timeout(Some(udp::RECV_TIMEOUT))?;
    let mut telemetry = TelemetryLoop {
        publisher,
        health,
        logger,
    };
    BackgroundThread::spawn("telemetry", move |running| telemetry.run(&socket, running))
}

struct TelemetryLoop {
    publisher: TelemetryPublisher,
    health: Arc<SensorHealth>,
    logger: Logger,
}

impl TelemetryLoop {
    fn run(&mut self, socket: &UdpSocket, running: &AtomicBool) {
        // A UDP datagram is at most 65507 bytes
        let mut buf = vec![0u8; 65_507];

        while running.load(Ordering::Relaxed) {
            let Some((n, from)) = udp::receive(socket, &mut buf, &self.logger, "[Telemetry]")
            else {
                continue;
            };

            // Counted whether or not any section parses: an arriving datagram is the proof that
            // the UDP link is alive, and the monitor's table shows it with its source address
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
                Some(Telemetry::Battery(battery)) => self.publisher.publish_battery(&battery),
                Some(Telemetry::Sections(sections)) => self.publisher.publish_sections(&sections),
                None => {}
            }
        }
    }
}

/// Publishes a G23's telemetry, whichever protocol it arrived in (`g23_sim` uses it too)
pub struct TelemetryPublisher {
    publishers: Publishers,
    clock: Clock,
    logger: Logger,
    // When the next motor_states_low_rate message is due (None: send the next one)
    low_rate_due: Option<Instant>,
}

impl TelemetryPublisher {
    pub fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            publishers: Publishers::create(node)?,
            clock: node.get_clock(),
            logger: node.logger().clone(),
            low_rate_due: None,
        })
    }

    pub fn publish_battery(&self, battery: &Battery) {
        let msg = battery::battery_state_msg(battery, battery::stamp_now(&self.clock));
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

    pub fn publish_sections(&mut self, s: &Sections) {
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
                    // `as` truncates toward zero and saturates; the message field is i8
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
    fn low_rate_is_due(&mut self) -> bool {
        let now = Instant::now();
        let next = match self.low_rate_due {
            Some(due) if now < due => return false,
            Some(due) if now - due < MOTOR_STATES_LOW_RATE_PERIOD => due,
            _ => now,
        };
        self.low_rate_due = Some(next + MOTOR_STATES_LOW_RATE_PERIOD);
        true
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
}
