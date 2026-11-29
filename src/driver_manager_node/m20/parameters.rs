use rclrs::*;
use std::error::Error;
use std::sync::Arc;
use std::time::Duration;

use super::super::parameters::socket_addr;
use super::link::M20Config;

/// The Lynx M20's endpoint and how cmd_vel maps onto its axis command. Declared only when
/// `robot_protocol` is `m20`, as `G23Parameters` / `VelocityScale` only when it is `g23`.
///
/// The axis command is a fraction of the gait's maximum speed per axis, not a velocity, so
/// `max_*` are those maxima in cmd_vel's units. None of them is measured: the defaults sit
/// above any speed the M20 is likely to reach in its basic gait, so a command maps to a smaller
/// fraction than it should, never a larger one. Calibrate them the way the G23's `scale_*` were.
pub struct M20Parameters {
    pub motion_host_ip: ReadOnlyParameter<Arc<str>>,
    pub motion_host_port: ReadOnlyParameter<i64>,
    pub max_vx: ReadOnlyParameter<f64>,
    pub max_vy: ReadOnlyParameter<f64>,
    pub max_wz: ReadOnlyParameter<f64>,
    pub cmd_timeout: ReadOnlyParameter<f64>,
    pub battery_topic: ReadOnlyParameter<Arc<str>>,
}

impl M20Parameters {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        let positive = |name: &str, default: f64, description: &str| {
            node.declare_parameter(name)
                .default(default)
                .range(ParameterRange {
                    lower: Some(0.05),
                    upper: None,
                    step: None,
                })
                .description(description)
                .read_only()
        };
        Ok(Self {
            motion_host_ip: node
                .declare_parameter("motion_host_ip")
                .default(Arc::from("10.21.31.103"))
                .description("Lynx M20 motion host address (its UDP protocol server)")
                .read_only()?,
            motion_host_port: node
                .declare_parameter("motion_host_port")
                .default(30000)
                .range(ParameterRange {
                    lower: Some(0),
                    upper: Some(i64::from(u16::MAX)),
                    step: None,
                })
                .description("Lynx M20 UDP protocol port")
                .read_only()?,
            max_vx: positive(
                "max_vx",
                2.0,
                "Lynx M20: m/s that maps to a full-scale forward axis command (unmeasured)",
            )?,
            max_vy: positive(
                "max_vy",
                1.0,
                "Lynx M20: m/s that maps to a full-scale lateral axis command (unmeasured)",
            )?,
            max_wz: positive(
                "max_wz",
                2.0,
                "Lynx M20: rad/s that maps to a full-scale yaw axis command (unmeasured)",
            )?,
            cmd_timeout: positive(
                "cmd_timeout",
                0.3,
                "seconds a cmd_vel is re-sent at 20 Hz before the M20 is sent a stop",
            )?,
            // Absolute for the same reason as the monitor's M20 topics: the vendor's stack
            // publishes it with no namespace
            battery_topic: node
                .declare_parameter("battery_topic")
                .default(Arc::from("/BATTERY_DATA"))
                .description(
                    "Lynx M20: the vendor's drdds/msg/BatteryData topic, re-published as \
                     battery_state",
                )
                .read_only()?,
        })
    }

    pub fn config(&self) -> Result<M20Config, Box<dyn Error>> {
        Ok(M20Config {
            target: socket_addr(
                "motion_host",
                &self.motion_host_ip.get(),
                self.motion_host_port.get(),
            )?,
            max_vx: self.max_vx.get(),
            max_vy: self.max_vy.get(),
            max_wz: self.max_wz.get(),
            cmd_timeout: Duration::from_secs_f64(self.cmd_timeout.get()),
        })
    }
}
