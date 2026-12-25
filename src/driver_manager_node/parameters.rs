use rclrs::*;
use std::error::Error;
use std::net::{IpAddr, SocketAddr};
use std::str::FromStr;
use std::sync::Arc;
use std::time::Duration;

use super::health::Thresholds;

/// `robot_protocol`: which robot this node drives, `"g23"` (default), `"m20"` or `"lite3"`.
/// Read-only and declared first, because it decides everything else that exists: which
/// `RobotDriver`, which sockets and threads, and which parameters.
///
/// Only the robot's own parameters are declared (its `parameters.rs`), so `ros2 param list` on
/// an M20 shows no `telemetry_*` / `command_*` / `scale_*`. A parameter is undeclared when
/// its handle drops, which is why every parameters struct is kept for the node's life even
/// when it is read only once.
pub struct RobotProtocol {
    pub value: ReadOnlyParameter<Arc<str>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    G23,
    M20,
    Lite3,
}

impl FromStr for Protocol {
    type Err = String;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "g23" => Ok(Self::G23),
            "m20" => Ok(Self::M20),
            "lite3" => Ok(Self::Lite3),
            other => Err(format!(
                "invalid robot_protocol '{other}' (g23, m20 or lite3)"
            )),
        }
    }
}

impl RobotProtocol {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        Ok(Self {
            value: read_only_text(
                node,
                "robot_protocol",
                "g23",
                "robot to drive: g23, m20 or lite3",
            )?,
        })
    }

    pub fn protocol(&self) -> Result<Protocol, String> {
        self.value.get().parse()
    }
}

/// The message type on the monitor's lidar topic: what decides which subscription is made.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LidarMsgType {
    /// `livox_ros_driver2/CustomMsg`: the G23's Livox driver in the nav and mapping sessions
    Livox,
    /// `sensor_msgs/PointCloud2`: Point-LIO's `body_cloud`, what the M20's row reads
    PointCloud2,
}

impl FromStr for LidarMsgType {
    type Err = String;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "livox" => Ok(Self::Livox),
            "pointcloud2" => Ok(Self::PointCloud2),
            other => Err(format!(
                "invalid monitor_lidar_type '{other}' (livox or pointcloud2)"
            )),
        }
    }
}

/// Where the monitor's lidar comes from (`monitor_lidar_*` / `monitor_imu_topic`)
pub struct LidarTopics {
    pub cloud: Arc<str>,
    pub cloud_type: LidarMsgType,
    pub imu: Arc<str>,
}

/// The sensor monitor's report period, per-stream timeouts (seconds) and the lidar topics it
/// counts. Read once when the monitor starts, so they are read-only.
///
/// The topics are parameters because each robot's lidar is published differently; the values
/// and the reasons are in `params/models/<robot_model>.yaml`.
pub struct MonitorParameters {
    pub report_period: ReadOnlyParameter<f64>,
    pub telemetry_timeout: ReadOnlyParameter<f64>,
    pub lidar_timeout: ReadOnlyParameter<f64>,
    pub imu_timeout: ReadOnlyParameter<f64>,
    pub camera_timeout: ReadOnlyParameter<f64>,
    pub command_idle: ReadOnlyParameter<f64>,
    pub lidar_topic: ReadOnlyParameter<Arc<str>>,
    pub lidar_type: ReadOnlyParameter<Arc<str>>,
    pub imu_topic: ReadOnlyParameter<Arc<str>>,
}

impl MonitorParameters {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        // A zero period would spin the monitor thread; a zero timeout would read every stream
        // as STALE between two messages
        let seconds = |name: &str, default: f64, description: &str| {
            read_only_at_least(node, name, default, 0.1, description)
        };

        Ok(Self {
            report_period: seconds(
                "monitor_report_period",
                5.0,
                "seconds between two sensor status tables on stdout",
            )?,
            telemetry_timeout: seconds(
                "monitor_telemetry_timeout",
                1.0,
                "seconds without a telemetry datagram before telemetry reads STALE",
            )?,
            lidar_timeout: seconds(
                "monitor_lidar_timeout",
                0.5,
                "seconds without a lidar cloud before the lidar reads STALE",
            )?,
            imu_timeout: seconds(
                "monitor_imu_timeout",
                0.2,
                "seconds without an IMU message before the imu reads STALE",
            )?,
            camera_timeout: seconds(
                "monitor_camera_timeout",
                1.0,
                "seconds without an image from a camera before that camera reads STALE",
            )?,
            command_idle: seconds(
                "monitor_command_idle",
                1.0,
                "seconds without a sent command before the command link reads IDLE",
            )?,
            lidar_topic: read_only_text(
                node,
                "monitor_lidar_topic",
                "livox/lidar",
                "lidar cloud topic the monitor counts (relative = under /<robot_id>)",
            )?,
            lidar_type: read_only_text(
                node,
                "monitor_lidar_type",
                "livox",
                "message type on monitor_lidar_topic: livox (CustomMsg) or pointcloud2",
            )?,
            imu_topic: read_only_text(
                node,
                "monitor_imu_topic",
                "livox/imu",
                "lidar IMU topic (sensor_msgs/Imu) the monitor counts",
            )?,
        })
    }

    /// Fails on an unknown `monitor_lidar_type`, so a typo stops the node at startup rather than
    /// leaving the lidar row at NO DATA for a reason nobody can see
    pub fn lidar_topics(&self) -> Result<LidarTopics, String> {
        Ok(LidarTopics {
            cloud: self.lidar_topic.get(),
            cloud_type: self.lidar_type.get().parse()?,
            imu: self.imu_topic.get(),
        })
    }

    pub fn report_period(&self) -> Duration {
        Duration::from_secs_f64(self.report_period.get())
    }

    pub fn thresholds(&self) -> Thresholds {
        let seconds = |p: &ReadOnlyParameter<f64>| Duration::from_secs_f64(p.get());
        Thresholds {
            telemetry_timeout: seconds(&self.telemetry_timeout),
            lidar_timeout: seconds(&self.lidar_timeout),
            imu_timeout: seconds(&self.imu_timeout),
            camera_timeout: seconds(&self.camera_timeout),
            command_idle: seconds(&self.command_idle),
        }
    }
}

// What the parameter sets declare the same way. All read-only: each is read once, to
// open a socket or start a thread, and changing it afterwards would do nothing.

pub fn read_only_text(
    node: &Node,
    name: &str,
    default: &str,
    description: &str,
) -> Result<ReadOnlyParameter<Arc<str>>, DeclarationError> {
    node.declare_parameter(name)
        .default(Arc::from(default))
        .description(description)
        .read_only()
}

/// A UDP port, 0-65535 (a ROS integer parameter is an i64)
pub fn read_only_port(
    node: &Node,
    name: &str,
    default: u16,
    description: &str,
) -> Result<ReadOnlyParameter<i64>, DeclarationError> {
    node.declare_parameter(name)
        .default(i64::from(default))
        .range(ParameterRange {
            lower: Some(0),
            upper: Some(i64::from(u16::MAX)),
            ..Default::default()
        })
        .description(description)
        .read_only()
}

/// A number of at least `min`, with no upper bound
pub fn read_only_at_least(
    node: &Node,
    name: &str,
    default: f64,
    min: f64,
    description: &str,
) -> Result<ReadOnlyParameter<f64>, DeclarationError> {
    node.declare_parameter(name)
        .default(default)
        .range(ParameterRange {
            lower: Some(min),
            ..Default::default()
        })
        .description(description)
        .read_only()
}

/// `name` is the parameter pair's prefix (`<name>_ip`, `<name>_port`), for the error
pub fn socket_addr(name: &str, ip: &str, port: i64) -> Result<SocketAddr, Box<dyn Error>> {
    let ip: IpAddr = ip
        .parse()
        .map_err(|e| format!("invalid {name}_ip '{ip}': {e}"))?;
    let port = u16::try_from(port).map_err(|e| format!("invalid {name}_port {port}: {e}"))?;
    Ok(SocketAddr::new(ip, port))
}

#[cfg(test)]
#[path = "tests/parameters.rs"]
mod tests;
