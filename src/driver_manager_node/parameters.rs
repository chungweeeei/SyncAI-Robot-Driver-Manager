use rclrs::*;
use std::error::Error;
use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use std::time::Duration;

use super::health::Thresholds;

/// The message type on the monitor's lidar topic: what decides which subscription is made.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LidarMsgType {
    /// `livox_ros_driver2/CustomMsg`: the Livox driver in the nav and mapping sessions (G23)
    Livox,
    /// `sensor_msgs/PointCloud2`: the Lynx M20's vendor stack (`/LIDAR/POINTS_UDP`)
    PointCloud2,
}

impl LidarMsgType {
    pub fn parse(value: &str) -> Result<Self, String> {
        match value {
            "livox" => Ok(Self::Livox),
            "pointcloud2" => Ok(Self::PointCloud2),
            other => Err(format!(
                "invalid monitor_lidar_type '{other}' (livox or pointcloud2)"
            )),
        }
    }
}

/// The sensor monitor's report period, per-stream timeouts (seconds) and the lidar topics it
/// counts. Read once when the monitor starts, so they are read-only.
///
/// The topics are parameters because the robots publish them differently: the G23's Livox
/// driver publishes `livox/lidar` (CustomMsg) and `livox/imu` under `/<robot_id>`, while the
/// M20's vendor stack publishes `/LIDAR/POINTS_UDP` (PointCloud2) and `/IMU` with no namespace
/// at all, so its params file gives absolute names.
pub struct MonitorConfig {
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

impl MonitorConfig {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        let seconds = |name: &str, default: f64, description: &str| {
            node.declare_parameter(name)
                .default(default)
                // A zero period would spin the monitor thread; a zero timeout would read every
                // stream as STALE between two messages
                .range(ParameterRange {
                    lower: Some(0.1),
                    upper: None,
                    step: None,
                })
                .description(description)
                .read_only()
        };
        let text = |name: &str, default: &str, description: &str| {
            node.declare_parameter(name)
                .default(Arc::from(default))
                .description(description)
                .read_only()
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
                "seconds without image_raw/compressed before the camera reads STALE",
            )?,
            command_idle: seconds(
                "monitor_command_idle",
                1.0,
                "seconds without a sent command before the command link reads IDLE",
            )?,
            lidar_topic: text(
                "monitor_lidar_topic",
                "livox/lidar",
                "lidar cloud topic the monitor counts (relative = under /<robot_id>)",
            )?,
            lidar_type: text(
                "monitor_lidar_type",
                "livox",
                "message type on monitor_lidar_topic: livox (CustomMsg) or pointcloud2",
            )?,
            imu_topic: text(
                "monitor_imu_topic",
                "livox/imu",
                "lidar IMU topic (sensor_msgs/Imu) the monitor counts",
            )?,
        })
    }

    /// Fails on an unknown type, so a typo stops the node at startup rather than leaving the
    /// lidar row at NO DATA for a reason nobody can see
    pub fn lidar_type(&self) -> Result<LidarMsgType, String> {
        LidarMsgType::parse(&self.lidar_type.get())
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

/// Which robot this node drives (which `driver::RobotDriver`): `"g23"` (default) or `"m20"`. Read once at
/// startup, since it decides which sockets and threads exist.
pub struct RobotProtocol {
    pub value: ReadOnlyParameter<Arc<str>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    G23,
    M20,
}

impl RobotProtocol {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        Ok(Self {
            value: node
                .declare_parameter("robot_protocol")
                .default(Arc::from("g23"))
                .description("robot to drive: g23 or m20")
                .read_only()?,
        })
    }

    pub fn protocol(&self) -> Result<Protocol, Box<dyn Error>> {
        match &*self.value.get() {
            "g23" => Ok(Protocol::G23),
            "m20" => Ok(Protocol::M20),
            other => Err(format!("invalid robot_protocol '{other}' (g23 or m20)").into()),
        }
    }
}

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
