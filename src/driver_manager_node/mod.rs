mod battery;
mod concurrency;
mod driver;
mod g23;
mod g23_sim;
mod health;
mod lite3;
mod m20;
mod monitor;
mod parameters;
mod safety;
mod service;
mod subscriber;
mod udp;
mod velocity_hold;

use std::any::Any;
use std::error::Error;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;

use concurrency::BackgroundThread;
use health::SensorHealth;
use monitor::SensorSubscriptions;
use parameters::{MonitorParameters, Protocol, RobotProtocol};
use safety::SafetyLock;
use service::{ServiceContext, Services};
use subscriber::{CmdVelContext, Subscribers};

/// How often a warning that repeats with every failed send, receive or publish is logged
const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// The boundary between ROS 2 and a robot's motion controller: nothing below this node is ROS.
///
/// `robot_protocol` picks the robot, and with it the `RobotDriver` behind cmd_vel and the
/// services. Every socket is opened during construction; if any fails an error is returned, so the
/// node never comes up half-connected.
///
/// An rclrs Worker runs its callbacks one at a time on a thread of its own, and two workers run
/// concurrently; README, "Architecture", has what runs on which.
pub struct DriverManagerNode {
    // Fields drop in declaration order: the monitor thread and the robot's background work go
    // first, so they are stopped before the workers and the node handle are torn down.
    _monitor: BackgroundThread,
    /// Whatever the robot keeps alive besides its driver (`driver::Robot`). The driver itself is
    /// in the cmd_vel and services workers.
    _robot_background: Box<dyn Any>,
    _sensor_subscriptions: SensorSubscriptions,
    _subscribers: Subscribers,
    _services: Services,
    // Parameters are undeclared when their handles drop, so they are kept for the node's life
    _robot_protocol: RobotProtocol,
    _monitor_parameters: MonitorParameters,
    _node: Node,
}

impl DriverManagerNode {
    pub fn new(node: Node) -> Result<Self, Box<dyn Error>> {
        // The protocol first: it decides which robot's parameters are declared at all
        let robot_protocol = RobotProtocol::declare(&node)?;
        let monitor_parameters = MonitorParameters::declare(&node)?;
        let health = Arc::new(SensorHealth::default());

        // The one place that knows which robot this is: everything after it talks to `driver`
        let (driver, robot_background) = match robot_protocol.protocol()? {
            Protocol::G23 => g23::open(&node, &health)?,
            Protocol::G23Sim => g23_sim::open(&node, &health)?,
            Protocol::M20 => m20::open(&node, &health)?,
            Protocol::Lite3 => lite3::open(&node, &health)?,
        };

        let safety = Arc::new(SafetyLock::new(
            safety::create_safety_locked(&node)?,
            node.logger().clone(),
        ));

        let subscribers = Subscribers::create(
            &node,
            CmdVelContext {
                driver: Arc::clone(&driver),
                safety: Arc::clone(&safety),
                logger: node.logger().clone(),
            },
        )?;
        let services = Services::create(
            &node,
            ServiceContext {
                driver,
                safety: Arc::clone(&safety),
                logger: node.logger().clone(),
            },
        )?;

        let lidar_topics = monitor_parameters.lidar_topics()?;
        log_info!(
            node.logger(),
            "[DriverManagerNode] Monitor: lidar {} ({:?}), imu {}",
            lidar_topics.cloud,
            lidar_topics.cloud_type,
            lidar_topics.imu,
        );
        let sensor_subscriptions =
            SensorSubscriptions::create(&node, Arc::clone(&health), &lidar_topics)?;
        let monitor = monitor::spawn(
            health,
            safety,
            monitor_parameters.thresholds(),
            monitor_parameters.report_period(),
            node.logger().clone(),
        )?;

        log_info!(
            node.logger(),
            "[DriverManagerNode] Driver Manager initialized successfully"
        );

        Ok(Self {
            _monitor: monitor,
            _robot_background: robot_background,
            _sensor_subscriptions: sensor_subscriptions,
            _subscribers: subscribers,
            _services: services,
            _robot_protocol: robot_protocol,
            _monitor_parameters: monitor_parameters,
            _node: node,
        })
    }
}
