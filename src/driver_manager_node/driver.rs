//! What the ROS interface asks of a robot, whichever robot it is.
//!
//! cmd_vel and the services (`subscriber.rs`, `service.rs`) hold an `Arc<dyn RobotDriver>`
//! and never learn which robot is behind it: the safety lock (this node's, the same on every
//! robot), the service responses and their wording are theirs, and what goes on the wire is the
//! driver's. Each robot's directory
//! implements it, and `robot_protocol` picks one at startup (`mod.rs`).

use std::any::Any;
use std::fmt;
use std::sync::Arc;

/// What a robot's `open()` returns: its driver, and whatever else it keeps alive (threads,
/// parameters, which are undeclared when dropped), held only to be dropped with the node
pub type Robot = (Arc<dyn RobotDriver>, Box<dyn Any>);

/// The emergency-stop motion key (`syncai_common/SetMotionKey`), the same on every robot and
/// the only key let through while the safety lock is engaged.
pub const ESTOP_KEY: &str = "4";

/// The six gains of `set_speed_scale`, one per direction of cmd_vel
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocityGains {
    pub forward: f64,
    pub backward: f64,
    pub left: f64,
    pub right: f64,
    pub angular_left: f64,
    pub angular_right: f64,
}

impl fmt::Display for VelocityGains {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
            self.forward,
            self.backward,
            self.left,
            self.right,
            self.angular_left,
            self.angular_right,
        )
    }
}

/// One robot behind the node's ROS interface.
///
/// Shared by the cmd_vel worker and the services worker, which run concurrently, so every
/// method takes `&self`. None of them checks the safety lock: the callers do, before calling.
pub trait RobotDriver: Send + Sync {
    /// A cmd_vel: forward and lateral velocity [m/s], yaw rate [rad/s]
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64);

    /// `set_motion_key`. `Err` is the refusal's message, and nothing was sent.
    fn send_motion_key(&self, key: &str) -> Result<(), String>;

    /// `set_policy_mode`. Either way the string is the response's message; on `Err` nothing was
    /// sent.
    fn set_policy_mode(&self, mode: u8) -> Result<String, String>;

    /// Whether `set_policy_mode` is refused while the safety lock is engaged. Required rather
    /// than defaulted: it decides what a locked robot may still be told, so a robot says so
    /// itself.
    fn locks_policy_mode(&self) -> bool;

    /// Clears the robot controller's own safety lock, for `set_safety_lock` with `false`, and
    /// says whether it had one to clear. The default is a robot whose only lock is this node's:
    /// nothing is sent.
    fn reset_safety(&self) -> bool {
        false
    }

    /// `set_speed_scale`; false when any gain was refused, or the robot has none to set
    fn set_speed_scale(&self, _gains: VelocityGains) -> bool {
        false
    }
}
