use rclrs::*;
use ros_env::geometry_msgs::msg::Twist;
use std::sync::Arc;

use super::driver::RobotDriver;
use super::safety::SafetyLock;

/// cmd_vel gets its own worker (the equivalent of an rclcpp MutuallyExclusive callback group):
/// the high-rate command stream runs on its own thread and is never blocked by a service.
pub struct Subscribers {
    _worker: Worker<CmdVelContext>,
    _cmd_vel: WorkerSubscription<Twist, CmdVelContext>,
}

/// Payload of the cmd_vel worker
pub struct CmdVelContext {
    pub driver: Arc<dyn RobotDriver>,
    pub safety: Arc<SafetyLock>,
}

impl Subscribers {
    pub fn create(node: &Node, context: CmdVelContext) -> Result<Self, RclrsError> {
        let worker = node.create_worker(context);

        Ok(Self {
            _cmd_vel: worker.create_subscription(
                "cmd_vel".keep_last(10),
                |ctx: &mut CmdVelContext, msg: Twist| {
                    // While the safety lock is engaged cmd_vel is dropped: nothing reaches the
                    // robot until set_safety_lock releases it
                    if ctx.safety.is_engaged() {
                        return;
                    }
                    // Quadruped planar command: forward velocity, lateral velocity, yaw rate
                    ctx.driver
                        .set_velocity(msg.linear.x, msg.linear.y, msg.angular.z);
                },
            )?,
            _worker: worker,
        })
    }
}
