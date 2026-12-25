use rclrs::*;
use ros_env::geometry_msgs::msg::Twist;
use std::sync::Arc;

use super::LOG_THROTTLE;
use super::driver::RobotDriver;
use super::safety::SafetyLock;

/// cmd_vel gets its own worker, so the high-rate command stream runs on its own thread and is
/// never blocked by a service (`mod.rs` has the node's whole threading table).
pub struct Subscribers {
    _worker: Worker<CmdVelContext>,
    _cmd_vel: WorkerSubscription<Twist, CmdVelContext>,
}

/// Payload of the cmd_vel worker
pub struct CmdVelContext {
    pub driver: Arc<dyn RobotDriver>,
    pub safety: Arc<SafetyLock>,
    pub logger: Logger,
}

impl Subscribers {
    pub fn create(node: &Node, context: CmdVelContext) -> Result<Self, RclrsError> {
        let worker = node.create_worker(context);

        Ok(Self {
            _cmd_vel: worker.create_subscription(
                "cmd_vel".keep_last(10),
                |ctx: &mut CmdVelContext, msg: Twist| ctx.forward(&msg),
            )?,
            _worker: worker,
        })
    }
}

impl CmdVelContext {
    fn forward(&self, msg: &Twist) {
        // While the safety lock is engaged cmd_vel is dropped: nothing reaches the robot until
        // set_safety_lock releases it
        if self.safety.is_engaged() {
            return;
        }
        // Quadruped planar command: forward velocity, lateral velocity, yaw rate
        let [vx, vy, wz] = [msg.linear.x, msg.linear.y, msg.angular.z];
        // Dropped whole, on every robot: what a controller does with a NaN is unknown. It counts
        // as no cmd_vel at all, so the M20's and Lite3's watchdogs still stop the robot
        if ![vx, vy, wz].iter().all(|v| v.is_finite()) {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[CmdVel] dropped a cmd_vel that is not finite: {vx} {vy} {wz}"
            );
            return;
        }
        self.driver.set_velocity(vx, vy, wz);
    }
}

#[cfg(test)]
#[path = "tests/subscriber.rs"]
mod tests;
