use rclrs::*;
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::syncai_common::srv::{
    SetMotionKey, SetMotionKey_Request, SetMotionKey_Response, SetPolicyMode,
    SetPolicyMode_Request, SetPolicyMode_Response, SetSpeedScale, SetSpeedScale_Request,
    SetSpeedScale_Response,
};
use std::sync::Arc;

use super::driver::{ESTOP_KEY, RobotDriver, VelocityGains};
use super::safety::SafetyLock;

/// The four services share one worker (the equivalent of an rclcpp MutuallyExclusive callback
/// group): they run one at a time, but on a different thread from the cmd_vel worker, so the
/// two can run concurrently.
///
/// Nothing here knows which robot it serves. What a call sends, and whether the robot has a
/// meaning for it at all, is the driver's (`driver.rs`); the safety lock and the wording of an
/// accepted call are decided here, the same for every robot.
pub struct Services {
    _worker: Worker<ServiceContext>,
    _set_policy: WorkerService<SetPolicyMode, ServiceContext>,
    _set_motion_key: WorkerService<SetMotionKey, ServiceContext>,
    _set_speed_scale: WorkerService<SetSpeedScale, ServiceContext>,
    _set_safety_lock: WorkerService<SetBool, ServiceContext>,
}

/// Payload of the services worker; every callback receives `&mut ServiceContext`.
///
/// Everything in it is an Arc or otherwise thread-safe, because it is also used outside the
/// worker: cmd_vel uses the driver and reads the safety lock, and the monitor thread reads the
/// lock too.
pub struct ServiceContext {
    pub driver: Arc<dyn RobotDriver>,
    pub safety: Arc<SafetyLock>,
    pub logger: Logger,
}

impl Services {
    pub fn create(node: &Node, context: ServiceContext) -> Result<Self, RclrsError> {
        let worker = node.create_worker(context);

        Ok(Self {
            _set_policy: worker.create_service::<SetPolicyMode, _>(
                "set_policy_mode",
                |ctx: &mut ServiceContext, req: SetPolicyMode_Request| {
                    set_policy_mode(&*ctx.driver, req.mode)
                },
            )?,
            _set_motion_key: worker.create_service::<SetMotionKey, _>(
                "set_motion_key",
                |ctx: &mut ServiceContext, req: SetMotionKey_Request| {
                    set_motion_key(&*ctx.driver, &ctx.safety, &req.key)
                },
            )?,
            _set_speed_scale: worker.create_service::<SetSpeedScale, _>(
                "set_speed_scale",
                // The response has no message field, so a refusal is only a false
                |ctx: &mut ServiceContext, req: SetSpeedScale_Request| SetSpeedScale_Response {
                    success: ctx.driver.set_speed_scale(VelocityGains {
                        forward: req.fwd_scale,
                        backward: req.back_scale,
                        left: req.left_scale,
                        right: req.right_scale,
                        angular_left: req.turn_l_scale,
                        angular_right: req.turn_r_scale,
                    }),
                },
            )?,
            _set_safety_lock: worker.create_service::<SetBool, _>(
                "set_safety_lock",
                |ctx: &mut ServiceContext, req: SetBool_Request| {
                    set_safety_lock(&*ctx.driver, &ctx.safety, &ctx.logger, req.data)
                },
            )?,
            _worker: worker,
        })
    }
}

/// Not gated by the safety lock, unlike a motion key (and unlike the reference implementation)
fn set_policy_mode(driver: &dyn RobotDriver, mode: u8) -> SetPolicyMode_Response {
    let (success, message) = match driver.set_policy_mode(mode) {
        Ok(message) => (true, message),
        Err(message) => (false, message),
    };
    SetPolicyMode_Response { success, message }
}

fn set_motion_key(
    driver: &dyn RobotDriver,
    safety: &SafetyLock,
    key: &str,
) -> SetMotionKey_Response {
    let response = |success: bool, message: String| SetMotionKey_Response { success, message };

    // While locked only the emergency stop passes; unlock with set_safety_lock, not a motion key
    if safety.is_engaged() && key != ESTOP_KEY {
        return response(false, "LOCKED".into());
    }

    match driver.send_motion_key(key) {
        Ok(()) if key == ESTOP_KEY => response(true, "Emergency stop sent".into()),
        Ok(()) => response(true, "Motion key sent".into()),
        Err(refusal) => response(false, refusal),
    }
}

/// `true` engages the lock, `false` releases it. Engaging only blocks control: it sends the
/// robot nothing, not even a lie-down. Setting the state it is already in is not an error, so
/// `success` is always true and `message` says whether anything changed. A robot whose lock this
/// node cannot drive (`RobotDriver::safety_lock_support`) refuses both, the lock untouched.
///
/// Releasing also resets the controller's own lock (the G23's `RESET_SAFETY`), **every time**,
/// whether or not this node's lock was engaged: the controller locks itself (ESTOP, damping, a
/// lost-control judgement) without this node knowing, and before this nothing on the ROS side
/// could release that lock, so the robot sat in damping until the controller was restarted. On a
/// controller that is not locked the command is benign: RL / MPC / lying down ignore the target
/// it sets, and it only zeroes the velocity the controller holds, which the next cmd_vel restores.
fn set_safety_lock(
    driver: &dyn RobotDriver,
    safety: &SafetyLock,
    logger: &Logger,
    lock: bool,
) -> SetBool_Response {
    if let Err(refusal) = driver.safety_lock_support() {
        return SetBool_Response {
            success: false,
            message: refusal.into(),
        };
    }

    let message = if lock {
        if safety.engage() {
            log_warn!(logger, "[Safety] Safety lock engaged; control blocked");
            "Safety lock engaged. Remote control blocked."
        } else {
            "System was already locked."
        }
    } else {
        // Reset the controller first, so no cmd_vel let through by the release below reaches a
        // controller that is still forcing damping
        driver.reset_safety();
        if safety.release() {
            log_info!(logger, "[Safety] Safety lock released; control restored");
            "Safety lock released and controller reset. Send motion key 0 to stand up."
        } else {
            "Controller reset. Send motion key 0 to stand up."
        }
    };

    SetBool_Response {
        success: true,
        message: message.into(),
    }
}

#[cfg(test)]
#[path = "tests/service.rs"]
mod tests;
