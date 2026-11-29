use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};

use rclrs::*;
use ros_env::std_msgs::msg::Bool;

use super::concurrency::lock;

/// This node's lock, the same on every robot. While engaged, `set_motion_key` only lets ESTOP
/// through and cmd_vel is dropped without sending anything; only the `set_safety_lock` service
/// (with `false`) releases it.
///
/// Nothing engages it automatically (README, "Known limitations"): only `set_safety_lock` with
/// `true` does, and that sends the robot no command.
/// `set_policy_mode` is held back only on a robot that asks for it
/// (`RobotDriver::locks_policy_mode`): the M20's gait switch, not the G23's policy index, which
/// unlike the reference implementation has never been gated.
///
/// Every state change is published on the latched `safety_locked` topic (see
/// [`SafetyLock::new`]); `Default` builds one without a publisher, for tests.
#[derive(Default)]
pub struct SafetyLock {
    engaged: AtomicBool,
    state: Option<StatePublisher>,
}

struct StatePublisher {
    publisher: Publisher<Bool>,
    // Serializes publishes; see `SafetyLock::publish_state`
    order: Mutex<()>,
    logger: Logger,
}

impl SafetyLock {
    /// Publishes the initial (released) state right away, so a transient-local subscriber
    /// always has a value even if the lock never changes.
    pub fn new(publisher: Publisher<Bool>, logger: Logger) -> Self {
        let lock = Self {
            engaged: AtomicBool::new(false),
            state: Some(StatePublisher {
                publisher,
                order: Mutex::new(()),
                logger,
            }),
        };
        lock.publish_state();
        lock
    }

    pub fn is_engaged(&self) -> bool {
        self.engaged.load(Ordering::Acquire)
    }

    /// Engages the lock without sending any command, so the robot keeps its current motion;
    /// returns whether it was released before
    pub fn engage(&self) -> bool {
        let was_released = !self.engaged.swap(true, Ordering::AcqRel);
        if was_released {
            self.publish_state();
        }
        was_released
    }

    /// Releases the lock; returns whether it was engaged
    pub fn release(&self) -> bool {
        let was_engaged = self.engaged.swap(false, Ordering::AcqRel);
        if was_engaged {
            self.publish_state();
        }
        was_engaged
    }

    /// Publishes the state as it is *now*, not the value the caller swapped in. The read
    /// happens under the mutex, so the last publish always follows the last swap: when an
    /// engage and a release race, the latched message still ends up matching `engaged`.
    fn publish_state(&self) {
        let Some(state) = &self.state else { return };
        let _order = lock(&state.order);
        let msg = Bool {
            data: self.is_engaged(),
        };
        if let Err(e) = state.publisher.publish(msg) {
            log_error!(&state.logger, "[Safety] publish safety_locked failed: {e}");
        }
    }
}

/// `safety_locked`: whether the safety lock is engaged. Published only when it changes (plus
/// once at startup), so it is reliable + transient local depth 1: a late subscriber still
/// gets the current state.
pub fn create_safety_locked(node: &Node) -> Result<Publisher<Bool>, RclrsError> {
    node.create_publisher("safety_locked".keep_last(1).reliable().transient_local())
}
