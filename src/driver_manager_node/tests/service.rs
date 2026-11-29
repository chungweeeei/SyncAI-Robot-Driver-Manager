use std::sync::Mutex;

use super::*;

/// A driver that records what the service layer asked of it. The wire side of each robot is
/// tested with the robot (`g23/tests/command.rs`, `m20/tests/link.rs`); these tests are of what
/// is the same for both: the safety lock and the responses.
#[derive(Default)]
struct Recorder {
    calls: Mutex<Vec<String>>,
    /// What `safety_lock_support` refuses with; None = this robot has a lock to drive
    no_safety_lock: Option<&'static str>,
}

impl Recorder {
    fn record(&self, call: String) {
        self.calls.lock().unwrap().push(call);
    }

    /// The calls since the last `take`
    fn take(&self) -> Vec<String> {
        std::mem::take(&mut *self.calls.lock().unwrap())
    }
}

impl RobotDriver for Recorder {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        self.record(format!("velocity {vx} {vy} {wz}"));
    }

    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        if key == "9" {
            return Err(format!("Unknown motion key '{key}'"));
        }
        self.record(format!("key {key}"));
        Ok(())
    }

    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        if mode > 1 {
            return Err(format!("Policy mode {mode} is not supported"));
        }
        self.record(format!("policy {mode}"));
        Ok("Policy updated".into())
    }

    fn safety_lock_support(&self) -> Result<(), &'static str> {
        self.no_safety_lock.map_or(Ok(()), Err)
    }

    fn reset_safety(&self) {
        self.record("reset_safety".into());
    }
}

#[test]
fn motion_key_is_sent_when_unlocked() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();

    let resp = set_motion_key(&driver, &safety, "0");
    assert!(resp.success);
    assert_eq!(resp.message, "Motion key sent");
    assert_eq!(driver.take(), ["key 0"]);

    let resp = set_motion_key(&driver, &safety, ESTOP_KEY);
    assert!(resp.success);
    assert_eq!(resp.message, "Emergency stop sent");
    assert_eq!(driver.take(), ["key 4"]);
}

#[test]
fn refused_motion_key_answers_the_drivers_message() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();

    let resp = set_motion_key(&driver, &safety, "9");
    assert!(!resp.success);
    assert_eq!(resp.message, "Unknown motion key '9'");
    assert!(driver.take().is_empty());
}

#[test]
fn engaged_safety_lock_only_lets_estop_through() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();

    assert!(safety.engage());
    assert!(!safety.engage());
    assert!(safety.is_engaged());

    let resp = set_motion_key(&driver, &safety, "1");
    assert!(!resp.success);
    assert_eq!(resp.message, "LOCKED");
    assert!(driver.take().is_empty());

    let resp = set_motion_key(&driver, &safety, ESTOP_KEY);
    assert!(resp.success);
    assert_eq!(driver.take(), ["key 4"]);

    assert!(safety.release());
    assert!(!safety.release());
    assert!(set_motion_key(&driver, &safety, "1").success);
    assert_eq!(driver.take(), ["key 1"]);
}

#[test]
fn policy_mode_is_not_gated_by_the_safety_lock() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();
    safety.engage();

    let resp = set_policy_mode(&driver, 1);
    assert!(resp.success);
    assert_eq!(resp.message, "Policy updated");
    assert_eq!(driver.take(), ["policy 1"]);

    let resp = set_policy_mode(&driver, 2);
    assert!(!resp.success);
    assert_eq!(resp.message, "Policy mode 2 is not supported");
    assert!(driver.take().is_empty());
}

#[test]
fn set_safety_lock_engages_silently_and_releases_with_a_controller_reset() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();
    let logger = Logger::default();

    // Releasing while this node is not locked still resets the controller, which may have
    // locked itself
    let resp = set_safety_lock(&driver, &safety, &logger, false);
    assert!(resp.success);
    assert_eq!(
        resp.message,
        "Controller reset. Send motion key 0 to stand up."
    );
    assert!(!safety.is_engaged());
    assert_eq!(driver.take(), ["reset_safety"]);

    let resp = set_safety_lock(&driver, &safety, &logger, true);
    assert!(resp.success);
    assert_eq!(resp.message, "Safety lock engaged. Remote control blocked.");
    assert!(safety.is_engaged());

    let resp = set_safety_lock(&driver, &safety, &logger, true);
    assert!(resp.success);
    assert_eq!(resp.message, "System was already locked.");
    assert!(safety.is_engaged());

    // Engaging from outside sends the robot nothing, but still gates motion keys
    assert!(!set_motion_key(&driver, &safety, "1").success);
    assert!(driver.take().is_empty());

    let resp = set_safety_lock(&driver, &safety, &logger, false);
    assert!(resp.success);
    assert_eq!(
        resp.message,
        "Safety lock released and controller reset. Send motion key 0 to stand up."
    );
    assert!(!safety.is_engaged());
    assert_eq!(driver.take(), ["reset_safety"]);
}

#[test]
fn set_safety_lock_is_refused_whole_on_a_robot_without_one() {
    let driver = Recorder {
        no_safety_lock: Some("Not supported on this robot"),
        ..Recorder::default()
    };
    let safety = SafetyLock::default();
    let logger = Logger::default();

    for lock in [true, false] {
        let resp = set_safety_lock(&driver, &safety, &logger, lock);
        assert!(!resp.success);
        assert_eq!(resp.message, "Not supported on this robot");
        // Neither engaged nor reset: the refusal comes before either
        assert!(!safety.is_engaged());
        assert!(driver.take().is_empty());
    }
}
