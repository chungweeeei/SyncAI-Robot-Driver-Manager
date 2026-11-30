use std::sync::Mutex;

use super::*;

/// A driver that records what the service layer asked of it. The wire side of each robot is
/// tested with the robot (`g23/tests/command.rs`, `m20/tests/link.rs`); these tests are of what
/// is the same for both: the safety lock and the responses.
///
/// The default is shaped like the G23 (a controller lock to reset, policy mode open under the
/// lock); `like_the_m20` is the other answer to both.
struct Recorder {
    calls: Mutex<Vec<String>>,
    has_controller_lock: bool,
    locks_policy_mode: bool,
}

impl Default for Recorder {
    fn default() -> Self {
        Self {
            calls: Mutex::default(),
            has_controller_lock: true,
            locks_policy_mode: false,
        }
    }
}

impl Recorder {
    fn like_the_m20() -> Self {
        Self {
            has_controller_lock: false,
            locks_policy_mode: true,
            ..Self::default()
        }
    }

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

    fn locks_policy_mode(&self) -> bool {
        self.locks_policy_mode
    }

    fn reset_safety(&self) -> bool {
        if self.has_controller_lock {
            self.record("reset_safety".into());
        }
        self.has_controller_lock
    }

    // Only the M20-shaped recorder docks itself; the G23-shaped one keeps the trait's refusal
    fn start_charge(&self) -> Result<String, String> {
        if !self.locks_policy_mode {
            return NoDocking.start_charge();
        }
        self.record("charge".into());
        Ok("Charge command sent".into())
    }
}

/// The trait's defaults wherever there is one: a robot with no docking of its own
struct NoDocking;

impl RobotDriver for NoDocking {
    fn set_velocity(&self, _vx: f64, _vy: f64, _wz: f64) {}

    fn send_motion_key(&self, _key: &str) -> Result<(), String> {
        Ok(())
    }

    fn set_policy_mode(&self, _mode: u8) -> Result<String, String> {
        Ok(String::new())
    }

    fn locks_policy_mode(&self) -> bool {
        false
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
fn policy_mode_is_gated_only_on_a_robot_that_asks_for_it() {
    let safety = SafetyLock::default();
    safety.engage();

    // The G23's: sent under the lock
    let driver = Recorder::default();
    let resp = set_policy_mode(&driver, &safety, 1);
    assert!(resp.success);
    assert_eq!(resp.message, "Policy updated");
    assert_eq!(driver.take(), ["policy 1"]);

    // The M20's: held back like a motion key, and sent again once released
    let driver = Recorder::like_the_m20();
    let resp = set_policy_mode(&driver, &safety, 1);
    assert!(!resp.success);
    assert_eq!(resp.message, "LOCKED");
    assert!(driver.take().is_empty());

    safety.release();
    assert!(set_policy_mode(&driver, &safety, 1).success);
    assert_eq!(driver.take(), ["policy 1"]);
}

#[test]
fn refused_policy_mode_answers_the_drivers_message() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();

    let resp = set_policy_mode(&driver, &safety, 2);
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
fn set_safety_lock_works_on_a_robot_without_a_controller_lock_and_sends_it_nothing() {
    let driver = Recorder::like_the_m20();
    let safety = SafetyLock::default();
    let logger = Logger::default();

    // Nothing to release and nothing to reset
    let resp = set_safety_lock(&driver, &safety, &logger, false);
    assert!(resp.success);
    assert_eq!(resp.message, "System was not locked.");

    let resp = set_safety_lock(&driver, &safety, &logger, true);
    assert!(resp.success);
    assert_eq!(resp.message, "Safety lock engaged. Remote control blocked.");
    assert!(safety.is_engaged());

    // Locked: motion keys but ESTOP are held back, here as on a G23
    assert_eq!(set_motion_key(&driver, &safety, "0").message, "LOCKED");
    assert!(set_motion_key(&driver, &safety, ESTOP_KEY).success);
    assert_eq!(driver.take(), ["key 4"]);

    let resp = set_safety_lock(&driver, &safety, &logger, false);
    assert!(resp.success);
    assert_eq!(resp.message, "Safety lock released.");
    assert!(!safety.is_engaged());
    // Neither engaging nor releasing asked anything of the driver
    assert!(driver.take().is_empty());
}

#[test]
fn start_charge_is_sent_when_unlocked_and_held_back_by_the_lock() {
    let driver = Recorder::like_the_m20();
    let safety = SafetyLock::default();

    let resp = start_charge(&driver, &safety);
    assert!(resp.success);
    assert_eq!(resp.message, "Charge command sent");
    assert_eq!(driver.take(), ["charge"]);

    safety.engage();
    let resp = start_charge(&driver, &safety);
    assert!(!resp.success);
    assert_eq!(resp.message, "LOCKED");
    assert!(driver.take().is_empty());
}

#[test]
fn start_charge_on_a_robot_without_docking_is_refused_and_sends_nothing() {
    let driver = Recorder::default();
    let safety = SafetyLock::default();

    let resp = start_charge(&driver, &safety);
    assert!(!resp.success);
    assert_eq!(
        resp.message,
        "Autonomous charging is not supported on this robot"
    );
    assert!(driver.take().is_empty());
}
