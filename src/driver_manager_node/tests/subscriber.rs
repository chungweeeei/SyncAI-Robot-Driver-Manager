use std::sync::Mutex;

use super::*;

#[derive(Default)]
struct Recorder(Mutex<Vec<[f64; 3]>>);

impl RobotDriver for Recorder {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        self.0.lock().unwrap().push([vx, vy, wz]);
    }

    fn send_motion_key(&self, _key: &str) -> Result<(), String> {
        unreachable!()
    }

    fn set_policy_mode(&self, _mode: u8) -> Result<String, String> {
        unreachable!()
    }

    fn locks_policy_mode(&self) -> bool {
        unreachable!()
    }
}

fn twist(vx: f64, vy: f64, wz: f64) -> Twist {
    let mut msg = Twist::default();
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.angular.z = wz;
    msg
}

#[test]
fn only_a_finite_cmd_vel_reaches_an_unlocked_robot() {
    let robot = Arc::new(Recorder::default());
    let ctx = CmdVelContext {
        driver: Arc::clone(&robot) as Arc<dyn RobotDriver>,
        safety: Arc::default(),
        logger: Logger::default(),
    };

    ctx.forward(&twist(0.5, -0.1, 0.3));
    ctx.forward(&twist(f64::NAN, 0.0, 0.0));
    ctx.forward(&twist(0.0, f64::INFINITY, 0.0));
    ctx.forward(&twist(0.0, 0.0, f64::NEG_INFINITY));
    ctx.safety.engage();
    ctx.forward(&twist(0.2, 0.0, 0.0));

    assert_eq!(*robot.0.lock().unwrap(), [[0.5, -0.1, 0.3]]);
}
