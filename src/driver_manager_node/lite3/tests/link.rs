use super::super::super::velocity_hold::STOP_REPEATS;
use super::*;
use crate::driver_manager_node::health::Thresholds;

fn loopback(cmd_timeout: Duration) -> (Lite3Link, UdpSocket) {
    let robot = UdpSocket::bind("127.0.0.1:0").unwrap();
    robot
        .set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
    let link = Lite3Link::open(
        Lite3Config {
            target: robot.local_addr().unwrap(),
            state_addr: "127.0.0.1:0".parse().unwrap(),
            cmd_timeout,
        },
        Arc::default(),
        Logger::default(),
    )
    .unwrap();
    (link, robot)
}

/// Reads datagrams for `window`, returning each one's code (and the velocity, for type 1)
fn collect(robot: &UdpSocket, window: Duration) -> Vec<(u32, Option<f64>)> {
    let end = Instant::now() + window;
    let mut out = Vec::new();
    let mut buf = [0u8; 64];
    while Instant::now() < end {
        if let Ok(n) = robot.recv(&mut buf) {
            let code = u32::from_le_bytes(buf[..4].try_into().unwrap());
            let value = (n == 20).then(|| f64::from_le_bytes(buf[12..20].try_into().unwrap()));
            out.push((code, value));
        }
    }
    out
}

fn count(got: &[(u32, Option<f64>)], code: u32) -> usize {
    got.iter().filter(|(c, _)| *c == code).count()
}

#[test]
fn heartbeat_then_nav_mode_without_any_command() {
    let (_link, robot) = loopback(Duration::from_millis(200));
    let got = collect(&robot, Duration::from_millis(700));
    assert_eq!(got[0].0, lite3::HEARTBEAT);
    assert_eq!(got[1].0, lite3::NAV_MODE);
    assert!(count(&got, lite3::HEARTBEAT) >= 3, "got {got:?}");
    assert_eq!(count(&got, lite3::NAV_MODE), 1);
    assert_eq!(count(&got, lite3::VEL_X), 0);
}

#[test]
fn velocity_is_repeated_then_stopped_three_times() {
    let (link, robot) = loopback(Duration::from_millis(200));
    link.set_velocity(0.5, 0.0, 1.0);
    let got = collect(&robot, Duration::from_millis(700));
    let x: Vec<_> = got
        .iter()
        .filter(|(c, _)| *c == lite3::VEL_X)
        .map(|(_, v)| v.unwrap())
        .collect();
    assert!(x.iter().filter(|v| **v == 0.5).count() >= 2, "got {got:?}");
    assert_eq!(
        x.iter().filter(|v| **v == 0.0).count(),
        usize::from(STOP_REPEATS)
    );
    assert!(got.contains(&(lite3::VEL_YAW, Some(-1.0))));
}

#[test]
fn stand_drops_the_velocity_and_sends_zero_toggle_and_nav_mode() {
    let (link, robot) = loopback(Duration::from_millis(200));
    collect(&robot, Duration::from_millis(100)); // the startup heartbeat / nav mode
    link.set_velocity(0.5, 0.0, 0.0);
    assert_eq!(link.send_motion_key("0"), Ok(()));
    let got = collect(&robot, Duration::from_millis(500));
    let toggle = got
        .iter()
        .position(|(c, _)| *c == lite3::STAND_SIT)
        .expect("toggle sent");
    assert!(got[..toggle].contains(&(lite3::VEL_X, Some(0.0))));
    assert_eq!(got[toggle + 1].0, lite3::NAV_MODE);
    // The velocity and its trailing stops were dropped (at most one decided before the key)
    assert!(count(&got[toggle..], lite3::VEL_X) <= 1, "got {got:?}");
}

#[test]
fn driver_answers_its_keys_and_refuses_the_rest() {
    let (link, robot) = loopback(Duration::from_millis(200));
    collect(&robot, Duration::from_millis(100));

    assert_eq!(link.send_motion_key("4"), Ok(()));
    assert_eq!(
        link.send_motion_key("1"),
        Err(
            "Motion key '1' is not supported on the Lite3 (0 / 2 stand-sit toggle, 4 ESTOP)"
                .to_owned()
        )
    );
    assert!(link.set_policy_mode(0).is_err());
    assert!(link.locks_policy_mode());
    assert_eq!(link.reset_safety(), Ok(false));

    let got = collect(&robot, Duration::from_millis(300));
    assert_eq!(count(&got, lite3::SOFT_ESTOP), 1, "got {got:?}");
    assert_eq!(count(&got, lite3::STAND_SIT), 0);
}

#[test]
fn state_datagrams_are_counted() {
    let health = Arc::new(SensorHealth::default());
    let robot = UdpSocket::bind("127.0.0.1:0").unwrap();
    let link = Lite3Link::open(
        Lite3Config {
            target: robot.local_addr().unwrap(),
            state_addr: "127.0.0.1:0".parse().unwrap(),
            cmd_timeout: Duration::from_millis(200),
        },
        Arc::clone(&health),
        Logger::default(),
    )
    .unwrap();
    robot.send_to(&[0u8; 16], link.state_addr()).unwrap();
    thread::sleep(Duration::from_millis(200));
    let second = Duration::from_secs(1);
    let thresholds = Thresholds {
        telemetry_timeout: second,
        lidar_timeout: second,
        imu_timeout: second,
        camera_timeout: second,
        command_idle: second,
    };
    let [telemetry, ..] = health.rows(Instant::now(), &thresholds, false);
    let from = format!("from {}", robot.local_addr().unwrap());
    assert!(telemetry.detail.starts_with(&from), "{}", telemetry.detail);
}
