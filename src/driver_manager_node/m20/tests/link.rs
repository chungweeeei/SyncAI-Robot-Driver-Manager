use super::*;

fn loopback(cmd_timeout: Duration) -> (M20Link, UdpSocket) {
    let robot = UdpSocket::bind("127.0.0.1:0").unwrap();
    robot
        .set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
    let link = M20Link::open(
        M20Config {
            target: robot.local_addr().unwrap(),
            max_vx: 2.0,
            max_vy: 1.0,
            max_wz: 2.0,
            cmd_timeout,
        },
        Arc::default(),
        None,
        Logger::default(),
    )
    .unwrap();
    (link, robot)
}

/// Reads datagrams for `window`, returning each ASDU
fn collect(robot: &UdpSocket, window: Duration) -> Vec<String> {
    let end = Instant::now() + window;
    let mut out = Vec::new();
    let mut buf = [0u8; 2048];
    while Instant::now() < end {
        if let Ok(n) = robot.recv(&mut buf) {
            out.push(m20::parse_packet(&buf[..n]).unwrap().to_owned());
        }
    }
    out
}

fn count(asdus: &[String], kind: (u32, u32)) -> usize {
    let tag = format!("\"Type\":{},\"Command\":{},", kind.0, kind.1);
    asdus.iter().filter(|a| a.contains(&tag)).count()
}

#[test]
fn heartbeat_then_regular_mode_without_any_command() {
    let (_link, robot) = loopback(Duration::from_millis(300));
    let got = collect(&robot, Duration::from_millis(1200));
    assert!(got[0].contains("\"Type\":100,\"Command\":100,"));
    assert!(got[1].contains("\"Items\":{\"Mode\":0}"));
    assert!(count(&got, m20::HEARTBEAT) >= 2);
    assert_eq!(count(&got, m20::AXIS), 0);
}

#[test]
fn velocity_is_repeated_then_stopped_three_times() {
    let (link, robot) = loopback(Duration::from_millis(200));
    link.set_velocity(1.0, 0.0, -1.0);
    let got = collect(&robot, Duration::from_millis(800));
    let moving: Vec<_> = got
        .iter()
        .filter(|a| a.contains("\"X\":0.5000") && a.contains("\"Yaw\":-0.5000"))
        .collect();
    assert!(
        moving.len() >= 2,
        "expected the command repeated, got {got:?}"
    );
    let zeros = got
        .iter()
        .filter(|a| a.contains("\"X\":0.0000,\"Y\":0.0000"))
        .count();
    assert_eq!(zeros, usize::from(STOP_REPEATS));
}

#[test]
fn stand_sends_zero_regular_mode_and_motion_param() {
    let (link, robot) = loopback(Duration::from_millis(200));
    collect(&robot, Duration::from_millis(100)); // the startup heartbeat / mode
    link.set_velocity(1.0, 0.0, 0.0);
    link.set_motion_state(m20::MOTION_PARAM_STAND);
    let got = collect(&robot, Duration::from_millis(600));
    let stand = got
        .iter()
        .position(|a| a.contains("\"MotionParam\":1"))
        .expect("stand sent");
    assert!(got[..stand].iter().any(|a| a.contains("\"Mode\":0")));
    // The velocity and its trailing stops were dropped: nothing but heartbeats after the
    // stand (at most one axis command already decided before the stand landed)
    assert!(count(&got[stand..], m20::AXIS) <= 1);
}

#[test]
fn estop_sends_zero_and_soft_estop_and_keeps_the_link_up() {
    let (link, robot) = loopback(Duration::from_millis(200));
    collect(&robot, Duration::from_millis(100)); // the startup heartbeat / mode
    link.set_velocity(1.0, 0.0, 0.0);
    link.set_motion_state(m20::MOTION_PARAM_SOFT_ESTOP);
    let got = collect(&robot, Duration::from_millis(1200));
    let estop = got
        .iter()
        .position(|a| a.contains("\"MotionParam\":2"))
        .expect("soft emergency stop sent");
    assert!(
        got[..estop]
            .iter()
            .any(|a| a.contains("\"X\":0.0000,\"Y\":0.0000"))
    );
    // The link stays up as on the G23: heartbeats keep going after the stop
    assert!(count(&got[estop..], m20::HEARTBEAT) >= 1, "got {got:?}");
    // ...and a cmd_vel after it is forwarded again
    link.set_velocity(0.5, 0.0, 0.0);
    let after = collect(&robot, Duration::from_millis(150));
    assert!(
        after.iter().any(|a| a.contains("\"X\":0.2500")),
        "got {after:?}"
    );
}

#[test]
fn driver_answers_the_keys_and_modes_it_has_a_meaning_for_and_refuses_the_rest() {
    let (link, robot) = loopback(Duration::from_millis(200));
    collect(&robot, Duration::from_millis(100)); // the startup heartbeat / mode

    assert_eq!(link.send_motion_key("2"), Ok(()));
    assert_eq!(
        link.set_policy_mode(1),
        Ok("Gait switch sent (GaitParam 0x1003)".to_owned())
    );
    assert_eq!(
        link.send_motion_key("1"),
        Err("Motion key '1' is not supported on the M20 (0 stand, 2 lie down, 4 ESTOP)".to_owned())
    );
    assert_eq!(
        link.set_policy_mode(2),
        Err("Policy mode 2 is not supported on the M20 (0 flat, 1 stairs)".to_owned())
    );
    // The lock holds a gait switch back, and releasing it has no controller lock to reset
    assert!(link.locks_policy_mode());
    assert!(!link.reset_safety());

    let got = collect(&robot, Duration::from_millis(300));
    assert!(got.iter().any(|a| a.contains("\"MotionParam\":4")));
    assert!(got.iter().any(|a| a.contains("\"GaitParam\":4099")));
    // The refused key and mode, and reset_safety, sent nothing
    assert_eq!(count(&got, m20::MOTION_STATE), 1, "got {got:?}");
    assert_eq!(count(&got, m20::GAIT), 1, "got {got:?}");
    // ...and nothing of any other kind went out: the lie-down's zero, heartbeats, those two
    let known = [m20::HEARTBEAT, m20::AXIS, m20::MOTION_STATE, m20::GAIT];
    let accounted: usize = known.iter().map(|kind| count(&got, *kind)).sum();
    assert_eq!(accounted, got.len(), "got {got:?}");
}

#[test]
fn charge_sends_zero_then_the_charge_command_and_drops_the_axis_command() {
    let (link, robot) = loopback(Duration::from_secs(5));
    collect(&robot, Duration::from_millis(200));
    link.set_velocity(1.0, 0.0, 0.0);
    collect(&robot, Duration::from_millis(100));

    assert!(RobotDriver::start_charge(&link).is_ok());
    let asdus = collect(&robot, Duration::from_millis(300));

    assert_eq!(count(&asdus, m20::CHARGE), 1);
    let charge = asdus
        .iter()
        .position(|a| a.contains("\"Command\":24,"))
        .unwrap();
    assert!(asdus[charge].contains("\"Items\":{}"));
    // The last axis command before it is a zero, and none follows (the cmd_vel was dropped)
    let axis_tag = "\"Type\":2,\"Command\":21,";
    let before = asdus[..charge]
        .iter()
        .rfind(|a| a.contains(axis_tag))
        .unwrap();
    assert!(before.contains("\"X\":0.0000"));
    assert!(!asdus[charge + 1..].iter().any(|a| a.contains(axis_tag)));
}
