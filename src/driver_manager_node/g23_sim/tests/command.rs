use std::net::UdpSocket;
use std::thread::{self, JoinHandle};

use super::*;

fn driver(target: SocketAddr) -> G23SimDriver {
    G23SimDriver::connect(target, Arc::default(), Logger::default()).unwrap()
}

/// A controller that gives `answers` in turn, one per request, each the reply after its header's
/// sequence number; returns the requests' bytes without it
fn controller(answers: Vec<Vec<(u8, Vec<u8>)>>) -> (G23SimDriver, JoinHandle<Vec<Vec<u8>>>) {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let driver = driver(socket.local_addr().unwrap());
    let handle = thread::spawn(move || {
        let mut requests = Vec::new();
        for replies in answers {
            let mut buf = [0u8; 64];
            let (n, from) = socket.recv_from(&mut buf).unwrap();
            requests.push([&buf[1..2], &buf[4..n]].concat());
            for (kind, body) in replies {
                let reply = [&[4, kind, buf[2], buf[3]], body.as_slice()].concat();
                socket.send_to(&reply, from).unwrap();
            }
        }
        requests
    });
    (driver, handle)
}

fn result(code: u8) -> Vec<(u8, Vec<u8>)> {
    vec![(16, vec![code])]
}

fn state(code: u8) -> Vec<(u8, Vec<u8>)> {
    vec![(17, vec![code, 0, 0, 0])]
}

#[test]
fn an_accepted_key_is_ok_and_a_refusal_says_why() {
    let (driver, controller) = controller(vec![result(0), result(1)]);
    assert_eq!(driver.send_motion_key("0"), Ok(()));
    assert!(
        driver
            .send_motion_key("0")
            .unwrap_err()
            .contains("safety lock is on")
    );
    assert_eq!(controller.join().unwrap(), [[1, 1], [1, 1]]);
}

#[test]
fn a_key_for_the_state_it_is_in_is_ok() {
    // Lma while in the LMA, then Lma while lying
    let (driver, controller) = controller(vec![result(2), state(5), result(2), state(0)]);
    assert_eq!(driver.send_motion_key("5"), Ok(()));
    assert_eq!(
        driver.send_motion_key("5"),
        Err("Controller refused Lma in Idle".to_owned())
    );
    controller.join().unwrap();
}

#[test]
fn a_policy_switch_is_asked_again_until_the_robot_has_stopped() {
    // Refused walking in PPO (each refusal is followed by the two state queries), then taken
    let refused = [result(2), state(6), state(6)];
    let (driver, controller) = controller([refused.as_slice(), &refused, &[result(0)]].concat());
    assert!(driver.set_policy_mode(1).is_ok());
    let commands: Vec<_> = controller
        .join()
        .unwrap()
        .into_iter()
        .filter(|request| request[0] == 1)
        .collect();
    assert_eq!(commands, [[1, 11], [1, 11], [1, 11]]);
}

#[test]
fn a_policy_switch_is_not_asked_again_when_not_walking() {
    let (driver, controller) = controller(vec![result(1), state(4)]);
    assert!(driver.set_policy_mode(1).is_err());
    assert_eq!(controller.join().unwrap().len(), 2);
}

#[test]
fn ppo_takes_over_once_after_a_stand_up_asked_for_here() {
    let report = |state| StateReport {
        state,
        locked: false,
        fault: 0,
    };
    let (driver, controller) = controller(vec![result(0), result(0)]);
    // Stood up by someone else
    assert_eq!(driver.on_state(&report(State::Stand)), None);
    driver.send_motion_key("0").unwrap();
    assert_eq!(driver.on_state(&report(State::StandUp)), None);
    assert_eq!(driver.on_state(&report(State::Stand)), Some(Ok(())));
    assert_eq!(driver.on_state(&report(State::Stand)), None);
    assert_eq!(controller.join().unwrap(), [[1, 1], [1, 10]]);
}

#[test]
fn a_stand_up_that_failed_or_was_countermanded_does_not_walk_later() {
    let report = |state| StateReport {
        state,
        locked: false,
        fault: 0,
    };
    let (driver, controller) = controller(vec![result(0), result(0), result(0)]);
    driver.send_motion_key("0").unwrap();
    assert_eq!(driver.on_state(&report(State::Damping)), None);
    assert_eq!(driver.on_state(&report(State::Stand)), None);
    driver.send_motion_key("0").unwrap();
    driver.send_motion_key("2").unwrap();
    assert_eq!(driver.on_state(&report(State::Stand)), None);
    controller.join().unwrap();
}

#[test]
fn no_answer_is_an_error() {
    let silent = UdpSocket::bind("127.0.0.1:0").unwrap();
    let driver = driver(silent.local_addr().unwrap());
    assert!(driver.send_motion_key("4").is_err());
    assert!(driver.reset_safety().is_err());
}

#[test]
fn a_late_reply_is_not_taken_for_the_next_one() {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    let driver = driver(socket.local_addr().unwrap());
    assert!(driver.send_motion_key("0").is_err());

    let mut buf = [0u8; 64];
    let (_, from) = socket.recv_from(&mut buf).unwrap();
    socket.send_to(&[4, 16, buf[2], buf[3], 0], from).unwrap();
    assert!(driver.send_motion_key("0").is_err());
}

#[test]
fn an_estop_goes_out_after_the_controller_was_down() {
    let addr = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap();
    let driver = driver(addr);
    driver.set_velocity(0.1, 0.0, 0.0); // refused: nothing listens

    let socket = UdpSocket::bind(addr).unwrap();
    socket
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let _ = driver.send_motion_key("4");
    let mut buf = [0u8; 64];
    assert_eq!(socket.recv(&mut buf).unwrap(), 5);
    assert_eq!(buf[4], 4);
}

#[test]
fn velocity_is_sent_unscaled_and_other_calls_send_nothing() {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket
        .set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    let driver = driver(socket.local_addr().unwrap());
    assert!(driver.send_motion_key("9").is_err());
    assert!(driver.set_policy_mode(2).is_err());
    driver.set_velocity(0.5, 0.0, 0.0);

    let mut buf = [0u8; 64];
    assert_eq!(socket.recv(&mut buf).unwrap(), 16);
    assert_eq!(buf[4..8], 0.5f32.to_le_bytes());
    assert!(socket.recv(&mut buf).is_err());
}
