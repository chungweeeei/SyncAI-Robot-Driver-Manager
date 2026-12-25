use std::net::UdpSocket;
use std::time::Duration;

use super::super::super::driver::ESTOP_KEY;
use super::*;

/// A `CommandLink` connected to a loopback listener, plus the listener to read it from
fn loopback_link() -> (CommandLink, UdpSocket) {
    let listener = UdpSocket::bind("127.0.0.1:0").unwrap();
    listener
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let target = listener.local_addr().unwrap();
    (
        CommandLink::connect(target, Arc::default(), Logger::default()).unwrap(),
        listener,
    )
}

fn recv(listener: &UdpSocket) -> String {
    let mut buf = [0u8; 64];
    let n = listener.recv(&mut buf).unwrap();
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

fn assert_nothing_received(listener: &UdpSocket) {
    let mut buf = [0u8; 64];
    assert!(listener.recv(&mut buf).is_err(), "unexpected datagram");
}

#[test]
fn motion_keys_go_out_as_mode_characters_and_estop() {
    let (command, listener) = loopback_link();

    assert_eq!(command.motion_key("0"), Ok(()));
    assert_eq!(recv(&listener), "MODE Z\n");
    assert_eq!(command.motion_key("1"), Ok(()));
    assert_eq!(recv(&listener), "MODE C\n");
    assert_eq!(command.motion_key(ESTOP_KEY), Ok(()));
    assert_eq!(recv(&listener), "ESTOP\n");
}

#[test]
fn unknown_motion_key_sends_nothing() {
    let (command, listener) = loopback_link();

    assert_eq!(
        command.motion_key("9"),
        Err("Unknown motion key '9'".to_owned())
    );
    assert_nothing_received(&listener);
}

#[test]
fn policy_mode_axes_and_safety_reset_each_send_one_line() {
    let (command, listener) = loopback_link();

    command.policy_mode(2);
    assert_eq!(recv(&listener), "MODE 2\n");
    command.axes(0.5, -0.2, 0.3);
    assert_eq!(recv(&listener), "AXES 0.500000 -0.200000 0.300000\n");
    command.reset_safety();
    assert_eq!(recv(&listener), "RESET_SAFETY\n");
    assert_nothing_received(&listener);
}
