use super::*;

// Bytes written out from the controller's specification, not from this module's constants
#[test]
fn requests_match_the_controllers_layout() {
    assert_eq!(command(0x0201, Command::StandUp), [4, 1, 1, 2, 1]);
    assert_eq!(command(0, Command::EStop), [4, 1, 0, 0, 4]);
    assert_eq!(command(0, Command::Lma), [4, 1, 0, 0, 6]);
    assert_eq!(command(0, Command::Ppo), [4, 1, 0, 0, 10]);
    assert_eq!(command(0, Command::HimLoco), [4, 1, 0, 0, 11]);
    assert_eq!(query_state(7), [4, 2, 7, 0]);
    assert_eq!(
        velocity(1, [1.0, -0.5, 0.0]),
        [4, 3, 1, 0, 0, 0, 0x80, 0x3f, 0, 0, 0, 0xbf, 0, 0, 0, 0]
    );
}

#[test]
fn replies_decode() {
    assert_eq!(
        decode(&[4, 16, 1, 2, 1]),
        Ok(Reply::CommandResult {
            seq: 0x0201,
            code: 1
        })
    );
    let report = StateReport {
        state: State::Damping,
        locked: true,
        fault: 1,
    };
    assert_eq!(
        decode(&[4, 17, 9, 0, 4, 1, 1, 0]),
        Ok(Reply::State { seq: 9, report })
    );
}

#[test]
fn anything_else_is_an_error() {
    assert_eq!(decode(&[]), Err(DecodeError::Malformed));
    assert_eq!(
        decode(&[3, 17, 0, 0, 0, 0, 0]),
        Err(DecodeError::Version(3))
    );
    assert_eq!(decode(b"MODE_STATE 0 1"), Err(DecodeError::Version(b'M')));
    assert_eq!(decode(&[4, 17, 0, 0, 0, 0, 0]), Err(DecodeError::Malformed));
    assert_eq!(decode(&[4, 99, 0, 0]), Err(DecodeError::Malformed));
    assert_eq!(
        decode(&[4, 17, 0, 0, 8, 0, 0, 0]),
        Err(DecodeError::State(8))
    );
}

#[test]
fn motion_state_speaks_the_mode_topics_vocabulary() {
    let of = |state, locked, fault| {
        motion_state(&StateReport {
            state,
            locked,
            fault,
        })
    };
    assert_eq!(of(State::Stand, false, 0), 0);
    assert_eq!(of(State::Idle, false, 0), 2);
    assert_eq!(of(State::Damping, false, 0), 3);
    assert_eq!(of(State::Damping, true, 1), 4);
    assert_eq!(of(State::Damping, true, 7), 3);
    assert_eq!(of(State::Lma, false, 0), 5);
    assert_eq!(of(State::HimLoco, false, 0), 1);
}

#[test]
fn policy_state_is_the_policy_in_charge() {
    let of = |code| match decode(&[4, 17, 0, 0, code, 0, 0, 0]) {
        Ok(Reply::State { report, .. }) => policy_state(&report),
        other => panic!("{other:?}"),
    };
    assert_eq!([of(2), of(5), of(6), of(7)], [-1, -1, 0, 1]);
}
