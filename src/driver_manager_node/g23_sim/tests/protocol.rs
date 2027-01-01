use super::*;

// Bytes written out from the controller's specification, not from this module's constants
#[test]
fn requests_match_the_controllers_layout() {
    assert_eq!(command(0x0201, Command::StandUp), [5, 1, 1, 2, 1]);
    assert_eq!(command(0, Command::EStop), [5, 1, 0, 0, 4]);
    assert_eq!(command(0, Command::Lma), [5, 1, 0, 0, 6]);
    assert_eq!(command(0, Command::Ppo), [5, 1, 0, 0, 10]);
    assert_eq!(command(0, Command::HimLoco), [5, 1, 0, 0, 11]);
    assert_eq!(query_state(7), [5, 2, 7, 0]);
    assert_eq!(
        velocity(1, [1.0, -0.5, 0.0]),
        [5, 3, 1, 0, 0, 0, 0x80, 0x3f, 0, 0, 0, 0xbf, 0, 0, 0, 0]
    );
}

#[test]
fn replies_decode() {
    assert_eq!(
        decode(&[5, 16, 1, 2, 1]),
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
        decode(&[5, 17, 9, 0, 4, 1, 1, 0]),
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
    assert_eq!(decode(&[5, 17, 0, 0, 0, 0, 0]), Err(DecodeError::Malformed));
    assert_eq!(decode(&[5, 99, 0, 0]), Err(DecodeError::Malformed));
    assert_eq!(
        decode(&[5, 17, 0, 0, 8, 0, 0, 0]),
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
    let of = |code| match decode(&[5, 17, 0, 0, code, 0, 0, 0]) {
        Ok(Reply::State { report, .. }) => policy_state(&report),
        other => panic!("{other:?}"),
    };
    assert_eq!([of(2), of(5), of(6), of(7)], [-1, -1, 0, 1]);
}

// The telemetry bytes below are also what SyncAI-Robot-Control's protocol tests encode.

#[test]
fn imu_decodes() {
    #[rustfmt::skip]
    let bytes = [
        5, 18, 1, 0,
        0, 0, 0, 0x3F, 0, 0, 0x80, 0xBE, 0, 0, 0x80, 0x3F,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xC0,
        0, 0, 0, 0, 0, 0, 0, 0x40, 0, 0, 0, 0x3F,
    ];
    assert_eq!(
        decode(&bytes),
        Ok(Reply::Sections(Sections {
            rpy: Some([0.5, -0.25, 1.0]),
            omega: Some([0.0, 0.0, -2.0]),
            acc: Some([0.0, 2.0, 0.5]),
            ..Default::default()
        }))
    );
}

#[test]
fn joints_decode_in_order() {
    let mut bytes = vec![0; 4 + 216];
    bytes[..4].copy_from_slice(&[5, 19, 2, 0]);
    for (at, value) in [
        (0, [0, 0, 0x80, 0x3F]),
        (44, [0, 0, 0, 0x3F]),
        (48, [0, 0, 0, 0xC0]),
        (96, [0, 0, 0, 0x40]),
        (144, [0, 0, 0x80, 0xBE]),
    ] {
        bytes[4 + at..8 + at].copy_from_slice(&value);
    }
    bytes[4 + 192..4 + 194].copy_from_slice(&[1, 2]);
    bytes[4 + 214..].copy_from_slice(&[3, 4]);

    let row = |first: f32, last: f32| {
        let mut row = [0.0; NUM_DOF];
        (row[0], row[NUM_DOF - 1]) = (first, last);
        Some(row)
    };
    let mut errors = [0; NUM_DOF];
    (errors[0], errors[NUM_DOF - 1]) = (0x0201, 0x0403);
    assert_eq!(
        decode(&bytes),
        Ok(Reply::Sections(Sections {
            joint_pos: row(1.0, 0.5),
            joint_vel: row(-2.0, 0.0),
            joint_tau: row(2.0, 0.0),
            joint_temp: row(-0.25, 0.0),
            joint_err: Some(errors),
            ..Default::default()
        }))
    );
}

#[test]
fn battery_decodes_with_what_the_bms_has_not_reported_as_nan() {
    let mut bytes = vec![5, 20, 3, 0];
    bytes.extend([0, 0, 0, 0x40, 0, 0, 0, 0xC0, 0, 0, 0, 0x3F]);
    bytes.extend([0, 0, 0x80, 0x3F]);
    bytes.extend(f32::NAN.to_le_bytes());
    bytes.extend([0, 0, 0x80, 0x3F]);
    bytes.extend([0; 24]);
    bytes.extend([0, 0, 0, 0x40]);
    let Ok(Reply::Battery(battery)) = decode(&bytes) else {
        panic!("not a battery");
    };
    assert_eq!(
        (battery.voltage, battery.current, battery.soc),
        (2.0, -2.0, 0.5)
    );
    assert_eq!(battery.temperature, 1.0);
    assert_eq!(battery.charge_state, ChargeState::Discharging);
    let cells = battery.cells.unwrap();
    assert_eq!((cells[0], cells[7]), (1.0, 2.0));
    assert!(cells[1].is_nan());

    bytes[4..8].copy_from_slice(&f32::NAN.to_le_bytes());
    assert_eq!(decode(&bytes), Err(DecodeError::NotFinite));
}

#[test]
fn telemetry_of_the_wrong_length_or_not_finite_is_an_error() {
    for (kind, len) in [(18, 36), (19, 216), (20, 52)] {
        let mut bytes = vec![5, kind, 0, 0];
        for wrong in [0, len - 1, len + 1] {
            bytes.resize(4 + wrong, 0);
            assert_eq!(decode(&bytes), Err(DecodeError::Malformed));
        }
        bytes.resize(4 + len, 0);
        bytes[4..8].copy_from_slice(&f32::INFINITY.to_le_bytes());
        assert_eq!(decode(&bytes), Err(DecodeError::NotFinite));
    }
}
