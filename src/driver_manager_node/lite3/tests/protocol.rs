use super::*;

fn decode_velocity(packet: &[u8; 20]) -> (u32, i32, i32, f64) {
    (
        u32::from_le_bytes(packet[..4].try_into().unwrap()),
        i32::from_le_bytes(packet[4..8].try_into().unwrap()),
        i32::from_le_bytes(packet[8..12].try_into().unwrap()),
        f64::from_le_bytes(packet[12..].try_into().unwrap()),
    )
}

#[test]
fn simple_is_code_value_and_type_zero() {
    let packet = simple(HEARTBEAT, -1);
    assert_eq!(&packet[..4], &[0x01, 0x00, 0x04, 0x21]);
    assert_eq!(&packet[4..8], &(-1i32).to_le_bytes());
    assert_eq!(&packet[8..], &[0, 0, 0, 0]);
}

#[test]
fn velocity_is_code_size_eight_type_one_and_a_double() {
    assert_eq!(
        decode_velocity(&velocity(VEL_X, 0.25)),
        (0x0140, 8, 1, 0.25)
    );
}

#[test]
fn velocity_commands_clamp_and_negate_yaw() {
    let [x, y, yaw] = velocity_commands(3.0, -0.2, 2.0);
    assert_eq!(decode_velocity(&x), (VEL_X, 8, 1, 1.0));
    assert_eq!(decode_velocity(&y), (VEL_Y, 8, 1, -0.2));
    assert_eq!(decode_velocity(&yaw), (VEL_YAW, 8, 1, -1.5));
}

#[test]
fn keys_map_to_the_toggle_and_the_estop() {
    assert_eq!(code_for_key("0"), Some(STAND_SIT));
    assert_eq!(code_for_key("2"), Some(STAND_SIT));
    assert_eq!(code_for_key("4"), Some(SOFT_ESTOP));
    assert_eq!(code_for_key("1"), None);
    assert_eq!(code_for_key(""), None);
}
