//! DEEP Robotics Lite3's high-level UDP commands: pure functions from what the node is asked to
//! bytes on the wire. Little-endian, `#pragma pack(4)`.

use super::super::driver::ESTOP_KEY;

/// Must reach the robot at >= 2 Hz
pub const HEARTBEAT: u32 = 0x2104_0001;
/// Toggles between sitting and standing: the same code for both
pub const STAND_SIT: u32 = 0x2101_0202;
pub const SOFT_ESTOP: u32 = 0x2102_0C0E;
/// Manual -> navigation: the robot then takes the velocity commands below (and the remote's
/// sticks no longer move it)
pub const NAV_MODE: u32 = 0x2101_0C03;

pub const VEL_X: u32 = 0x0140;
pub const VEL_Y: u32 = 0x0145;
pub const VEL_YAW: u32 = 0x0141;

// The robot's accepted ranges for the three velocity commands
const MAX_VX: f64 = 1.0;
const MAX_VY: f64 = 0.5;
const MAX_WZ: f64 = 1.5;

/// `SimpleCMD {code, value, type = 0}`, 12 bytes
pub fn simple(code: u32, value: i32) -> [u8; 12] {
    let mut out = [0u8; 12];
    out[..4].copy_from_slice(&code.to_le_bytes());
    out[4..8].copy_from_slice(&value.to_le_bytes());
    out
}

/// `ComplexCMD {code, size = 8, type = 1, double data}`, 20 bytes
pub fn velocity(code: u32, value: f64) -> [u8; 20] {
    let mut out = [0u8; 20];
    out[..4].copy_from_slice(&code.to_le_bytes());
    out[4..8].copy_from_slice(&8i32.to_le_bytes());
    out[8..12].copy_from_slice(&1i32.to_le_bytes());
    out[12..].copy_from_slice(&value.to_le_bytes());
    out
}

/// One cmd_vel as the three velocity commands, each clamped to the robot's range.
/// TODO: yaw sign unmeasured on the robot; negated as the vendor's Lite3_ROS does.
pub fn velocity_commands(vx: f64, vy: f64, wz: f64) -> [[u8; 20]; 3] {
    [
        velocity(VEL_X, vx.clamp(-MAX_VX, MAX_VX)),
        velocity(VEL_Y, vy.clamp(-MAX_VY, MAX_VY)),
        velocity(VEL_YAW, (-wz).clamp(-MAX_WZ, MAX_WZ)),
    ]
}

/// `set_motion_key` -> command code: "0" stand and "2" lie down both send the toggle (the
/// robot's state is not read yet), "4" the soft emergency stop
pub fn code_for_key(key: &str) -> Option<u32> {
    match key {
        "0" | "2" => Some(STAND_SIT),
        ESTOP_KEY => Some(SOFT_ESTOP),
        _ => None,
    }
}

#[cfg(test)]
#[path = "tests/protocol.rs"]
mod tests;
