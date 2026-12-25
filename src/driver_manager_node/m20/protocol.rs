//! The DEEP Robotics Lynx M20's control protocol, as pure functions.
//!
//! Like `g23/protocol.rs` (the G23 gait controller's ASCII), nothing here touches a socket, a Node
//! or a ROS message type, so all of it runs under `cargo test` without a robot.
//!
//! Source: "Lynx M20 Series Software Development Manual (Beta)" V0.0.9-0 (2025-08-21), section 1
//! ("Inspection Communication Protocol"), cross-checked against DEEP Robotics' own keyboard
//! teleop script. The robot is the UDP server (10.21.31.103:30000 on its internal LAN); every
//! datagram is a 16-byte header followed by one JSON ASDU:
//!
//! ```text
//! EB 91 EB 90 | ASDU length u16 LE | message id u16 LE | 0x01 (JSON) | 7 x 0x00 | ASDU
//! {"PatrolDevice":{"Type":<u32>,"Command":<u32>,"Time":"YYYY-MM-DD HH:MM:SS","Items":{...}}}
//! ```
//!
//! Only what stand / lie down / stop / move / switch gait needs is here: heartbeat (100/100),
//! usage mode (1101/5), motion state (2/22), the axis command (2/21) and the gait switch (2/23),
//! plus reading `MotionState`, `Gait`, `Charge` and `HES` back out of the robot's basic status
//! report (1002/6) and the fault list out of its abnormal status report (1002/3). Docking is started by the robot's own DDS service `/CHARGE`, not over this
//! protocol: robot01 never answered the 2/24 of an old manual's appendix (2026-11-30).
//! The JSON is written by hand: every body is a fixed shape of numbers, which keeps the package
//! free of a serde dependency.

use super::super::driver::ESTOP_KEY;

/// The four synchronisation bytes every datagram starts with, in both directions
pub const SYNC: [u8; 4] = [0xEB, 0x91, 0xEB, 0x90];
pub const HEADER_LEN: usize = 16;
/// Header byte 8: the ASDU is JSON (0x00 would be XML)
const ASDU_JSON: u8 = 0x01;

/// (Type, Command) of each message this node sends
pub const HEARTBEAT: (u32, u32) = (100, 100);
pub const USAGE_MODE: (u32, u32) = (1101, 5);
pub const MOTION_STATE: (u32, u32) = (2, 22);
pub const AXIS: (u32, u32) = (2, 21);
/// Gait switch (manual 1.2.4). Not in DEEP Robotics' keyboard script, which only reads `Gait`
/// back; the (Type, Command) and `GaitParam` values are the manual's, as an earlier in-house M20
/// bridge (`robot_bridge`'s `send_gait_switch`) sent them.
pub const GAIT: (u32, u32) = (2, 23);

/// `Mode` of the usage-mode switch: axis commands are honoured only in Regular mode (0);
/// Navigation mode (1) hands the robot to the vendor's own navigation, Assist (2) to its
/// obstacle avoidance.
pub const USAGE_MODE_REGULAR: i32 = 0;

/// `MotionParam` values of the motion-state switch this node sends (the manual's table also has
/// Idle 0, Power-on Damping 3 and Standard Motion State 6)
pub const MOTION_PARAM_STAND: i32 = 1;
/// Soft Emergency Stop: the M20's counterpart of the G23's `ESTOP` (motion key 4)
pub const MOTION_PARAM_SOFT_ESTOP: i32 = 2;
pub const MOTION_PARAM_SIT: i32 = 4;

/// The `set_motion_key` keys the M20 answers, mapped to its `MotionParam`. The keys are the
/// G23's (`syncai_common/SetMotionKey`); only these three have an M20 meaning so far.
pub fn motion_param_for_key(key: &str) -> Option<i32> {
    match key {
        "0" => Some(MOTION_PARAM_STAND),
        "2" => Some(MOTION_PARAM_SIT),
        ESTOP_KEY => Some(MOTION_PARAM_SOFT_ESTOP),
        _ => None,
    }
}

/// `GaitParam` of the gait switch: the standard (non-agile) Basic and Stair gaits, the two the
/// axis command drives (manual 1.2.5). The manual's table also has the agile gaits, 0x3002 flat
/// and 0x3003 stairs, which nothing here sends yet.
pub const GAIT_PARAM_BASIC: i32 = 0x1001;
pub const GAIT_PARAM_STAIRS: i32 = 0x1003;

/// The `set_policy_mode` modes the M20 answers, mapped to its `GaitParam`: 0 the flat (Basic)
/// gait, 1 the stair gait. 1 is what the controllers' stair mode sends (`stair_policy_mode: 1`,
/// HIMLOCO on the G23), so the same call climbs on either robot.
pub fn gait_param_for_policy(mode: u8) -> Option<i32> {
    match mode {
        0 => Some(GAIT_PARAM_BASIC),
        1 => Some(GAIT_PARAM_STAIRS),
        _ => None,
    }
}

/// A human name for a reported `Gait`, for the log. The basic status report numbers its gaits
/// differently from the `GaitParam` sent: DEEP Robotics' keyboard script reads 1 as Basic and 14
/// as Stair, the only two it names.
pub fn gait_name(gait: i64) -> &'static str {
    match gait {
        // robot01 reports the GaitParam it was sent, 0x1001 / 0x1003, not the keyboard script's
        // 1 / 14: both are read, or the log says "unknown" after every switch
        1 | 0x1001 => "basic",
        14 | 0x1003 => "stair",
        // Not in the manual: what robot01 reported while /CHARGE docked it (2026-11-30)
        0x3001 => "docking (0x3001)",
        0x3004 => "docking (0x3004)",
        _ => "unknown",
    }
}

/// A human name for a reported `MotionState`, for the log. The manual lists 0-8; 17 is what
/// DEEP Robotics' teleop script calls "RL control / standing" and is not in the manual.
pub fn motion_state_name(state: i64) -> &'static str {
    match state {
        0 => "idle",
        1 => "stand",
        2 => "soft emergency stop",
        3 => "power-on damping",
        4 => "sitting",
        6 => "standard motion",
        8 => "agile motion",
        17 => "RL control (standing)",
        _ => "unknown",
    }
}

/// A human name for a reported `Charge` (manual 1.3.1.1), for the log
pub fn charge_name(charge: i64) -> &'static str {
    match charge {
        0 => "idle",
        1 => "entering dock",
        2 => "charging",
        3 => "exiting dock",
        4 => "error",
        5 => "on the dock, not charging",
        _ => "unknown",
    }
}

/// cmd_vel [m/s or rad/s] -> the axis command's ratio of the robot's maximum speed.
///
/// The axis command takes no unit: each value in [-1, 1] is a fraction of the gait's maximum
/// speed on that axis, so `max` is that maximum in cmd_vel's unit. A non-finite command or a
/// non-positive `max` gives 0, never a full-speed command.
pub fn velocity_ratio(value: f64, max: f64) -> f64 {
    if !value.is_finite() || max.is_nan() || max <= 0.0 {
        return 0.0;
    }
    (value / max).clamp(-1.0, 1.0)
}

pub fn heartbeat_items() -> String {
    "{}".into()
}

pub fn usage_mode_items(mode: i32) -> String {
    format!("{{\"Mode\":{mode}}}")
}

pub fn motion_state_items(param: i32) -> String {
    format!("{{\"MotionParam\":{param}}}")
}

/// The gait switch's Items, `GaitParam` as a decimal number (JSON has no hex literal)
pub fn gait_items(param: i32) -> String {
    format!("{{\"GaitParam\":{param}}}")
}

/// The axis command's Items. Z / Roll / Pitch are always 0: only X, Y and Yaw act in the Basic
/// and Stair gaits (manual 1.2.5). Each value is clamped to [-1, 1] again here, so nothing out of
/// range reaches the wire whatever the caller did.
pub fn axis_items(x: f64, y: f64, yaw: f64) -> String {
    let c = |v: f64| {
        if v.is_finite() {
            v.clamp(-1.0, 1.0)
        } else {
            0.0
        }
    };
    format!(
        "{{\"X\":{:.4},\"Y\":{:.4},\"Z\":0.0,\"Roll\":0.0,\"Pitch\":0.0,\"Yaw\":{:.4}}}",
        c(x),
        c(y),
        c(yaw)
    )
}

/// The JSON ASDU. `items` must already be a JSON object (one of the `*_items` functions).
pub fn asdu(kind: (u32, u32), time: &str, items: &str) -> String {
    format!(
        "{{\"PatrolDevice\":{{\"Type\":{},\"Command\":{},\"Time\":\"{time}\",\"Items\":{items}}}}}",
        kind.0, kind.1
    )
}

/// Header + ASDU, ready for `send`. The ASDU length field is a u16, so a longer ASDU is refused
/// (nothing this module builds comes close).
pub fn packet(message_id: u16, asdu: &str) -> Option<Vec<u8>> {
    let len = u16::try_from(asdu.len()).ok()?;
    let mut out = Vec::with_capacity(HEADER_LEN + asdu.len());
    out.extend_from_slice(&SYNC);
    out.extend_from_slice(&len.to_le_bytes());
    out.extend_from_slice(&message_id.to_le_bytes());
    out.push(ASDU_JSON);
    out.extend_from_slice(&[0u8; 7]);
    out.extend_from_slice(asdu.as_bytes());
    Some(out)
}

/// The JSON ASDU of a received datagram, or None when it is not one of ours (wrong sync bytes,
/// XML, truncated, not UTF-8)
pub fn parse_packet(datagram: &[u8]) -> Option<&str> {
    if datagram.len() < HEADER_LEN || datagram[..4] != SYNC || datagram[8] != ASDU_JSON {
        return None;
    }
    let len = usize::from(u16::from_le_bytes([datagram[4], datagram[5]]));
    let body = datagram.get(HEADER_LEN..HEADER_LEN + len)?;
    std::str::from_utf8(body).ok()
}

/// `BasicStatus.MotionState` out of a basic status report (1002/6), the only report that
/// carries the key. A plain key search rather than a JSON parser: the value is a bare integer,
/// and the manual's own sample of this report is not valid JSON (full-width colons), so a strict
/// parser would buy nothing but a dependency.
pub fn reported_motion_state(asdu: &str) -> Option<i64> {
    reported_integer(asdu, "MotionState")
}

/// `BasicStatus.Gait` out of a basic status report (1002/6), numbered as `gait_name` reads it
pub fn reported_gait(asdu: &str) -> Option<i64> {
    reported_integer(asdu, "Gait")
}

/// `BasicStatus.Charge` out of a basic status report (1002/6): 0 idle, 1 entering the dock,
/// 2 charging, 3 exiting the dock, 4 error, 5 on the dock but not charging (`charge_name`). The
/// device report's per-pack flags are `chargeLeft` / `chargeRight`, which this exact, quoted key
/// does not match.
pub fn reported_charge(asdu: &str) -> Option<i64> {
    reported_integer(asdu, "Charge")
}

/// `BasicStatus.HES` out of a basic status report (1002/6): 1 while the hard emergency stop
/// button is pressed
pub fn reported_hes(asdu: &str) -> Option<i64> {
    reported_integer(asdu, "HES")
}

/// One entry of the abnormal status report: the robot's `errorCode`, and `component`, its bit
/// mask of the joints or battery packs concerned (manual 1.3.2, note 7)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReportedError {
    pub code: u32,
    pub component: u32,
}

/// The faults in an abnormal status report (1002/3), or None when `asdu` is not one. The robot
/// sends it at 2 Hz and says "no fault" as one entry with `errorCode` 0 (robot01, 2026-12-01),
/// which is dropped here: an empty list is a report of no fault. The heartbeat's answer carries
/// an `ErrorCode` of its own, in another case and outside any `ErrorList`.
pub fn reported_errors(asdu: &str) -> Option<Vec<ReportedError>> {
    let list = &asdu[asdu.find("\"ErrorList\"")?..];
    let list = &list[list.find('[')? + 1..];
    let list = &list[..list.find(']')?];
    let errors = list
        .split('{')
        .filter_map(|entry| {
            let code = reported_integer(entry, "errorCode")?;
            let component = reported_integer(entry, "component").unwrap_or(0);
            // A number that does not fit is still a fault the robot reported: kept, as a code
            // no table names
            Some(ReportedError {
                code: u32::try_from(code).unwrap_or(u32::MAX),
                component: u32::try_from(component).unwrap_or(0),
            })
        })
        .filter(|error| error.code != 0)
        .collect();
    Some(errors)
}

/// The autonomous charging errors (0x85xx, Autonomous Charging Manual V1.0.1-0, 3): the robot
/// ends the charge and stands, so they end a docking, never latch ERROR.
fn is_charging_error(code: u32) -> bool {
    code & 0xFF00 == 0x8500
}

/// The manual's name for an `errorCode` (1.3.2), "unknown" for one it does not list
pub fn error_name(code: u32) -> &'static str {
    match code {
        0x8001 => "Motor Temperature Warning",
        0x8002 => "Motor Over-temperature Protection",
        0x8003 => "Motor Temperature Critical Shutdown",
        0x8007 => "Joint Driver Over-temperature",
        0x8008 => "Driver Undervoltage Protection",
        0x8009 => "Driver Overvoltage Protection",
        0x8012 => "Joint Driver Communication Timeout",
        0x8016 => "No Encoder Value",
        0x8020 => "Driver Overcurrent Protection",
        0x8021 => "Temperature Sensor Disconnected",
        0x8022 => "Joint Angle Limit Exceeded",
        0x8024 => "Joint Data is NaN",
        0x8025 => "Joint Data Update Error",
        0x8027 => "Body Attitude Error",
        0x8028 => "Driver Status Error",
        0x8029 => "Motion Attitude Error",
        0x8030 => "Joint Driver Over-temperature Warning",
        0x8102 => "Low Battery Warning",
        0x8103 => "Protected Battery Level",
        0x8106 => "Battery Output Minimum Voltage Protection",
        0x8107 => "Battery Discharge Over-temperature Protection",
        0x8108 => "Battery Cell Undervoltage Protection",
        0x8112 => "Battery Discharge Low-temperature Protection",
        0x8115 => "Battery Charging Over-temperature Protection",
        0x8116 => "Battery Charge Low-temperature Protection",
        0x8117 => "Battery Cell Overvoltage Protection",
        0x8118 => "Battery Pack Overvoltage Protection",
        0x8119 => "Battery Pack Undervoltage Protection",
        0x8120 => "Battery Charging Overcurrent Protection",
        0x8121 => "Battery Discharge Overcurrent Protection",
        0x8122 => "Short Circuit Protection",
        0x8123 => "Battery Front-end Detection IC Error",
        0x8124 => "Battery Software MOS Lock",
        0x8125 => "Battery Discharge Over-temperature Warning",
        0x8126 => "Battery Discharge Low-temperature Warning",
        0x8127 => "Battery Charging Over-temperature Warning",
        0x8128 => "Battery Charging Low-temperature Warning",
        0x8129 => "Battery Output Minimum Voltage Warning",
        0x8201 => "CPU Usage Overload Warning",
        0x8202 => "CPU Temperature Overheat Warning",
        0x8211 => "CPU Usage Overload Protection",
        0x8212 => "CPU Temperature Overheat Protection",
        0x8501 => "Location Information Timeout",
        0x8502 => "Localization Startup Failure",
        0x8503 => "No Location Information",
        0x8506 => "No Current",
        0x8509 => "Charging Dock Entry Timeout",
        0x8510 => "Charging Dock Exit Timeout",
        _ => "unknown",
    }
}

/// Whether the robot only warns about `code`. Everything else, a code the manual does not
/// list included, is read as the robot protecting itself: an unknown fault must not pass as
/// harmless. A charging error, listed or not, is a warning.
pub fn error_is_warning(code: u32) -> bool {
    is_charging_error(code) || error_name(code).ends_with("Warning")
}

/// The bare integer after the first `"<key>":` in `asdu`
fn reported_integer(asdu: &str, key: &str) -> Option<i64> {
    let quoted = format!("\"{key}\"");
    let rest = &asdu[asdu.find(&quoted)? + quoted.len()..];
    let rest = rest.trim_start().strip_prefix(':')?.trim_start();
    let end = rest
        .char_indices()
        .find(|&(i, c)| !(c.is_ascii_digit() || (i == 0 && c == '-')))
        .map_or(rest.len(), |(i, _)| i);
    rest[..end].parse().ok()
}

/// "YYYY-MM-DD HH:MM:SS" for the ASDU's `Time` field, from seconds since the Unix epoch, in UTC.
///
/// The manual asks for local time, but std has no time zone database and the field is not known
/// to be read by the robot (its samples all say 2023-01-01). UTC keeps the package free of a
/// chrono dependency; switch if the robot turns out to care.
pub fn timestamp(unix_secs: u64) -> String {
    // Howard Hinnant's civil_from_days
    let days = i64::try_from(unix_secs / 86_400).unwrap_or(0);
    let rem = unix_secs % 86_400;
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}",
        rem / 3_600,
        rem % 3_600 / 60,
        rem % 60
    )
}

#[cfg(test)]
#[path = "tests/protocol.rs"]
mod tests;
