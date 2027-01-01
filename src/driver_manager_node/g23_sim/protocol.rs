//! SyncAI-Robot-Control's binary protocol, version 5: pure functions between bytes and what the
//! node is asked to. The specification is that repo's `apps/controller/src/protocol.rs`; this is
//! the subset the ROS interface needs.
//!
//! Little-endian, one message per datagram, after a 4-byte header: u8 version, u8 kind, u16
//! sequence number (chosen by a request's sender, echoed in its reply).

use std::fmt;

use super::super::battery::{Battery, ChargeState, NUM_CELLS, is_reported, mean_temperature};
use super::super::driver::ESTOP_KEY;
use super::super::g23::protocol::{NUM_DOF, Sections};

pub const VERSION: u8 = 5;
const HEADER_LEN: usize = 4;

const KIND_COMMAND: u8 = 1;
const KIND_QUERY_STATE: u8 = 2;
const KIND_VELOCITY: u8 = 3;
const KIND_COMMAND_RESULT: u8 = 16;
const KIND_STATE: u8 = 17;
const KIND_IMU: u8 = 18;
const KIND_JOINTS: u8 = 19;
const KIND_BATTERY: u8 = 20;

const FLAG_LOCKED: u8 = 0x01;
const FAULT_ESTOP: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Command {
    StandUp = 1,
    LieDown = 2,
    Damping = 3,
    EStop = 4,
    ResetSafety = 5,
    /// The MPC + WBC gait, taken only from Stand
    Lma = 6,
    /// The RL policies, taken from Stand or once stopped in the other one
    Ppo = 10,
    HimLoco = 11,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    /// Lying, no torque
    Idle = 0,
    StandUp = 1,
    Stand = 2,
    LieDown = 3,
    Damping = 4,
    Lma = 5,
    Ppo = 6,
    HimLoco = 7,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateReport {
    pub state: State,
    /// The **controller's** safety lock (not this node's `SafetyLock`): only damping until
    /// ResetSafety
    pub locked: bool,
    /// What last put the lock on, 0 for nothing. Kept as the code, so a fault added to the
    /// controller later does not hide the state.
    pub fault: u8,
}

#[expect(
    clippy::large_enum_variant,
    reason = "consumed right after decoding and never stored: not worth an allocation per packet"
)]
#[derive(Debug, PartialEq)]
pub enum Reply {
    /// The result code, 0 is accepted (`result_text`)
    CommandResult {
        seq: u16,
        code: u8,
    },
    State {
        seq: u16,
        report: StateReport,
    },
    /// The IMU or the joints, as the text protocol's sections: both are published alike
    Sections(Sections),
    Battery(Battery),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    Version(u8),
    State(u8),
    /// An unknown kind, or not that kind's length
    Malformed,
    /// A measurement that is not a finite number
    NotFinite,
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Version(got) => write!(f, "protocol version {got}, expected {VERSION}"),
            Self::State(code) => write!(f, "unknown state code {code}"),
            Self::Malformed => write!(f, "malformed message"),
            Self::NotFinite => write!(f, "a measurement that is not a finite number"),
        }
    }
}

fn header(kind: u8, seq: u16) -> Vec<u8> {
    let [low, high] = seq.to_le_bytes();
    vec![VERSION, kind, low, high]
}

pub fn command(seq: u16, command: Command) -> Vec<u8> {
    let mut out = header(KIND_COMMAND, seq);
    out.push(command as u8);
    out
}

pub fn query_state(seq: u16) -> Vec<u8> {
    header(KIND_QUERY_STATE, seq)
}

/// Body frame: forward and lateral [m/s], yaw rate [rad/s]
pub fn velocity(seq: u16, velocity: [f64; 3]) -> Vec<u8> {
    let mut out = header(KIND_VELOCITY, seq);
    for value in velocity {
        out.extend((value as f32).to_le_bytes());
    }
    out
}

pub fn decode(datagram: &[u8]) -> Result<Reply, DecodeError> {
    let Some((&[version, kind, low, high], body)) = datagram.split_first_chunk::<HEADER_LEN>()
    else {
        return Err(DecodeError::Malformed);
    };
    if version != VERSION {
        return Err(DecodeError::Version(version));
    }
    let seq = u16::from_le_bytes([low, high]);
    match (kind, body) {
        (KIND_COMMAND_RESULT, &[code]) => Ok(Reply::CommandResult { seq, code }),
        (KIND_STATE, &[state, flags, fault, _gait]) => Ok(Reply::State {
            seq,
            report: StateReport {
                state: state_from_code(state).ok_or(DecodeError::State(state))?,
                locked: flags & FLAG_LOCKED != 0,
                fault,
            },
        }),
        (KIND_IMU, body) => imu(body).map(Reply::Sections),
        (KIND_JOINTS, body) => joints(body).map(Reply::Sections),
        (KIND_BATTERY, body) => battery(body).map(Reply::Battery),
        _ => Err(DecodeError::Malformed),
    }
}

fn imu(body: &[u8]) -> Result<Sections, DecodeError> {
    let [rpy, omega, acc] = f32_rows::<3, 3>(body)?;
    Ok(Sections {
        rpy: Some(finite(rpy)?),
        omega: Some(finite(omega)?),
        acc: Some(finite(acc)?),
        ..Default::default()
    })
}

/// In the order of `g23::protocol::JOINT_NAMES`, which is the controller's too
fn joints(body: &[u8]) -> Result<Sections, DecodeError> {
    let (values, errors) = body
        .split_at_checked(4 * NUM_DOF * 4)
        .ok_or(DecodeError::Malformed)?;
    let [pos, vel, tau, temp] = f32_rows::<4, NUM_DOF>(values)?;
    let errors: &[u8; NUM_DOF * 2] = errors.try_into().map_err(|_| DecodeError::Malformed)?;
    Ok(Sections {
        joint_pos: Some(finite(pos)?),
        joint_vel: Some(finite(vel)?),
        joint_tau: Some(finite(tau)?),
        joint_temp: Some(finite(temp)?),
        joint_err: Some(std::array::from_fn(|i| {
            i32::from(u16::from_le_bytes([errors[i * 2], errors[i * 2 + 1]]))
        })),
        ..Default::default()
    })
}

/// Voltage, current and state of charge are always measured; a temperature or a cell the BMS has
/// not reported is NaN
fn battery(body: &[u8]) -> Result<Battery, DecodeError> {
    let [values] = f32_rows::<1, 13>(body)?;
    let [voltage, current, soc] = finite([values[0], values[1], values[2]])?;
    Ok(Battery {
        voltage,
        current,
        soc,
        temperature: mean_temperature([values[3], values[4]]),
        charge_state: ChargeState::from_current(current),
        cells: Some(std::array::from_fn::<_, NUM_CELLS, _>(|i| {
            let v = values[5 + i];
            if is_reported(v) { v } else { f32::NAN }
        })),
        charge: None,
        design_capacity: None,
    })
}

/// The body as exactly `ROWS` rows of `N` floats
fn f32_rows<const ROWS: usize, const N: usize>(
    body: &[u8],
) -> Result<[[f32; N]; ROWS], DecodeError> {
    if body.len() != ROWS * N * 4 {
        return Err(DecodeError::Malformed);
    }
    Ok(std::array::from_fn(|row| {
        std::array::from_fn(|i| {
            let at = (row * N + i) * 4;
            f32::from_le_bytes([body[at], body[at + 1], body[at + 2], body[at + 3]])
        })
    }))
}

fn finite<const N: usize>(values: [f32; N]) -> Result<[f32; N], DecodeError> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(values)
    } else {
        Err(DecodeError::NotFinite)
    }
}

fn state_from_code(code: u8) -> Option<State> {
    Some(match code {
        0 => State::Idle,
        1 => State::StandUp,
        2 => State::Stand,
        3 => State::LieDown,
        4 => State::Damping,
        5 => State::Lma,
        6 => State::Ppo,
        7 => State::HimLoco,
        _ => return None,
    })
}

/// `set_motion_key` -> command. "1" (locomotion) is the policy the robot also stands up into.
pub fn command_for_key(key: &str) -> Option<Command> {
    match key {
        "0" => Some(Command::StandUp),
        "1" => Some(Command::Ppo),
        "2" => Some(Command::LieDown),
        "3" => Some(Command::Damping),
        "5" => Some(Command::Lma),
        ESTOP_KEY => Some(Command::EStop),
        _ => None,
    }
}

/// `set_policy_mode` -> command, in `SetPolicyMode.srv`'s numbers
pub fn command_for_policy(mode: u8) -> Option<Command> {
    match mode {
        0 => Some(Command::Ppo),
        1 => Some(Command::HimLoco),
        _ => None,
    }
}

/// Whether `state` is already what `command` asks for: the controller refuses such a command, but
/// to a caller of `set_motion_key` (charge.xml asks for the MPC while walking in it) it is done.
pub fn already_done(command: Command, state: State) -> bool {
    matches!(
        (command, state),
        (Command::StandUp, State::StandUp | State::Stand)
            | (Command::LieDown, State::LieDown | State::Idle)
            | (Command::Lma, State::Lma)
            | (Command::Ppo, State::Ppo)
            | (Command::HimLoco, State::HimLoco)
    )
}

/// `mode` data[0], the RL policy in charge, in `set_policy_mode`'s numbers; -1 when none is, as 0
/// would read as PPO
pub fn policy_state(report: &StateReport) -> i32 {
    match report.state {
        State::Ppo => 0,
        State::HimLoco => 1,
        _ => -1,
    }
}

/// `mode` data[1], in the vocabulary its readers know (`RobotLowLevelMode.msg`): 0 stand, 1
/// locomotion (an RL policy), 2 lie down, 3 damping, 4 ESTOP, 5 MPC. A motion under way reads as
/// the one it leads to.
pub fn motion_state(report: &StateReport) -> i32 {
    match report.state {
        State::StandUp | State::Stand => 0,
        State::LieDown | State::Idle => 2,
        State::Damping if report.locked && report.fault == FAULT_ESTOP => 4,
        State::Damping => 3,
        State::Lma => 5,
        State::Ppo | State::HimLoco => 1,
    }
}

/// Why a command was refused
pub fn result_text(code: u8) -> &'static str {
    match code {
        0 => "accepted",
        1 => "its safety lock is on (release it with set_safety_lock false)",
        2 => "not allowed in its current state",
        3 => "a joint is outside its range",
        4 => "the joints are not at rest",
        5 => "a motor reports a fault",
        6 => "the IMU or the motors are not reporting",
        7 => "it does not know the command",
        8 => "that controller is not configured",
        9 => "it has no estimate of its position and velocity",
        10 => "the MPC could not be started",
        _ => "unknown reason",
    }
}

pub fn fault_text(code: u8) -> &'static str {
    match code {
        0 => "none",
        1 => "ESTOP",
        2 => "the IMU or the motors stopped reporting",
        3 => "stand-up rejected (joint range or motor fault)",
        4 => "stand-up timed out",
        5 => "motor fault, every motor disabled",
        6 => "the LMA kept failing",
        7 => "the body tilted too far",
        8 => "the RL policy kept failing",
        _ => "unknown fault",
    }
}

#[cfg(test)]
#[path = "tests/protocol.rs"]
mod tests;
