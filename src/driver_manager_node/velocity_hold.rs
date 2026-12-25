use std::sync::Mutex;
use std::time::{Duration, Instant};

use super::concurrency::lock;

/// How often a robot's send thread asks for the next command. 20 Hz is what both the M20's
/// manual (1.2.5) and the Lite3 ask for.
pub const SEND_PERIOD: Duration = Duration::from_millis(50);

/// UDP is lossy and a lost stop leaves the robot walking, so every stop goes out this many times
/// (the backend's teleop repeats its stops the same way)
pub const STOP_REPEATS: u8 = 3;

/// The newest cmd_vel, held for a send thread that re-sends it: the cmd_vel watchdog of a robot
/// that has none of its own (M20, Lite3). A publisher that dies mid-motion must not leave the
/// robot walking, so a command older than `timeout` turns into `STOP_REPEATS` zeros, then
/// silence.
pub struct VelocityHold {
    timeout: Duration,
    state: Mutex<State>,
}

/// Under one lock, so `clear` cancels the command and its trailing stops at once
#[derive(Default)]
struct State {
    /// `[x, y, yaw]` in the robot's own units, and when it arrived
    velocity: Option<([f64; 3], Instant)>,
    stops_left: u8,
}

impl VelocityHold {
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            state: Mutex::default(),
        }
    }

    pub fn set(&self, velocity: [f64; 3]) {
        lock(&self.state).velocity = Some((velocity, Instant::now()));
    }

    /// Drops the command and the stops it still owes
    pub fn clear(&self) {
        *lock(&self.state) = State::default();
    }

    /// What to send now, None for nothing. The lock is released on return, so cmd_vel never
    /// waits on a send.
    pub fn next(&self, now: Instant) -> Option<[f64; 3]> {
        let mut state = lock(&self.state);
        match state.velocity {
            Some((velocity, received)) if now.duration_since(received) <= self.timeout => {
                state.stops_left = STOP_REPEATS;
                Some(velocity)
            }
            _ if state.stops_left > 0 => {
                state.stops_left -= 1;
                Some([0.0; 3])
            }
            _ => None,
        }
    }
}

#[cfg(test)]
#[path = "tests/velocity_hold.rs"]
mod tests;
