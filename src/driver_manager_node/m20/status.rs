//! What the M20 last said about itself, gathered from its reports for `driver_status`.
//!
//! Pure: no socket, no ROS type, no clock. The link's receive thread feeds it every ASDU and
//! publishes on a change; `syncai_robot_state` is the one that judges what it reads.

use super::protocol::{self as m20, ReportedError};

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Report {
    /// Reports are arriving. While false the rest is the last word heard, kept on purpose: a
    /// robot that went quiet with a fault still has it as far as anyone knows.
    pub link_alive: bool,
    /// `BasicStatus.MotionState`; None until the first basic status report
    pub motion_state: Option<i64>,
    pub hard_estop: bool,
    pub errors: Vec<ReportedError>,
}

impl Report {
    /// Takes one ASDU of any kind. True when the report changed.
    pub fn accept(&mut self, asdu: &str) -> bool {
        let before = self.clone();
        self.link_alive = true;
        if let Some(state) = m20::reported_motion_state(asdu) {
            self.motion_state = Some(state);
        }
        if let Some(hes) = m20::reported_hes(asdu) {
            self.hard_estop = hes != 0;
        }
        if let Some(errors) = m20::reported_errors(asdu) {
            self.errors = errors;
        }
        *self != before
    }

    /// The robot has gone quiet. True when that is news.
    pub fn link_lost(&mut self) -> bool {
        std::mem::replace(&mut self.link_alive, false)
    }

    pub fn soft_estop(&self) -> bool {
        self.motion_state == Some(i64::from(m20::MOTION_PARAM_SOFT_ESTOP))
    }

    /// Worth publishing: the motion state is half of what a reader wants, and the basic status
    /// report that carries it is at most 0.5 s behind any other.
    pub fn is_complete(&self) -> bool {
        self.motion_state.is_some()
    }
}

#[cfg(test)]
#[path = "tests/status.rs"]
mod tests;
