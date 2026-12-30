use std::io;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::{Duration, Instant};

use rclrs::*;

use super::super::driver::RobotDriver;
use super::super::health::SensorHealth;
use super::super::udp::CommandSocket;
use super::protocol::{self, Command, Reply, StateReport};

/// How long a request waits for its reply. The controller answers within its 1 ms tick; two
/// requests in a row must still fit in charge.xml's 500 ms `server_timeout`.
const REPLY_TIMEOUT: Duration = Duration::from_millis(200);

const RESULT_ACCEPTED: u8 = 0;
const RESULT_NOT_ALLOWED_IN_STATE: u8 = 2;

/// The G23 on SyncAI-Robot-Control, behind the ROS interface.
///
/// A motion key is a request the controller answers, so a refusal reaches the caller. cmd_vel is
/// forwarded once per message and not answered: the controller itself counts one older than 0.3 s
/// as zero. It is sent as asked: this controller takes real m/s and rad/s, and the text gait's
/// `scale_*` gains would make it overspeed.
pub struct G23V3Driver {
    command: CommandSocket,
    seq: AtomicU16,
}

impl G23V3Driver {
    pub fn connect(
        target: SocketAddr,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> io::Result<Self> {
        let command = CommandSocket::connect(target, health, logger, "[Command]")?;
        command.socket.set_read_timeout(Some(REPLY_TIMEOUT))?;
        Ok(Self {
            command,
            seq: AtomicU16::new(0),
        })
    }

    fn next_seq(&self) -> u16 {
        self.seq.fetch_add(1, Ordering::Relaxed)
    }

    /// Sends the command and waits for the controller to take it. `Err` says why it did not.
    fn request(&self, command: Command) -> Result<(), String> {
        let seq = self.next_seq();
        let code = self.exchange(
            &protocol::command(seq, command),
            command,
            |reply| match reply {
                Reply::CommandResult { seq: echoed, code } if echoed == seq => Some(code),
                _ => None,
            },
        )?;
        match code {
            RESULT_ACCEPTED => Ok(()),
            RESULT_NOT_ALLOWED_IN_STATE => {
                let state = self.query_state()?.state;
                if protocol::already_done(command, state) {
                    return Ok(());
                }
                Err(format!("Controller refused {command:?} in {state:?}"))
            }
            code => Err(format!(
                "Controller refused {command:?}: {}",
                protocol::result_text(code)
            )),
        }
    }

    fn query_state(&self) -> Result<StateReport, String> {
        let seq = self.next_seq();
        self.exchange(
            &protocol::query_state(seq),
            "QueryState",
            |reply| match reply {
                Reply::State {
                    seq: echoed,
                    report,
                } if echoed == seq => Some(report),
                _ => None,
            },
        )
    }

    /// Sends a request and returns what `pick` takes from its reply. The services share one
    /// worker, so two exchanges never overlap; `pick` skips the late reply of one that timed out.
    fn exchange<T>(
        &self,
        datagram: &[u8],
        what: impl std::fmt::Debug,
        pick: impl Fn(Reply) -> Option<T>,
    ) -> Result<T, String> {
        // A cmd_vel sent while the controller was down leaves its ECONNREFUSED on the socket,
        // and the next send would report that instead of sending: an ESTOP must not be lost to it
        let _ = self.command.socket.take_error();
        self.command.send(datagram, &what);

        let deadline = Instant::now() + REPLY_TIMEOUT;
        let mut buf = [0u8; 64];
        while Instant::now() < deadline {
            match self.command.socket.recv(&mut buf) {
                Ok(n) => {
                    if let Some(value) = protocol::decode(&buf[..n]).ok().and_then(&pick) {
                        return Ok(value);
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(_) => break,
            }
        }
        Err(format!("No answer from the controller to {what:?}"))
    }
}

impl RobotDriver for G23V3Driver {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        let datagram = protocol::velocity(self.next_seq(), [vx, vy, wz]);
        self.command.send(&datagram, "Velocity");
    }

    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        let command =
            protocol::command_for_key(key).ok_or_else(|| format!("Unknown motion key '{key}'"))?;
        self.request(command)
    }

    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        Err(format!(
            "Policy mode {mode} is not supported by this controller (it has no RL policies)"
        ))
    }

    /// Nothing is ever sent for a policy mode; held back anyway, as on the M20
    fn locks_policy_mode(&self) -> bool {
        true
    }

    fn reset_safety(&self) -> Result<bool, String> {
        self.request(Command::ResetSafety).map(|()| true)
    }
}

#[cfg(test)]
#[path = "tests/command.rs"]
mod tests;
