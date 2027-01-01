use std::io;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use rclrs::*;

use super::super::concurrency::lock;
use super::super::driver::RobotDriver;
use super::super::health::SensorHealth;
use super::super::udp::CommandSocket;
use super::protocol::{self, Command, Reply, State, StateReport};

/// How long a request waits for its reply. The controller answers within its 1 ms tick; two
/// requests in a row must still fit in charge.xml's 500 ms `server_timeout`.
const REPLY_TIMEOUT: Duration = Duration::from_millis(200);

/// How long a policy switch is asked for again while the controller refuses it: it takes one only
/// 0.5 s after the last velocity that asked it to move, and the stair mode, which has just braked,
/// does not read the answer and would climb on the wrong policy.
const SWITCH_TIMEOUT: Duration = Duration::from_secs(1);
const SWITCH_RETRY: Duration = Duration::from_millis(50);

const RESULT_ACCEPTED: u8 = 0;
const RESULT_NOT_ALLOWED_IN_STATE: u8 = 2;

/// The G23 on SyncAI-Robot-Control, behind the ROS interface.
///
/// A motion key is a request the controller answers, so a refusal reaches the caller. cmd_vel is
/// forwarded once per message and not answered: the controller itself counts one older than 0.3 s
/// as zero. It is sent as asked: this controller takes real m/s and rad/s, and the text gait's
/// `scale_*` gains would make it overspeed.
pub struct G23SimDriver {
    command: CommandSocket,
    seq: AtomicU16,
    /// One exchange at a time: two threads reading the socket would take each other's replies
    exchanging: Mutex<()>,
    /// A stand-up was asked for, and the policy is to take over once the robot stands
    walk_once_standing: AtomicBool,
}

impl G23SimDriver {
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
            exchanging: Mutex::new(()),
            walk_once_standing: AtomicBool::new(false),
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

    /// Hands a robot this node stood up to PPO, from the telemetry thread. The controller waits in
    /// Stand, where it takes no velocity; the text gait went on by itself, and the backend's
    /// stand-up step and charge.xml wait for that. A stand-up asked for elsewhere (`syncai_ctl`) is
    /// left alone. `None` when there is nothing to do.
    pub fn on_state(&self, report: &StateReport) -> Option<Result<(), String>> {
        match report.state {
            State::Damping => self.walk_once_standing.store(false, Ordering::Relaxed),
            State::Stand if self.walk_once_standing.swap(false, Ordering::Relaxed) => {
                return Some(self.request(Command::Ppo));
            }
            _ => {}
        }
        None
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

    /// Sends a request and returns what `pick` takes from its reply; it skips the late reply of
    /// an exchange that timed out.
    fn exchange<T>(
        &self,
        datagram: &[u8],
        what: impl std::fmt::Debug,
        pick: impl Fn(Reply) -> Option<T>,
    ) -> Result<T, String> {
        let _one_at_a_time = lock(&self.exchanging);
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

impl RobotDriver for G23SimDriver {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        let datagram = protocol::velocity(self.next_seq(), [vx, vy, wz]);
        self.command.send(&datagram, "Velocity");
    }

    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        let command =
            protocol::command_for_key(key).ok_or_else(|| format!("Unknown motion key '{key}'"))?;
        self.request(command)?;
        self.walk_once_standing
            .store(command == Command::StandUp, Ordering::Relaxed);
        Ok(())
    }

    /// Blocks for up to `SWITCH_TIMEOUT`, without holding up another call meanwhile
    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        let command = protocol::command_for_policy(mode).ok_or_else(|| {
            format!("Policy mode {mode} is not supported by this controller (0 PPO, 1 HIMLOCO)")
        })?;
        let deadline = Instant::now() + SWITCH_TIMEOUT;
        loop {
            let refusal = match self.request(command) {
                Ok(()) => return Ok(format!("{command:?} is in charge")),
                Err(refusal) => refusal,
            };
            let walking = self
                .query_state()
                .is_ok_and(|report| matches!(report.state, State::Ppo | State::HimLoco));
            if !walking || Instant::now() >= deadline {
                return Err(refusal);
            }
            thread::sleep(SWITCH_RETRY);
        }
    }

    /// It changes how the robot moves, so the lock holds it back like a motion key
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
