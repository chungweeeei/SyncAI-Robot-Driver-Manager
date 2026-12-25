use std::fmt::Debug;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use rclrs::*;

use super::LOG_THROTTLE;
use super::health::SensorHealth;

/// How long a receive blocks before its thread checks whether it should stop
/// (`concurrency::BackgroundThread`). Set on the socket with `set_read_timeout`.
pub const RECV_TIMEOUT: Duration = Duration::from_millis(100);

/// The socket a robot's commands go out on: bound to an ephemeral port on any interface and
/// connected, so only the robot's own datagrams are received on it.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel,
/// not that the robot received it. A dropped command is simply lost: nothing retries it and
/// nothing notices. Every send, and every local failure, is counted in `health` for the
/// monitor's command row.
pub struct CommandSocket {
    pub socket: UdpSocket,
    target: SocketAddr,
    health: Arc<SensorHealth>,
    logger: Logger,
    /// Log prefix, e.g. `[M20]`
    tag: &'static str,
}

impl CommandSocket {
    pub fn connect(
        target: SocketAddr,
        health: Arc<SensorHealth>,
        logger: Logger,
        tag: &'static str,
    ) -> io::Result<Self> {
        let socket = UdpSocket::bind("0.0.0.0:0")?;
        socket.connect(target)?;
        Ok(Self {
            socket,
            target,
            health,
            logger,
            tag,
        })
    }

    /// `what` names the command in the warning when the send fails
    pub fn send(&self, datagram: &[u8], what: impl Debug) {
        let result = self.socket.send(datagram);
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "{} send {what:?} to {} failed: {e}",
                self.tag,
                self.target,
            );
        }
    }
}

/// One datagram's length and sender, or None when the caller should go round its loop again:
/// `RECV_TIMEOUT` passed, or the receive failed (logged, then a pause so that an error that
/// persists does not spin the thread; ECONNREFUSED on a connected socket is one: nothing listens
/// at the target yet).
pub fn receive(
    socket: &UdpSocket,
    buf: &mut [u8],
    logger: &Logger,
    tag: &str,
) -> Option<(usize, SocketAddr)> {
    match socket.recv_from(buf) {
        Ok(received) => Some(received),
        Err(e) if is_timeout(&e) => None,
        Err(e) => {
            log_warn!(logger.throttle(LOG_THROTTLE), "{tag} receive failed: {e}");
            thread::sleep(RECV_TIMEOUT);
            None
        }
    }
}

/// Whether a receive failed only because `RECV_TIMEOUT` passed (or a signal interrupted it)
fn is_timeout(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}
