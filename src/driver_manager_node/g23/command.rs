use std::sync::Arc;
use std::time::Duration;

use rclrs::*;

use super::super::health::SensorHealth;
use super::super::session::UdpSession;

const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// Sends ASCII commands to the gait controller.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel,
/// not that the controller received it. A dropped command is simply lost: nothing retries it
/// and nothing notices. Every send, and every local failure, is counted in `health` for the
/// monitor's command row.
pub struct CommandLink {
    session: UdpSession,
    health: Arc<SensorHealth>,
    logger: Logger,
}

impl CommandLink {
    pub fn new(session: UdpSession, health: Arc<SensorHealth>, logger: Logger) -> Self {
        Self {
            session,
            health,
            logger,
        }
    }

    pub fn send(&self, command: &str) {
        let result = self.session.socket.send(command.as_bytes());
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {:?} failed: {e}",
                command.trim_end(),
                self.session.peer_addr,
            );
        }
    }
}
