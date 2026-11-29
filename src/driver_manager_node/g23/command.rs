use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;

use rclrs::*;

use super::super::LOG_THROTTLE;
use super::super::health::SensorHealth;
use super::super::udp;
use super::protocol;

/// Sends ASCII commands to the gait controller.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel,
/// not that the controller received it. A dropped command is simply lost: nothing retries it
/// and nothing notices. Every send, and every local failure, is counted in `health` for the
/// monitor's command row.
pub struct CommandLink {
    socket: UdpSocket,
    target: SocketAddr,
    health: Arc<SensorHealth>,
    logger: Logger,
}

impl CommandLink {
    pub fn connect(
        target: SocketAddr,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> io::Result<Self> {
        Ok(Self {
            socket: udp::connect(target)?,
            target,
            health,
            logger,
        })
    }

    /// A velocity already scaled for the gait (`protocol::scale_velocity`)
    pub fn axes(&self, vx: f64, vy: f64, wz: f64) {
        self.send(&protocol::axes_command(vx, vy, wz));
    }

    /// `Err` is the refusal's message: an unknown key, nothing sent
    pub fn motion_key(&self, key: &str) -> Result<(), String> {
        let wire = protocol::motion_key_command(key)
            .ok_or_else(|| format!("Unknown motion key '{key}'"))?;
        self.send(wire);
        Ok(())
    }

    pub fn policy_mode(&self, mode: u8) {
        self.send(&protocol::policy_mode_command(mode));
    }

    pub fn reset_safety(&self) {
        self.send(protocol::RESET_SAFETY_COMMAND);
    }

    fn send(&self, command: &str) {
        let result = self.socket.send(command.as_bytes());
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {} failed: {e}",
                command.trim_end(),
                self.target,
            );
        }
    }
}

#[cfg(test)]
#[path = "tests/command.rs"]
mod tests;
