use std::io;
use std::net::SocketAddr;
use std::sync::Arc;

use rclrs::*;

use super::super::health::SensorHealth;
use super::super::udp::CommandSocket;
use super::protocol;

/// Sends ASCII commands to the gait controller, once each and unacknowledged (`CommandSocket`)
pub struct CommandLink {
    socket: CommandSocket,
}

impl CommandLink {
    pub fn connect(
        target: SocketAddr,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> io::Result<Self> {
        Ok(Self {
            socket: CommandSocket::connect(target, health, logger, "[Command]")?,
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
        self.socket.send(command.as_bytes(), command.trim_end());
    }
}

#[cfg(test)]
#[path = "tests/command.rs"]
mod tests;
