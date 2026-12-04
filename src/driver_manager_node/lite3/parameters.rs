use rclrs::*;
use std::error::Error;
use std::time::Duration;

use super::super::parameters::{read_only_at_least, read_only_port, read_only_text, socket_addr};
use super::link::Lite3Config;
use std::sync::Arc;

/// The Lite3's motion host, the port it reports its state to, and the cmd_vel watchdog
pub struct Lite3Parameters {
    pub motion_host_ip: ReadOnlyParameter<Arc<str>>,
    pub motion_host_port: ReadOnlyParameter<i64>,
    pub state_port: ReadOnlyParameter<i64>,
    pub cmd_timeout: ReadOnlyParameter<f64>,
}

impl Lite3Parameters {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        Ok(Self {
            motion_host_ip: read_only_text(
                node,
                "motion_host_ip",
                "192.168.1.120",
                "Lite3 motion host address (its high-level UDP command server)",
            )?,
            motion_host_port: read_only_port(
                node,
                "motion_host_port",
                43893,
                "Lite3 UDP command port",
            )?,
            state_port: read_only_port(
                node,
                "state_port",
                43897,
                "local UDP port the Lite3 reports its state to (its network.toml target_port)",
            )?,
            // Not zero: a zero timeout would stop every command
            cmd_timeout: read_only_at_least(
                node,
                "cmd_timeout",
                0.2,
                0.05,
                "seconds a cmd_vel is re-sent at 20 Hz before the Lite3 is sent a stop",
            )?,
        })
    }

    pub fn config(&self) -> Result<Lite3Config, Box<dyn Error>> {
        Ok(Lite3Config {
            target: socket_addr(
                "motion_host",
                &self.motion_host_ip.get(),
                self.motion_host_port.get(),
            )?,
            state_addr: socket_addr("state", "0.0.0.0", self.state_port.get())?,
            cmd_timeout: Duration::from_secs_f64(self.cmd_timeout.get()),
        })
    }
}
