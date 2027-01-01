//! The G23 on SyncAI-Robot-Control: its binary protocol over the same two UDP sockets as the text
//! gait controller's (`g23/`), whose endpoint parameters and topics it shares. That controller is
//! what drives the simulated robot (SyncAI-Robot-Simulation); a real G23 runs the text one.

pub mod command;
pub mod protocol;
pub mod telemetry;

use std::any::Any;
use std::error::Error;
use std::net::UdpSocket;
use std::sync::Arc;

use rclrs::*;

use super::driver::Robot;
use super::g23::parameters::G23Parameters;
use super::g23::telemetry::TelemetryPublisher;
use super::health::SensorHealth;
use command::G23SimDriver;

/// Declares the endpoints, opens both sockets and starts the telemetry thread
pub fn open(node: &Node, health: &Arc<SensorHealth>) -> Result<Robot, Box<dyn Error>> {
    let parameters = G23Parameters::declare(node)?;
    let telemetry_addr = parameters.telemetry_addr()?;
    let telemetry_socket = UdpSocket::bind(telemetry_addr)
        .map_err(|e| format!("failed to open UDP telemetry socket: {e}"))?;
    let command_addr = parameters.command_addr()?;
    let driver = Arc::new(
        G23SimDriver::connect(command_addr, Arc::clone(health), node.logger().clone())
            .map_err(|e| format!("failed to open UDP command socket: {e}"))?,
    );
    log_info!(
        node.logger(),
        "[DriverManagerNode] G23 (binary protocol v{}): telemetry on {}, command to {}",
        protocol::VERSION,
        telemetry_socket.local_addr().unwrap_or(telemetry_addr),
        command_addr,
    );
    let telemetry = telemetry::spawn(
        telemetry_socket,
        TelemetryPublisher::create(node)?,
        Arc::clone(&driver),
        Arc::clone(health),
        node.logger().clone(),
    )?;
    // Dropped in order: the thread first, then the parameters it was opened with
    let background: Box<dyn Any> = Box::new((telemetry, parameters));
    Ok((driver, background))
}
