//! The G23 quadruped: its gait controller's ASCII protocol over two UDP sockets (commands out,
//! telemetry in).

pub mod command;
pub mod parameters;
pub mod protocol;
pub mod telemetry;

use std::error::Error;
use std::net::UdpSocket;
use std::sync::Arc;

use rclrs::*;

use super::concurrency::BackgroundThread;
use super::driver::{RobotDriver, VelocityGains};
use super::health::SensorHealth;
use command::CommandLink;
use parameters::{G23Parameters, VelocityScale};
use telemetry::Publishers;

/// The G23 behind the ROS interface: every call is one ASCII command on the command socket.
///
/// Nothing here stops the robot when cmd_vel stops: each cmd_vel is forwarded once, and whether
/// the robot halts without one is up to the controller's own timeout (the M20's link has a
/// watchdog of its own, `m20::link::M20Link`).
pub struct G23Driver {
    command: CommandLink,
    /// `scale_*`: read on every cmd_vel, set by `set_speed_scale` or `ros2 param set`
    scale: VelocityScale,
    logger: Logger,
}

/// What a G23 keeps alive besides its driver: the telemetry thread (which owns the telemetry
/// socket and the publishers) and the endpoint parameters, which are undeclared when dropped.
pub struct Background {
    _telemetry: BackgroundThread,
    _parameters: G23Parameters,
}

/// Declares the G23's parameters, opens both sockets and starts the telemetry thread. Any
/// failure is returned with nothing left running.
pub fn open(
    node: &Node,
    health: &Arc<SensorHealth>,
) -> Result<(Arc<G23Driver>, Background), Box<dyn Error>> {
    let scale = VelocityScale::declare(node)?;
    let parameters = G23Parameters::declare(node)?;

    let telemetry_addr = parameters.telemetry_addr()?;
    let telemetry_socket = UdpSocket::bind(telemetry_addr)
        .map_err(|e| format!("failed to open UDP telemetry socket: {e}"))?;
    let command_addr = parameters.command_addr()?;
    let command = CommandLink::connect(command_addr, Arc::clone(health), node.logger().clone())
        .map_err(|e| format!("failed to open UDP command socket: {e}"))?;
    log_info!(
        node.logger(),
        "[DriverManagerNode] G23: telemetry on {}, command to {}",
        // The address actually bound: a configured port 0 is an ephemeral one
        telemetry_socket.local_addr().unwrap_or(telemetry_addr),
        command_addr,
    );
    let gains = scale.gains();
    log_info!(
        node.logger(),
        "[DriverManagerNode] Speed scales F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
        gains.forward,
        gains.backward,
        gains.left,
        gains.right,
        gains.angular_left,
        gains.angular_right,
    );

    let driver = Arc::new(G23Driver {
        command,
        scale,
        logger: node.logger().clone(),
    });
    let telemetry = telemetry::spawn(
        telemetry_socket,
        Publishers::create(node)?,
        Arc::clone(health),
        node.get_clock(),
        node.logger().clone(),
    )?;

    Ok((
        driver,
        Background {
            _telemetry: telemetry,
            _parameters: parameters,
        },
    ))
}

impl RobotDriver for G23Driver {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        let (vx, vy, wz) = protocol::scale_velocity([vx, vy, wz], &self.scale.gains());
        self.command.axes(vx, vy, wz);
    }

    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        self.command.motion_key(key)
    }

    /// Any `mode` goes out: the controller owns the list of its RL policies
    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        self.command.policy_mode(mode);
        Ok("Policy updated".into())
    }

    /// A policy index goes out under the lock too, as it always has on the G23
    fn locks_policy_mode(&self) -> bool {
        false
    }

    fn reset_safety(&self) -> bool {
        self.command.reset_safety();
        log_info!(
            &self.logger,
            "[Safety] RESET_SAFETY sent; the controller waits for a stand command (motion key 0)"
        );
        true
    }

    fn set_speed_scale(&self, gains: VelocityGains) -> bool {
        let success = self.scale.set(gains);
        let now = self.scale.gains();
        log_info!(
            &self.logger,
            "[SetSpeedScale] Speed scales {}: F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
            if success {
                "updated"
            } else {
                "partially rejected (must be >= 0.0)"
            },
            now.forward,
            now.backward,
            now.left,
            now.right,
            now.angular_left,
            now.angular_right,
        );
        success
    }
}
