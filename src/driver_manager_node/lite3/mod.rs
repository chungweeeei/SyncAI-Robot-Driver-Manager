//! DEEP Robotics' Lite3: its high-level UDP commands (workspace `docs/lite3_udp_api.md`) to the
//! motion host, and its state reports counted for the monitor.

pub mod link;
pub mod parameters;
pub mod protocol;

use std::error::Error;
use std::sync::Arc;

use rclrs::*;

use super::health::SensorHealth;
use link::Lite3Link;
use parameters::Lite3Parameters;

/// What a Lite3 keeps alive besides its link: its parameters, undeclared when dropped
pub struct Background {
    _parameters: Lite3Parameters,
}

/// Declares the Lite3's parameters and opens the link (the driver)
pub fn open(
    node: &Node,
    health: &Arc<SensorHealth>,
) -> Result<(Arc<Lite3Link>, Background), Box<dyn Error>> {
    let parameters = Lite3Parameters::declare(node)?;
    let config = parameters.config()?;
    let link = Lite3Link::open(config, Arc::clone(health), node.logger().clone())
        .map_err(|e| format!("failed to open the Lite3 link: {e}"))?;
    log_info!(
        node.logger(),
        "[DriverManagerNode] Lite3: commands to {} from {}, state on {}; cmd_vel timeout {:.2} s",
        config.target,
        link.local_addr()
            .map_or_else(|e| e.to_string(), |a| a.to_string()),
        link.state_addr(),
        config.cmd_timeout.as_secs_f64(),
    );
    Ok((
        Arc::new(link),
        Background {
            _parameters: parameters,
        },
    ))
}
