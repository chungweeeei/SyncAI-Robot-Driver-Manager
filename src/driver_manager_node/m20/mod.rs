//! DEEP Robotics' Lynx M20: its header + JSON protocol over one UDP socket, and its battery from
//! the vendor's `/BATTERY_DATA` topic.

pub mod battery;
pub mod battery_forwarder;
pub mod link;
pub mod parameters;
pub mod protocol;
pub mod status;

use std::error::Error;
use std::sync::Arc;

use rclrs::*;

use super::driver::Robot;
use super::health::SensorHealth;
use battery_forwarder::M20BatteryForwarder;
use link::{DriverStatusOutput, M20Link};
use parameters::M20Parameters;

/// What an M20 keeps alive besides its link: the battery forwarder (the link's own receive
/// thread publishes `charge_status` and `driver_status`) and its parameters, which are
/// undeclared when dropped.
struct Background {
    _battery: M20BatteryForwarder,
    _parameters: M20Parameters,
}

/// Declares the M20's parameters, opens the link (the driver) and starts the battery forwarder.
/// Any failure is returned with nothing left running.
pub fn open(node: &Node, health: &Arc<SensorHealth>) -> Result<Robot, Box<dyn Error>> {
    let parameters = M20Parameters::declare(node)?;
    let config = parameters.config()?;
    // BasicStatus.Charge, published by the link's receive thread on each change. Reliable +
    // transient local depth 1: a reader that starts mid-docking still gets the current phase.
    let charge_status =
        node.create_publisher("charge_status".keep_last(1).reliable().transient_local())?;
    // What the robot says of its own health, for syncai_robot_state; the same latched QoS,
    // which that reader mirrors
    let driver_status = DriverStatusOutput {
        publisher: node
            .create_publisher("driver_status".keep_last(1).reliable().transient_local())?,
        clock: node.get_clock(),
    };
    let link = M20Link::open(
        config,
        Arc::clone(health),
        Some(charge_status),
        Some(driver_status),
        node.logger().clone(),
    )
    .map_err(|e| format!("failed to open the M20 link: {e}"))?;
    log_info!(
        node.logger(),
        "[DriverManagerNode] M20: protocol to {} from {}; full scale vx {:.2} m/s, \
         vy {:.2} m/s, wz {:.2} rad/s; cmd_vel timeout {:.2} s",
        config.target,
        link.local_addr()
            .map_or_else(|e| e.to_string(), |a| a.to_string()),
        config.max_vx,
        config.max_vy,
        config.max_wz,
        config.cmd_timeout.as_secs_f64(),
    );

    let topic = parameters.battery_topic.get();
    log_info!(
        node.logger(),
        "[DriverManagerNode] M20: battery_state from {topic}"
    );
    let battery = M20BatteryForwarder::create(node, &topic)?;

    Ok((
        Arc::new(link),
        Box::new(Background {
            _battery: battery,
            _parameters: parameters,
        }),
    ))
}
