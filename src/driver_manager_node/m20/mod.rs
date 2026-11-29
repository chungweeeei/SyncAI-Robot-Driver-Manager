//! DEEP Robotics' Lynx M20: its header + JSON protocol over one UDP socket, and its battery from
//! the vendor's `/BATTERY_DATA` topic.

pub mod battery;
pub mod battery_forwarder;
pub mod link;
pub mod parameters;
pub mod protocol;
