//! The G23 quadruped: its gait controller's ASCII protocol over two UDP sockets (commands out,
//! telemetry in).

pub mod command;
pub mod parameters;
pub mod protocol;
pub mod telemetry;
