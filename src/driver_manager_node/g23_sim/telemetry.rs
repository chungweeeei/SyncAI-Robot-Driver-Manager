use std::io;
use std::net::UdpSocket;
use std::sync::Arc;
use std::sync::atomic::Ordering;

use rclrs::*;
use ros_env::std_msgs::msg::Int32MultiArray;

use super::super::LOG_THROTTLE;
use super::super::concurrency::BackgroundThread;
use super::super::health::SensorHealth;
use super::super::udp;
use super::command::G23SimDriver;
use super::protocol::{self, Reply, StateReport};

/// The same topic and QoS as the text protocol's (`g23/telemetry.rs`)
pub fn create_mode(node: &Node) -> Result<Publisher<Int32MultiArray>, RclrsError> {
    node.create_publisher("mode".keep_last(10))
}

/// Starts the thread that receives the controller's State (20 Hz): each is published on `mode`,
/// and each change is logged, which is where the controller's own safety lock shows. `driver`
/// hears each too (`on_state`).
pub fn spawn(
    socket: UdpSocket,
    mode: Publisher<Int32MultiArray>,
    driver: Arc<G23SimDriver>,
    health: Arc<SensorHealth>,
    logger: Logger,
) -> io::Result<BackgroundThread> {
    socket.set_read_timeout(Some(udp::RECV_TIMEOUT))?;
    BackgroundThread::spawn("telemetry", move |running| {
        let mut last: Option<StateReport> = None;
        let mut buf = [0u8; 2048];
        while running.load(Ordering::Relaxed) {
            let Some((n, from)) = udp::receive(&socket, &mut buf, &logger, "[Telemetry]") else {
                continue;
            };
            let reply = protocol::decode(&buf[..n]);
            health.record_telemetry(from, reply.is_err());
            match reply {
                Ok(Reply::State { report, .. }) => {
                    if last.replace(report) != Some(report) {
                        log_state(&logger, &report);
                    }
                    let msg = Int32MultiArray {
                        data: vec![
                            protocol::policy_state(&report),
                            protocol::motion_state(&report),
                        ],
                        ..Default::default()
                    };
                    if let Err(e) = mode.publish(msg) {
                        log_error!(
                            logger.throttle(LOG_THROTTLE),
                            "[Telemetry] publish mode failed: {e}"
                        );
                    }
                    match driver.on_state(&report) {
                        Some(Ok(())) => log_info!(&logger, "[Command] Standing: PPO takes over"),
                        Some(Err(e)) => {
                            log_error!(&logger, "[Command] Standing, but not walking: {e}");
                        }
                        None => {}
                    }
                }
                // Results go to the command socket, never here
                Ok(Reply::CommandResult { .. }) => {}
                Err(e) => log_warn!(
                    logger.throttle(LOG_THROTTLE),
                    "[Telemetry] Dropped a datagram from {from}: {e}"
                ),
            }
        }
    })
}

fn log_state(logger: &Logger, report: &StateReport) {
    if report.locked {
        log_warn!(
            logger,
            "[Telemetry] Controller state {:?}, its safety lock is ON ({})",
            report.state,
            protocol::fault_text(report.fault),
        );
    } else {
        log_info!(logger, "[Telemetry] Controller state {:?}", report.state);
    }
}
