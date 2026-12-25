use std::any::Any;
use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::livox_ros_driver2::msg::CustomMsg;
use ros_env::sensor_msgs::msg::{CompressedImage, Imu, PointCloud2};

use super::concurrency::BackgroundThread;
use super::health::{self, Camera, SensorHealth, Status, Thresholds};
use super::parameters::{LidarMsgType, LidarTopics};
use super::safety::SafetyLock;

// Statuses are re-evaluated this often, so a transition is logged within half a second of the
// stream crossing its timeout. The thread sleeps in short steps to notice shutdown quickly.
const EVALUATE_PERIOD: Duration = Duration::from_millis(500);
const SLEEP_STEP: Duration = Duration::from_millis(100);

/// The lidar and camera topics, subscribed only to count them: nothing here uses their data.
///
/// One worker of their own, so the cameras' JPEGs and the lidar IMU's 200 Hz never queue
/// behind cmd_vel or a service. Every subscription is best-effort, which matches both a
/// reliable and a best-effort publisher. Which lidar topics, and why, is each robot's params
/// file's (`params/models/<robot_model>.yaml`).
pub struct SensorSubscriptions {
    _worker: Worker<Arc<SensorHealth>>,
    /// A subscription of whichever message type `monitor_lidar_type` names, held only to stay
    /// subscribed
    _lidar_cloud: Box<dyn Any>,
    _lidar_imu: WorkerSubscription<Imu, Arc<SensorHealth>>,
    _cameras: [WorkerSubscription<CompressedImage, Arc<SensorHealth>>; 2],
}

impl SensorSubscriptions {
    pub fn create(
        node: &Node,
        health: Arc<SensorHealth>,
        lidar: &LidarTopics,
    ) -> Result<Self, RclrsError> {
        let worker = node.create_worker(health);

        let lidar_cloud: Box<dyn Any> = match lidar.cloud_type {
            // CustomMsg is what the Livox driver publishes in the nav and mapping sessions
            // (xfer_format 1). The CALIBRATION session switches it to PointCloud2, but that
            // session does not run this node.
            LidarMsgType::Livox => Box::new(worker.create_subscription(
                lidar.cloud.sensor_data_qos(),
                |health: &mut Arc<SensorHealth>, msg: CustomMsg| {
                    health.record_lidar_cloud(msg.point_num);
                },
            )?),
            // An unorganised cloud has height 1, so width x height is the point count either way
            LidarMsgType::PointCloud2 => Box::new(worker.create_subscription(
                lidar.cloud.sensor_data_qos(),
                |health: &mut Arc<SensorHealth>, msg: PointCloud2| {
                    health.record_lidar_cloud(msg.width.saturating_mul(msg.height));
                },
            )?),
        };

        Ok(Self {
            _lidar_cloud: lidar_cloud,
            _lidar_imu: worker.create_subscription(
                lidar.imu.sensor_data_qos(),
                |health: &mut Arc<SensorHealth>, _msg: Imu| health.record_lidar_imu(),
            )?,
            // syncai_camera_feeder runs one node per camera, each in its own namespace
            _cameras: [
                worker.create_subscription(
                    "front/image_raw/compressed".sensor_data_qos(),
                    |health: &mut Arc<SensorHealth>, msg: CompressedImage| {
                        health.record_camera(Camera::Front, msg.data.len());
                    },
                )?,
                worker.create_subscription(
                    "rear/image_raw/compressed".sensor_data_qos(),
                    |health: &mut Arc<SensorHealth>, msg: CompressedImage| {
                        health.record_camera(Camera::Rear, msg.data.len());
                    },
                )?,
            ],
            _worker: worker,
        })
    }
}

/// Starts the thread that prints the status table and logs transitions; dropping the handle
/// stops and joins it.
pub fn spawn(
    health: Arc<SensorHealth>,
    safety: Arc<SafetyLock>,
    thresholds: Thresholds,
    report_period: Duration,
    logger: Logger,
) -> io::Result<BackgroundThread> {
    let monitor = MonitorLoop {
        health,
        safety,
        thresholds,
        report_period,
        logger,
    };
    BackgroundThread::spawn("monitor", move |running| monitor.run(running))
}

struct MonitorLoop {
    health: Arc<SensorHealth>,
    safety: Arc<SafetyLock>,
    thresholds: Thresholds,
    report_period: Duration,
    logger: Logger,
}

impl MonitorLoop {
    fn run(&self, running: &AtomicBool) {
        let started = Instant::now();
        let mut previous = health::INITIAL_STATUSES;
        let mut next_evaluate = started;
        let mut next_report = started + self.report_period;

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();
            if now >= next_evaluate {
                next_evaluate = now + EVALUATE_PERIOD;
                let rows = self
                    .health
                    .rows(now, &self.thresholds, self.safety.is_engaged());

                for (row, prev) in rows.iter().zip(previous.iter_mut()) {
                    if row.status != *prev {
                        self.log_transition(row, *prev);
                        *prev = row.status;
                    }
                }

                if now >= next_report {
                    next_report = now + self.report_period;
                    log_info!(
                        &self.logger,
                        "{}",
                        health::render_table(now - started, &rows)
                    );
                }
            }
            thread::sleep(SLEEP_STEP);
        }
    }

    fn log_transition(&self, row: &health::Row, from: Status) {
        // OK <-> IDLE is the command link starting and stopping with cmd_vel: normal, and
        // frequent while someone teleoperates, so it is left to the periodic table
        if row.status.is_healthy() && from.is_healthy() {
            return;
        }
        let line = format!(
            "[Monitor] {}: {} -> {} (last message {} ago; {})",
            row.name,
            from.label(),
            row.status.label(),
            health::format_age(row.age),
            row.detail,
        );
        if row.status.is_healthy() {
            log_info!(&self.logger, "{line}");
        } else {
            log_warn!(&self.logger, "{line}");
        }
    }
}
