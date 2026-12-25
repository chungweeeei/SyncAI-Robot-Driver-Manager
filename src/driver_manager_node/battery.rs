//! The robot's battery as this node reports it: one `Battery` reading from either robot's
//! source (the G23's `BMS_V2` telemetry, the M20's `/BATTERY_DATA`), and the one
//! `battery_state` message and publisher both are published through.

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::Header;

/// Cells in `Battery::cells`: the G23's pack, the only one that reports its cells
pub const NUM_CELLS: usize = 8;

/// Below this current magnitude [A] the pack is neither charging nor discharging; the same
/// deadband as the G23 controller's own BMS code
const IDLE_CURRENT: f32 = 0.1;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Battery {
    pub voltage: f32,
    pub current: f32,
    /// State of charge as reported by the BMS, 0-100 (not 0-1)
    pub soc: f32,
    /// Mean of the thermistors that reported a value; NaN if none did
    pub temperature: f32,
    pub charge_state: ChargeState,
    /// Per-cell voltages, only when the packet carries all of them; NaN for a cell not read yet
    pub cells: Option<[f32; NUM_CELLS]>,
    /// Remaining charge [Ah]; None on the G23, whose BMS packet does not carry it
    pub charge: Option<f32>,
    /// Nominal capacity [Ah]; None on the G23, as `charge`
    pub design_capacity: Option<f32>,
}

/// Derived from the current sign (BatteryState: negative while discharging), not from the G23
/// BMS's mode field: that follows the CHG FET bit, which is also set during normal discharge, so
/// it can read "charging" while the robot is walking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChargeState {
    Charging,
    Discharging,
    Idle,
}

impl ChargeState {
    pub fn from_current(current: f32) -> Self {
        if current > IDLE_CURRENT {
            Self::Charging
        } else if current < -IDLE_CURRENT {
            Self::Discharging
        } else {
            Self::Idle
        }
    }
}

/// Whether a BMS reading was taken at all: both robots send 0 for a sensor not read yet
pub fn is_reported(value: f32) -> bool {
    value.is_finite() && value != 0.0
}

/// Mean of the thermistors that reported a value (a plain mean would be dragged toward zero by a
/// missing one), NaN if none did
pub fn mean_temperature(readings: impl IntoIterator<Item = f32>) -> f32 {
    let temps: Vec<f32> = readings.into_iter().filter(|&t| is_reported(t)).collect();
    if temps.is_empty() {
        return f32::NAN;
    }
    temps.iter().sum::<f32>() / temps.len() as f32
}

/// `battery_state`, reliable depth 10. Both robots publish it through this one, so its readers
/// (`syncai_robot_state`, charge.xml's `WaitForCharging`) need not know which robot it is.
pub fn create_battery_state(node: &Node) -> Result<Publisher<BatteryState>, RclrsError> {
    node.create_publisher("battery_state".keep_last(10))
}

/// One `BatteryState` from either robot's reading
pub fn battery_state_msg(battery: &Battery, stamp: TimeMsg) -> BatteryState {
    BatteryState {
        header: Header {
            stamp,
            ..Default::default()
        },
        voltage: battery.voltage,
        current: battery.current,
        // Both BMSs report 0-100; BatteryState.percentage is defined on 0-1
        percentage: battery.soc / 100.0,
        temperature: battery.temperature,
        // NaN is BatteryState's "unmeasured"
        charge: battery.charge.unwrap_or(f32::NAN),
        capacity: f32::NAN,
        design_capacity: battery.design_capacity.unwrap_or(f32::NAN),
        power_supply_status: match battery.charge_state {
            ChargeState::Charging => BatteryState::POWER_SUPPLY_STATUS_CHARGING,
            ChargeState::Discharging => BatteryState::POWER_SUPPLY_STATUS_DISCHARGING,
            ChargeState::Idle => BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING,
        },
        power_supply_health: BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN,
        power_supply_technology: BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN,
        present: true,
        cell_voltage: battery.cells.map(Vec::from).unwrap_or_default(),
        ..Default::default()
    }
}

/// A ROS stamp of `clock`'s now. Built by hand from `Time::nsec`: rclrs's own `to_ros_msg`
/// returns its ros-env 0.3 type, which is not this crate's 0.2 one.
pub fn stamp_now(clock: &Clock) -> TimeMsg {
    let nsec = clock.now().nsec;
    TimeMsg {
        sec: i32::try_from(nsec.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: nsec.rem_euclid(1_000_000_000) as u32,
    }
}
