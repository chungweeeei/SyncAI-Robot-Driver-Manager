# syncai_driver_manager

The boundary between ROS 2 and a robot's motion controller: one node, `driver_manager`, that turns
`cmd_vel` and a few services into the robot's UDP protocol and its telemetry into topics. Written
in Rust ([`rclrs`](https://github.com/ros2-rust/ros2_rust)). It drives three robots, picked by the
`robot_protocol` parameter: `g23` (this stack's quadruped; `g23_sim` when it runs SyncAI-Robot-Control), `m20` (DEEP Robotics Lynx M20) and
`lite3` (DEEP Robotics Lite3).

This repo is a single colcon package. SyncAI-Robot-Workspace imports it as
`src/syncai_driver_manager` (`dependencies.repos`, branch `dev`) and builds it with its own image;
`interface.repos` and `.devcontainer/` are only for developing this repo on its own.

> **Never test against a real robot's address.** `192.168.1.120` is the G23's controller (and the
> Lite3's), `10.21.31.103` the M20's: a command sent there moves the robot. Use loopback, as below.

## Running

```bash
ros2 launch syncai_driver_manager driver_manager.launch.py
```

`system_config:=` names the system INI (default `~/robot_ws/config/system.ini`): its
`[system] robot_id` is the namespace (`default_robot` when missing) and `robot_model` picks the
params file. On loopback, without a robot:

```bash
export ROS_DOMAIN_ID=77
ros2 run syncai_driver_manager driver_manager_node --ros-args -r __ns:=/default_robot \
    -p telemetry_recv_ip:=127.0.0.1 -p command_target_ip:=127.0.0.1     # G23
    # or: -p robot_protocol:=m20 -p motion_host_ip:=127.0.0.1           (UDP listener on 30000)
    # or: -p robot_protocol:=lite3 -p motion_host_ip:=127.0.0.1         (UDP listener on 43893)
```

A socket that cannot be opened ends the node at startup: a G23's `telemetry_recv_ip` must be an
address of this machine.

### Params files and robot models

The launch passes these in order, a later one winning key by key:

| File | Holds |
| --- | --- |
| `params/driver_manager_params.yaml` (`params_file:=`) | what every model shares: the sensor monitor's period and timeouts |
| `params/models/<robot_model>.yaml` | everything that is one robot's: protocol, addresses, velocity scaling, monitor topics |
| `params/models/<robot_model>/<source>.yaml` | a **lidar source** other than the model's own (`[sensor.lidar] source`; `mid360`, `mid360s` and `robosense` are the models' own and have no file). `m20/seyond.yaml` sets `monitor_imu_topic: iv_imu1`, the IMU Point-LIO then runs on in place of `/IMU` |

A missing `robot_model` is read as `g23` with a warning. **A model or a lidar source
with no file is refused**: on the code defaults (telemetry `0.0.0.0:50012`, every scale 1.0) the
node would bind, look healthy and never hear the controller. `ros2 run` applies only those defaults, unless given `--params-file`.

The YAML key is a bare `/**`: rclrs does not expand `/**/driver_manager`, which silently matches
nothing.

## ROS interface

All names are relative (under `/<robot_id>`), except the M20's vendor topics.

| Publishes | Type | QoS | Robots |
| --- | --- | --- | --- |
| `battery_state` | `sensor_msgs/BatteryState` | reliable, depth 10 | G23 (both protocols), M20 |
| `safety_locked` | `std_msgs/Bool` | latched | all |
| `imu` | `syncai_common/IMUState` (`timestamp` in **nanoseconds**) | sensor data | G23 (both protocols) |
| `motor_states` | `syncai_common/MotorStates`, at the telemetry rate (~200 Hz) | sensor data | G23 (both protocols) |
| `motor_states_low_rate` | the same thinned to 20 Hz, for `syncai_robot_state` and the backend | sensor data | G23 (both protocols) |
| `mode` | `std_msgs/Int32MultiArray`: `[policy state, motion state]` | reliable, depth 10 | G23 (both protocols) |
| `charge_status` | `std_msgs/UInt8` ("Driving a Lynx M20") | latched | M20 |
| `driver_status` | `syncai_common/DriverStatus` ("What the M20 says of its own health") | latched | M20 |

Latched is reliable + transient local, depth 1, published on change.

| Subscribes | Type | Use |
| --- | --- | --- |
| `cmd_vel` | `geometry_msgs/Twist` | sent to the robot; dropped while the safety lock is engaged, or when a value is NaN or infinite |
| `battery_topic` (`/BATTERY_DATA`) | `drdds/msg/BatteryData` | M20 only: source of `battery_state` |
| `monitor_lidar_topic`, `monitor_imu_topic`, `front/image_raw/compressed`, `rear/image_raw/compressed` | by robot | best effort, only counted ("Sensor status on stdout") |

| Service | Type | Effect |
| --- | --- | --- |
| `set_motion_key` | `syncai_common/SetMotionKey` | a stand, lie-down, ESTOP…; the keys are in each robot's section |
| `set_policy_mode` | `syncai_common/SetPolicyMode` | G23: RL policy index; M20: gait; Lite3: refused |
| `set_speed_scale` | `syncai_common/SetSpeedScale` | G23 only: the six `scale_*`, until a restart |
| `set_safety_lock` | `std_srvs/SetBool` | `true` engages the safety lock, `false` releases it |

What a robot has no meaning for answers `success: false` and sends nothing. `success: true` means
the datagram left, not that the robot acted: UDP has no acknowledgement and nothing is retried.

**The safety lock** is this node's own. While engaged, cmd_vel is dropped and every motion key but
`"4"` (ESTOP) answers `LOCKED`; so does `set_policy_mode` on an M20 or a Lite3, but not on a G23.
Engaging sends the robot nothing. Releasing, on a G23, **always** sends `RESET_SAFETY`, whether or
not this lock was engaged: the controller has a lock of its own (engaged by ESTOP, damping, a
lost-control judgement or a rejected StandUp) that forces damping, and over UDP nothing else
releases it. The controller then waits for a stand (key `"0"`). `safety_locked` shows this node's
lock only.

| Parameters | Robots |
| --- | --- |
| `robot_protocol`; `monitor_*` (periods and timeouts in seconds, lidar / IMU topics) | all |
| `telemetry_recv_ip/port`, `command_target_ip/port` | G23 (both protocols) |
| `scale_*` | G23 (`g23` only) |
| `motion_host_ip/port`, `max_vx` / `max_vy` / `max_wz`, `cmd_timeout`, `battery_topic` | M20 |
| `motion_host_ip/port`, `state_port`, `cmd_timeout` | Lite3 |

Only the running robot's parameters are declared. All are read-only but `scale_*` (>= 0), which
`ros2 param set` or `set_speed_scale` changes at runtime; neither writes the YAML back.

## Robots

### Driving a G23 (`robot_protocol: g23`)

ASCII over two UDP sockets. Commands go to `command_target_*`:

| ROS call | Sent |
| --- | --- |
| `cmd_vel` | `AXES <vx> <vy> <wz>`, each scaled by its direction's `scale_*`; once per message. **No watchdog here**: when cmd_vel stops, halting is up to the controller |
| `set_motion_key` | `"0"` stand `MODE Z`, `"1"` locomotion (RL) `MODE C`, `"2"` lie down `MODE X`, `"3"` damping `MODE R`, `"4"` `ESTOP`, `"5"` MPC `MODE M` |
| `set_policy_mode` | `MODE <number>`, any index (the same keyword; the controller tells them apart by the argument) |
| `set_safety_lock false` | `RESET_SAFETY` |

Telemetry arrives on `telemetry_recv_*`, one line per datagram, any subset of sections:

| Section | Published as |
| --- | --- |
| `IMU_RPY` / `ACC` / `OMEGA` (3 values each) | `imu`; the quaternion `[w, x, y, z]` is derived from RPY |
| `JOINT_POS` / `_VEL` / `_TAU` / `_TEMP` / `_ERR` (12 each: FL / FR / HL / HR × HipX / HipY / Knee) | `motor_states` |
| `MODE_STATE` (2) | `mode` |
| `BMS_V2` (alone in its datagram) | `battery_state` |

A short or unparsable section is skipped with a warning; a missing one leaves its fields zero.

**Unverified on the robot** (TODOs in the source): the sign of `angular.z`, whether `IMU_RPY` is in
radians, the joint order, and whether one datagram always carries all three IMU sections.

### The G23's velocity scales

The gait controller under-tracks cmd_vel, so each axis is multiplied by its direction's gain
(`scale_*`, `params/models/g23.yaml`) before the `AXES` datagram goes out. The forward and turn
gains were measured on robot01 against `/odom`: yaw from the lidar IMU's gyro (a direct
measurement), forward speed differentiated from the LIO pose (the softer number). Only
steady-state points count, since a bin taken while the command is still ramping measures the
ramp, not the gain. Two navigation runs, each holding one plateau long enough to matter:

| Run | Scale | Command | Measured | Ratio | n |
| --- | --- | --- | --- | --- | --- |
| A | 1.00 | 0.80 m/s | 0.624 | 0.78 | 153 |
| A | 1.00 | 1.30 rad/s | 0.695 | 0.53 | 125 |
| B | 1.15 | 0.60 m/s | 0.495 | 0.82 | 321 |
| B | 1.67 | 0.65 rad/s | 0.776 | 1.19 | 202 |

The shipped values fold run B's residual error back in: 1.15 / 0.82 and 1.67 / 1.19, both landing
on 1.40.

**Known weak.** This is one plateau per axis per run, and the two runs do not agree with each
other: run B reached 0.776 rad/s from an `AXES` value of 1.09, more output from less input than
run A's 0.695 at 1.30. So the response is not a fixed gain, and an earlier reading of it as "gain
plus a hard ceiling at 0.69" was wrong (that curve was built from ramp transients). Until someone
runs an open-loop sweep (hold each of vx 0.2-0.6 and wz 0.2-1.0 for 3-5 s and record the
plateaus), treat these as a working correction, not a calibration, and keep the nav-side commands
modest (`syncai_controller`'s `controller_server_params.yaml`). Lateral and reverse are 1.0,
unmeasured.

### Driving a G23 on SyncAI-Robot-Control (`robot_protocol: g23_sim`)

What drives the simulated robot (SyncAI-Robot-Simulation); a real G23 runs the text controller
above. It is the binary protocol v5 of `apps/controller/src/protocol.rs` in that repo, over the same
two sockets and endpoint parameters. Each side drops any other version, an ESTOP included: update the
two together.

| ROS call | Sent |
| --- | --- |
| `cmd_vel` | Velocity, in m/s and rad/s **as asked: no `scale_*`** (they correct the text gait). Once per message; the controller counts one older than 0.3 s as zero, so publish at 10 Hz or more. Used only in Ppo, HimLoco and the LMA |
| `set_motion_key` | `"0"` StandUp, then Ppo once it stands; `"1"` Ppo, `"2"` LieDown, `"3"` Damping, `"4"` EStop, `"5"` Lma |
| `set_safety_lock false` | ResetSafety. When it is not taken the call fails and this node's lock stays as it was |
| `set_policy_mode` | 0 Ppo, 1 HimLoco. The controller refuses to switch until 0.5 s after the last velocity that moved it, so it is asked again for up to 1 s; `success: true` means the policy is in charge |
| `set_speed_scale` | nothing; `success: false` |

**A motion key is answered**: `success: false` carries the controller's reason (its safety lock, a
joint out of range, the policy not configured), or `No answer from the controller` after 200 ms. A key
for the state it is already in succeeds. `success: true` means taken, not finished: watch `mode`.

Telemetry arrives on `telemetry_recv_*`, one message per datagram:

| Message | Published as |
| --- | --- |
| State (20 Hz) | `mode` |
| Imu (200 Hz) | `imu`; the quaternion is derived from RPY, as on the text protocol |
| Joints (200 Hz) | `motor_states`, and `motor_states_low_rate` |
| Battery (1 Hz) | `battery_state`; NaN for a cell the BMS has not reported |

The controller sends none of the last three while the device behind it is not reporting, so the
topic stops rather than repeating an old value. `mode` is `[policy, motion state]` in
`RobotLowLevelMode.msg`'s numbers: policy 0 PPO, 1 HIMLOCO, -1 neither; motion 0 standing (up), 1
walking on a policy, 2 lying (down), 3 damping, 4 damping after an ESTOP, 5 LMA. Its own safety lock and the fault behind it are only logged.

charge.xml cannot run: it enters the MPC, and the controller takes Lma only from Stand, which the
robot leaves for PPO by itself, so `"5"` is refused.

The hand-over to PPO follows only a stand-up asked for through this node, and does not wait for this
node's safety lock: one engaged while the robot is standing up still ends in PPO, at zero velocity.

Testing against a controller on this machine: `-p robot_protocol:=g23_sim
-p telemetry_recv_ip:=127.0.0.1 -p telemetry_recv_port:=50010 -p command_target_ip:=127.0.0.1`.

### Driving a Lynx M20 (`robot_protocol: m20`)

The ROS interface is the G23's; what is behind it is not:

| ROS call | Sent to the M20 (UDP `motion_host_ip:motion_host_port`, 16-byte header + JSON) |
| --- | --- |
| `set_motion_key "0"` (stand) | axis zero, usage mode Regular (`1101/5 Mode 0`), then motion state `2/22 MotionParam 1` |
| `set_motion_key "2"` (lie down) | axis zero, then `2/22 MotionParam 4` |
| `set_motion_key "4"` (ESTOP) | axis zero, then `2/22 MotionParam 2` (Soft Emergency Stop). As on the G23 the link stays up (a later cmd_vel is forwarded again), and the safety lock is neither engaged by it nor holds it back |
| `cmd_vel` | axis command `2/21`: X = `linear.x / max_vx`, Y = `linear.y / max_vy`, Yaw = `angular.z / max_wz`, each clamped to [-1, 1]; re-sent at 20 Hz while younger than `cmd_timeout`, then zero three times |
| `set_policy_mode 0` (flat) / `1` (stairs) | gait switch `2/23 GaitParam` 0x1001 (Basic) / 0x1003 (Stair), the standard gaits; sent once, the axis command untouched. Refused (`LOCKED`) while the safety lock is engaged |
| `set_safety_lock` | nothing sent, either way: the M20's protocol has no counterpart of `RESET_SAFETY`. A cmd_vel still being re-sent when the lock engages stops `cmd_timeout` later, by the link's own watchdog |
| every other motion key, every other `set_policy_mode` | nothing sent; `success: false` |
| `set_speed_scale` | nothing changed; `success: false` |

**The yaw dead band is not compensated here.** The M20's gait does not turn below about
0.5 rad/s (a yaw axis of 0.25 at `max_wz` 2.0) and jumps to 0.3-0.5 rad/s at 0.6 (robot01,
open-loop steps in the Basic gait). `syncai_controller`'s MPPI predicts with that measured
response (`FollowPath.yaw_response`), which needs `angular.z` sent as asked, so this node
forwards it unchanged. An inverse table here was tried and removed (5eecd61).

A heartbeat (`100/100`) goes out every 500 ms from start-up, followed once by Regular mode: the
robot reports its status only to an address that keeps sending heartbeats, and honours axis
commands only in Regular mode. The node logs each change of the reported `MotionState`, `Gait`
(how a `set_policy_mode` is checked: `[M20] Gait 4099 (stair)` is the 0x1003 it was sent) and
`Charge`.

`Charge` is also published, on each change, on the latched `charge_status` (`std_msgs/UInt8`,
manual 1.3.1.1): 0 idle, 1 entering the dock, 2 charging, 3 exiting the dock, 4 error, 5 on the
dock but not charging. It is how a docking is followed; starting one is the robot's own DDS service
`/CHARGE`, which the Workspace's `StartCharge` BT node calls. This node does not: robot01 never
answered the UDP `2/24` of an old manual's appendix.

`battery_state` has the same topic, type and QoS on the G23 and the M20, so `syncai_robot_state` and
charge.xml's `WaitForCharging` need not know which robot they read. On the M20 it comes from the
vendor's `/BATTERY_DATA` (`drdds/msg/BatteryData`, 1 Hz, `battery_topic`; absolute, the vendor's
stack has no namespace), one entry per pack. The M20 has two packs in parallel, combined into one
battery (`m20/battery.rs`):

| `BatteryState` | G23 (`BMS_V2` telemetry) | M20 (`/BATTERY_DATA`, both packs) |
| --- | --- | --- |
| `voltage` | the pack's | the mean of the packs' |
| `current` | the pack's | the sum (negative while discharging) |
| `percentage` | the BMS's soc / 100 | the packs' `battery_level`, weighted by nominal capacity, / 100 |
| `charge` / `design_capacity` | NaN | the sums of `remaining_capacity` / `nominal_capacity` [Ah] |
| `temperature` | mean of the thermistors that read | the same, over both packs |
| `power_supply_status` | from the current, 0.1 A deadband | the same, on the summed current |
| `cell_voltage` | the 8 cells when sent | empty (not reported) |
| `header.stamp` | our clock | our clock (the vendor's stamp is zero) |

A pack slot reading 0 V is left out; with no pack at all nothing is published (a warning every
10 s) rather than an empty battery.

`max_*` are unmeasured: the defaults (2.0 m/s, 1.0 m/s, 2.0 rad/s) are chosen so a command
maps to a smaller fraction of full speed than intended, never a larger one. The protocol source is
the "Lynx M20 Series Software Development Manual (Beta)" V0.0.9-0; the ASDU's `Time` is sent in
UTC, not local time, for want of a time zone database in std.

Testing without the robot: `-p robot_protocol:=m20 -p motion_host_ip:=127.0.0.1` and a UDP listener
on 30000; **never point it at `10.21.31.103` with the robot in reach of people**.

### What the M20 says of its own health

The receive thread gathers three things out of the robot's reports and publishes them, on each
change, on the latched `driver_status` (`syncai_common/DriverStatus`):

| Field | From |
| --- | --- |
| `motion_state` / `motion_state_name`, `soft_estop` | `BasicStatus.MotionState` (1002/6); `soft_estop` is state 2 |
| `hard_estop` | `BasicStatus.HES` (1002/6) |
| `faults` | the abnormal status report (1002/3), which the robot sends at 2 Hz: each `errorCode` / `component` with the manual's name (1.3.2) and a severity |
| `link_alive` | false once no report has arrived for 3 s; the other fields then keep the last word heard |

A code the manual names a "Warning" is `WARNING`; every other one, a code the manual does not
list included, is `PROTECTION` — but the autonomous charging errors, `0x85xx` (the Autonomous
Charging Manual V1.0.1-0's table: `0x8503` No Location Information, `0x8506` No Current, …),
which are `WARNING`: the robot ends the charge and stands, so a failed docking does not latch `ERROR`.
The robot says "no fault" as one entry with `errorCode` 0, read as an empty list.

This node judges nothing and stops nothing on any of it: `syncai_robot_state` latches `ERROR` on
an emergency stop or a `PROTECTION` fault and shows the code. A soft emergency stop lasts 3 s
before the robot goes idle by itself (manual 1.2.3), so it is one or two samples here. Each
fault is also logged when it appears and when it clears (`[M20] fault 0x8211 (CPU Usage Overload
Protection), component 0x0`).

### Driving a Lite3 (`robot_protocol: lite3`)

The protocol is DEEP Robotics' high-level UDP commands: 12-byte `SimpleCMD`
(`code, value, type 0`) and 20-byte `ComplexCMD` (`code, 8, type 1, double`), little-endian, to
`motion_host_ip:motion_host_port` (`192.168.1.120:43893`).

| ROS call | Sent to the Lite3 |
|---|---|
| (always) | heartbeat `0x21040001` every 200 ms; navigation mode `0x21010C03` once after the first one |
| `cmd_vel` | velocity commands `0x0140` / `0x0145` / `0x0141` (m/s, m/s, rad/s; clamped to ±1.0 / ±0.5 / ±1.5), re-sent at 20 Hz while younger than `cmd_timeout`, then zero three times |
| `set_motion_key` "0" / "2" | one zero velocity, the stand-sit **toggle** `0x21010202`, navigation mode again. Both keys send the same toggle: the robot's state is not read, so "0" on a standing robot sits it down |
| `set_motion_key` "4" | one zero velocity, the soft emergency stop `0x21020C0E` |
| any other key, `set_policy_mode`, `set_speed_scale` | nothing; `success: false` |
| `set_safety_lock` | nothing sent; the lock is this node's, as on the M20 |

Navigation mode is what makes the robot take velocity commands from this computer; while in it the
remote's sticks do not move the robot (`0x21010C02` is manual mode, not sent here). **Unmeasured:**
`angular.z` is negated as the vendor's `Lite3_ROS` does; check the sign on the robot.

The robot reports its state at 50 Hz to the address in its `~/jy_exe/conf/network.toml`
(`target_port` = `state_port`, 43897); the datagrams are counted on the monitor's telemetry row and
not parsed yet, so a Lite3 publishes no `battery_state`.

Testing without the robot: `-p robot_protocol:=lite3 -p motion_host_ip:=127.0.0.1` and a UDP
listener on 43893 (`struct.unpack('<3i' / '<3id')`). `192.168.1.120` is also the G23 controller's
address.

## Sensor status on stdout

The node watches six things and prints them as one table every `monitor_report_period` seconds
(5 s by default), so attaching to the `driver_manager` pane answers "is everything alive?" at a
glance:

```
[Monitor] Sensor status (uptime 00:12:34)
  SENSOR     STATUS        RATE       AGE  DETAIL
  telemetry  OK         19.5 Hz    0.02 s  from 192.168.1.120:50051, parse warnings 0 (total 0)
  command    IDLE        0.0 Hz   12.30 s  sent 1234, failed 0, safety_lock off
  lidar      OK         10.0 Hz    0.05 s  points 19968
  imu        OK        200.0 Hz    0.00 s  received 145210
  cam_front  OK         10.0 Hz    0.04 s  last frame 98 KB
  cam_rear   STALE       0.0 Hz    3.21 s  last frame 91 KB
```

| Row | Source | Statuses |
| --- | --- | --- |
| `telemetry` | datagrams on the telemetry socket | `NO DATA` (never), `OK`, `STALE` (none for `monitor_telemetry_timeout`) |
| `command` | sends on the command socket | `IDLE` (nothing sent for `monitor_command_idle`: normal while nobody drives), `OK`, `ERROR` (a send failed within the last 2 s, e.g. ICMP port unreachable). UDP has no ack, so the controller can never be shown as down from this side |
| `lidar` | `monitor_lidar_topic` (G23: `livox/lidar` CustomMsg; M20: `pointlio/body_cloud` PointCloud2, see below; `monitor_lidar_type` `livox` / `pointcloud2` picks the message type) | `NO DATA`, `OK`, `STALE` (`monitor_lidar_timeout`) |
| `imu` | `monitor_imu_topic` (`sensor_msgs/Imu`; G23: `livox/imu`, the MID360's; M20: the vendor's `/IMU`, or `iv_imu1` with the `seyond` source) | `NO DATA`, `OK`, `STALE` (`monitor_imu_timeout`). Its own row, not part of `lidar`, because the two stop independently (separate UDP ports on the MID360, separate sources on the M20) |
| `cam_front` / `cam_rear` | `front/image_raw/compressed` / `rear/image_raw/compressed` from `syncai_camera_feeder` | `NO DATA`, `OK`, `STALE` (`monitor_camera_timeout`) |

Rates are counts over the last 2 s. A change of status is logged the moment it happens (checked
every 0.5 s): `WARN` into `STALE` / `NO DATA` / `ERROR`, `INFO` on recovery; `OK` <-> `IDLE` on the
command row is not logged.

**Why the M20's lidar row is not the lidar's own topic.** The vendor's `/LIDAR/POINTS_UDP` is ~2.8 MB at
10 Hz and Fast DDS sends one unicast copy per subscribing process, so counting it here doubled what
the vendor's relay sends and showed up as latency in Point-LIO's pose (robot01, 2026-11-27).
`pointlio/body_cloud` is the same scans after Point-LIO, so the row also goes `STALE` when
Point-LIO stops. A lidar that stops alone is warned about by Point-LIO itself
(`lidar_source_timeout`).

Watching the lidar and the cameras costs a deserialised copy of every message in this process (a ~20k
point CustomMsg and two JPEGs, all at 10 Hz): rclrs has no serialized subscription to avoid it.

## Architecture

`src/driver_manager_node/`: everything above `RobotDriver` is the same for every robot, everything
behind it is in that robot's directory.

```
mod.rs            wiring: robot_protocol → that robot's open() → workers, services, monitor
driver.rs         trait RobotDriver: what cmd_vel and the services ask of a robot
service.rs / subscriber.rs   the services / cmd_vel, and the safety lock's gating
safety.rs         SafetyLock and safety_locked
battery.rs        one Battery → battery_state, whichever robot it came from
velocity_hold.rs  the cmd_vel watchdog of the robots that need one (M20, Lite3)
udp.rs            CommandSocket (every send counted and logged), the receive helper
health.rs / monitor.rs       sensor bookkeeping (pure) / subscriptions and the status table
parameters.rs / concurrency.rs   shared declare helpers / BackgroundThread, lock
g23/              protocol, command (CommandLink), telemetry (receive thread), parameters
m20/              protocol, link (M20Link), status (driver_status), battery, battery_forwarder, parameters
lite3/            protocol, link (Lite3Link), parameters
g23_sim/          protocol, command (G23SimDriver), telemetry; parameters are g23's
```

| Work | Runs on |
| --- | --- |
| `cmd_vel` | its own rclrs Worker |
| `set_policy_mode` | its own Worker: a G23 may take 1 s to switch, and an ESTOP must not wait |
| The other three services | one shared Worker: one at a time, concurrent with cmd_vel |
| G23 telemetry | a `std::thread` |
| M20 / Lite3 send and receive | two `std::thread`s in the link |
| M20 battery | its own Worker |
| Lidar / IMU / camera counting | one Worker |
| Status table | a `std::thread` |

The node began as a port of a C++ (rclcpp) one, last in SyncAI-Robot-Workspace at `95b67f1^`, and
keeps its names, types and QoS. The deliberate differences: `set_safety_lock` replaces
`reset_safety`, the lock gates cmd_vel too, negative `scale_*` and a
non-finite cmd_vel are refused, failed sends are logged,
and the topics, parameters and robots the C++ node never had.

## Developing on its own

ROS 2 and `rclrs` do not build natively on macOS, so everything runs in the Dev Container
`syncai-ros2-rust`: VS Code's **Dev Containers: Reopen in Container**, or
`devcontainer up --workspace-folder .` and `docker exec -it syncai-ros2-rust bash -l`. The first run
compiles the ros2_rust underlay (slow), imports the message packages and builds.

```bash
cd /workspace && colcon build --symlink-install    # first: cargo needs what it generates
cd /workspace/src/syncai_driver_manager
cargo fmt --check
cargo clippy --target-dir /workspace/build/.clippy --all-targets
cargo test --target-dir /workspace/build/.clippy
```

CI (`.github/workflows/ci.yml`) runs the same in the same image. The unit tests need no ROS graph
and no robot: they use loopback sockets at most.

- `/workspace` is the named volume `syncai-ros2-rust_workspace` (build output and the imported
  packages); this repo is mounted at `src/syncai_driver_manager` in it. To start over,
  `docker volume rm syncai-ros2-rust_workspace`.
- The container uses the host network, `ROS_DOMAIN_ID` 2 and CycloneDDS (`devcontainer.json`), and
  the user `ros` (uid 1000; on a Linux host with another uid, change `USER_UID` / `USER_GID` there).
- `syncai_common` is SyncAI-Robot-Interface on `dev`, imported by `interface.repos`; change messages
  there. After a change:
  `cd /workspace && vcs import --force < src/syncai_driver_manager/interface.repos` (overwrites
  uncommitted edits in that checkout).
- `livox_ros_driver2` and `drdds` are messages-only stand-ins made by `.devcontainer/livox_msgs/`
  and `.devcontainer/drdds_msgs/`; the Workspace builds the real packages.
- A message package goes in `package.xml` as a `<depend>`, never in `Cargo.toml`; its types are then
  at `ros_env::<package>`.

## Known limitations

* **Nothing engages the safety lock automatically**, and no condition lies the robot down. Two
  triggers are still to be designed; one written now should go through `set_motion_key`'s path, so
  that it works on every robot:
  * Joint overheat. The reference implementation's `JOINT_TEMP` thresholds: >= 75 °C warn,
    >= 95 °C lie down, >= 115 °C ESTOP. This node publishes the temperatures and acts on none.
  * Low battery. `syncai_robot_state` judges it (`WARNING` below 20 %, cleared above 25 %) but only
    reports.
* **No SIGINT handler** in rclrs: Ctrl-C ends the process at once and `Drop` does not run. A process
  backgrounded with `&` from a script ignores SIGINT; stop it with SIGTERM.
