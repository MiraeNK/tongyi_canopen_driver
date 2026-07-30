# tongyi_canopen_driver

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue)](https://docs.ros.org/en/jazzy/)
[![CI](https://github.com/MiraeNK/tongyi_canopen_driver/actions/workflows/ci.yml/badge.svg)](https://github.com/MiraeNK/tongyi_canopen_driver/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

ROS 2 **Jazzy** SocketCAN driver for **TongYi Automation (同毅自动化) IxLII** CANopen servo drives in **CiA-402 Profile Velocity** mode.

The node:
- Subscribes to **`/cmd_vel`** (`geometry_msgs/Twist`) and applies differential-drive inverse kinematics.
- Publishes **`/odom`** (`nav_msgs/Odometry`) and the **`odom → base_link`** TF transform.
- Exposes services to **enable / disable / zero / reset_fault** the drives.
- Communicates over **Linux SocketCAN** (`can0` by default, 500 kbit/s).

> **⚠️ Safety notice — read before powering on.**  
> This is a low-level bring-up tester, **not** a production safety system.  
> Always start with wheels **off the ground**. Start at **10–20 RPM** max.  
> Keep a physical power cutoff within reach at all times.

> **📢 Community disclaimer**  
> This is an **unofficial, community-contributed** ROS 2 driver based on field testing and measurement.  
> It is **not affiliated with, endorsed by, or officially supported by TongYi Automation (同毅自动化)**.  
> TongYi is a trademark of TongYi Automation. This package implements the open **CANopen / CiA-402** standard.  
> Calibration values (gear ratio, wheel base, sign conventions) were measured on a specific robot and  
> **must be re-calibrated** for your own hardware. Use at your own risk.  
> Contributions and corrections from other TongYi users are very welcome!

---

## Table of Contents

1. [Hardware Requirements](#hardware-requirements)
2. [Quick Install](#quick-install)
3. [CAN Interface Setup](#can-interface-setup)
4. [Launch](#launch)
5. [First Safe Test Sequence](#first-safe-test-sequence)
6. [Configuration](#configuration)
7. [Topics](#topics)
8. [Services](#services)
9. [Odometry Calibration](#odometry-calibration)
10. [Troubleshooting](#troubleshooting)
11. [Production Integration Note](#production-integration-note)
12. [CANopen PDO Reference](#canopen-pdo-reference)

---

## Hardware Requirements

| Item | Specification |
|---|---|
| ROS 2 distribution | **Jazzy** (Ubuntu 24.04) |
| OS | Linux with SocketCAN (`CONFIG_CAN_RAW=y`) |
| CAN adapter | USB-CAN, PCIe-CAN, or SBC built-in (e.g. Waveshare, PEAK, IXXAT) |
| Motor driver | **TongYi IxLII** series CANopen servo driver |
| CAN bitrate | **500 000 bps** |
| Motor topology | Differential drive — one drive per wheel |

---

## Quick Install

```bash
# 1. Clone into your ROS 2 workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/MiraeNK/tongyi_canopen_driver.git

# 2. Install ROS dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y

# 3. Build
colcon build --packages-select tongyi_canopen_driver
source install/setup.bash
```

> **Note:** The package uses Linux kernel headers for SocketCAN (`<linux/can.h>`).  
> These are included with standard Linux kernel development packages.  
> On Ubuntu 24.04: `sudo apt install linux-headers-$(uname -r)`

---

## CAN Interface Setup

Bring up the CAN interface **before** launching the driver node.

**Using the helper script** (recommended):
```bash
ros2 run tongyi_canopen_driver setup_can0_500k.sh
# Custom interface or bitrate:
ros2 run tongyi_canopen_driver setup_can0_500k.sh can1 500000
```

**Manual:**
```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ip -details link show can0
```

**Monitor the CAN bus** (useful for debugging):
```bash
sudo apt install can-utils
candump can0
```

---

## Launch

### Standard bringup (driver only)
```bash
ros2 launch tongyi_canopen_driver tongyi_bringup.launch.py
```

### Bringup with keyboard teleop
```bash
ros2 launch tongyi_canopen_driver tongyi_bringup.launch.py teleop:=true
# Requires: sudo apt install ros-jazzy-teleop-twist-keyboard xterm
```

### With a custom config file
```bash
ros2 launch tongyi_canopen_driver tongyi_bringup.launch.py \
  config_file:=/path/to/your_robot.yaml
```

---

## First Safe Test Sequence

> **Keep wheels off the ground for all of the following steps.**

### 1. Start the driver
```bash
ros2 launch tongyi_canopen_driver tongyi_bringup.launch.py
```

### 2. Monitor status
```bash
ros2 topic echo /tongyi_canopen_node/status
```
Expected output (before enable): `status=0x0000 [none]`

### 3. Enable drives
```bash
ros2 service call /tongyi_canopen_node/enable std_srvs/srv/Trigger {}
```
Shafts should **lock** (hold position). If they stay free, check power, enable wiring, and statusword for faults.

### 4. Send a small velocity
```bash
# [left_rpm, right_rpm], positive = robot forward
ros2 topic pub --once /tongyi_canopen_node/target_rpm \
  std_msgs/msg/Float64MultiArray "{data: [20.0, 20.0]}"
```

### 5. Stop
```bash
ros2 service call /tongyi_canopen_node/zero std_srvs/srv/Trigger {}
```

### 6. Disable
```bash
ros2 service call /tongyi_canopen_node/disable std_srvs/srv/Trigger {}
```
Shafts should **release** and be manually rotatable.

---

## Configuration

Copy `config/tongyi_direct_test.yaml` and adapt it to your robot.  
All parameters are documented in the file with inline comments.

### ✅ New User Setup Checklist

Follow this order for the first time on a new robot:

**Step 1 — Find your CANopen node IDs**
```bash
# Power on the drives, then:
candump can0
# Look for heartbeat frames: 0x70A = node 10, 0x70B = node 11, etc.
```
```yaml
left:
  node_id: 11   # ← change to match your left drive
right:
  node_id: 10   # ← change to match your right drive
```

**Step 2 — Measure wheel radius**
```yaml
wheel_radius: 0.079   # ← measure tyre outer diameter / 2 in metres
```

**Step 3 — Set a safe motor RPM limit first**
```yaml
max_motor_rpm: 200.0   # ← start low; raise after verifying behaviour
```

**Step 4 — Verify command direction (command_sign)**  
With wheels off the ground, send a small positive RPM:
```bash
# After enabling drives:
ros2 topic pub --once /tongyi_canopen_node/target_rpm \
  std_msgs/msg/Float64MultiArray "{data: [20.0, 20.0]}"
```
- Left wheel spins **backward** → set `left.command_sign: -1`  
- Right wheel spins **backward** → set `right.command_sign: 1`

**Step 5 — Verify odometry direction (feedback_sign)**  
Drive the robot forward on the ground, watch `odom_echo`:
```bash
ros2 run tongyi_canopen_driver odom_echo
```
- `x` value **decreasing** while moving forward → flip **both** `feedback_sign` values

**Step 6 — Calibrate gear ratio (straight line)**
```
1. Drive 3 m straight
2. Read odom distance from odom_echo
3. gear_ratio_new = gear_ratio_old × odom_distance / actual_distance
```
```yaml
gear_ratio: 31.77   # ← replace with your measured value
```

**Step 7 — Calibrate wheel base (rotation)**
```
1. Command 5 full CCW turns via teleop
2. Read cum_yaw from odom_echo (expected: +1800 deg)
3. wheel_base_new = wheel_base_old × 1800 / cum_yaw_measured
```
```yaml
wheel_base: 0.5473   # ← replace with your calibrated value
```

---
### Most important parameters

| Parameter | Default | Description |
|---|---|---|
| `can_interface` | `can0` | SocketCAN interface name |
| `gear_ratio` | `1.0` | Motor : wheel revolution ratio. **Must be calibrated.** |
| `max_motor_rpm` | `200.0` | Motor-side speed limit. Increase carefully. |
| `wheel_radius` | `0.079` | Tyre rolling radius (m) |
| `wheel_base` | `0.600` | Distance between wheel contact patches (m). **Calibrate.** |
| `left.node_id` | `11` | CANopen node ID of the left drive |
| `right.node_id` | `10` | CANopen node ID of the right drive |
| `left.command_sign` | `+1` | Flip if left wheel spins backward when commanded forward |
| `left.feedback_sign` | `+1` | Flip if odometry integrates backward when driving forward |
| `max_wheel_accel_rpm_per_s` | `0.0` | Software slew limiter (0 = disabled). Reduces startup veer. |
| `profile_acceleration_rpm_per_s` | `0.0` | Writes to drive registers 0x6083/0x6084 at enable. 0 = skip. |
| `auto_enable` | `false` | Enable drives on node startup. Keep false for first test. |
| `command_timeout_s` | `0.5` | Zero motors if no command received within this window. |
| `feedback_event_timer_ms` | `20` | TPDO3 periodic interval (ms). Keeps odom smooth. |

### Adapting to a different robot

1. **Find node IDs:**  
   Run `candump can0` while drives are powered. Heartbeat frames (`0x700 + node_id`) identify your nodes.

2. **Set gear ratio:**  
   Command a known distance, measure odometry error:  
   `gear_ratio_new = gear_ratio_old × odom_distance / actual_distance`

3. **Set wheel base:**  
   Spin N full turns, measure `cum_yaw` via `odom_echo`, then:  
   `wheel_base_new = wheel_base_old × (N × 360) / measured_deg`

4. **Adjust command_sign / feedback_sign:**  
   - If the robot moves backward when commanded forward → flip `command_sign`.  
   - If `/odom` integrates backward when driving forward → flip `feedback_sign`.

---

## Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Subscribe | Velocity command. `linear.x` (m/s), `angular.z` (rad/s). |
| `~/target_rpm` | `std_msgs/Float64MultiArray` | Subscribe | `[left_rpm, right_rpm]`. Positive = robot forward. |
| `~/left/target_rpm` | `std_msgs/Float64` | Subscribe | Left wheel setpoint (RPM). |
| `~/right/target_rpm` | `std_msgs/Float64` | Subscribe | Right wheel setpoint (RPM). |
| `~/left/actual_rpm` | `std_msgs/Float64` | Publish | Left encoder feedback (sign-corrected, RPM). |
| `~/right/actual_rpm` | `std_msgs/Float64` | Publish | Right encoder feedback (sign-corrected, RPM). |
| `~/status` | `std_msgs/String` | Publish | Human-readable statusword + error + RPM for both drives. |
| `/odom` | `nav_msgs/Odometry` | Publish | Integrated odometry from encoder feedback. |

> **Note:** `~/` expands to `/tongyi_canopen_node/` when using the default node name.

---

## Services

| Service | Type | Description |
|---|---|---|
| `~/enable` | `std_srvs/Trigger` | NMT start → PV mode → `0x0006` → `0x0007` → `0x000F`. Locks shafts. |
| `~/zero` | `std_srvs/Trigger` | Send target velocity = 0 to both drives immediately. |
| `~/disable` | `std_srvs/Trigger` | Zero → full disable sequence. Releases shafts. |
| `~/reset_fault` | `std_srvs/Trigger` | Zero → fault reset pulse `0x0080`. Fix root cause before re-enabling. |

---

## Odometry Calibration

Use the included `odom_echo` tool:

```bash
ros2 run tongyi_canopen_driver odom_echo
```

Prints live: `x`, `y`, `yaw`, `cum_yaw` (accumulated across full turns), and `dist_from_origin`.

**Gear ratio calibration (straight-line):**
1. Mark start and end of a 3 m straight run.
2. Drive the robot, measure actual distance.
3. `gear_ratio_new = gear_ratio_old × odom_dist / actual_dist`

**Wheel base calibration (rotation):**
1. Command 5 full counter-clockwise turns via teleop.
2. Read `cum_yaw` (expected: +1800 deg).
3. `wheel_base_new = wheel_base_old × 1800 / measured_deg`
4. Repeat clockwise, average results.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `Failed to open SocketCAN interface can0` | CAN interface not up | Run `setup_can0_500k.sh` first |
| Statusword = `0x0000` after enable | Drive not responding | Check CAN wiring, node IDs, power supply |
| Statusword bit 3 set (`fault`) | Drive fault | Read error code, fix cause, then `reset_fault` |
| Shafts do not lock after `~/enable` | Wrong node IDs | Verify with `candump can0` |
| Robot moves backward instead of forward | Wrong `command_sign` | Flip `command_sign` for the affected motor |
| Odometry integrates backward | Wrong `feedback_sign` | Flip `feedback_sign` for both motors |
| Robot veers to one side at start | Drives have different stored ramps | Set `profile_acceleration_rpm_per_s > 0` |
| Odom jumps during slow motion | TPDO3 event-driven (default) | Decrease `feedback_event_timer_ms` |
| `CAN write failed` errors | Bus overloaded or hardware issue | Reduce `control_hz`, check termination resistors |

---

## Production Integration Note

This package is a **bench/bring-up tester**. For a production autonomous mobile robot, replace it with a `ros2_control` **`SystemInterface`** inside your hardware package:

```
Navigation Stack → /cmd_vel
  → diff_drive_controller (ros2_control)
  → YourHardwareInterface (SystemInterface)
  → tongyi_canopen_driver (low-level CAN)
```

This provides proper lifecycle management, hardware abstraction, and integration with the `ros2_control` controller manager.

---

## CANopen PDO Reference

Default TongYi IxLII PDO mapping (Profile Velocity mode):

| Function | COB-ID formula | Node 10 | Node 11 | Payload |
|---|---|---|---|---|
| NMT start | `0x000` | `01 0A` | `01 0B` | — |
| RPDO1 controlword | `0x200 + node` | `0x20A` | `0x20B` | uint16 LE |
| RPDO2 mode | `0x300 + node` | `0x30A` | `0x30B` | int8: `3 = PV` |
| RPDO3 target velocity | `0x400 + node` | `0x40A` | `0x40B` | int32 LE, 0.1 rpm |
| TPDO1 statusword | `0x180 + node` | `0x18A` | `0x18B` | uint16 LE |
| TPDO2 error code | `0x280 + node` | `0x28A` | `0x28B` | uint16 LE |
| TPDO3 actual velocity | `0x380 + node` | `0x38A` | `0x38B` | int32 LE, 0.1 rpm |

**CiA-402 Controlword sequence (enable):**

| Step | Value | State transition |
|---|---|---|
| 1 | `0x0006` | → Ready to switch on (Shutdown) |
| 2 | `0x0007` | → Switched on |
| 3 | `0x000F` | → Operation enabled |

**Disable:** `0x0007` → `0x0006` → `0x0000`  
**Fault reset:** `0x0080` pulse, then repeat enable sequence.

---

## Hardware Documentation

This package targets the **TongYi Automation IxLII Series** low-voltage CANopen servo driver.

> **Note:** The official manuals are proprietary documents owned by TongYi Automation.  
> They are linked here for reference — please download them directly from the official website.

| Document | Link |
|---|---|
| **IxLII Servo Driver Handbook** (main manual, includes CANopen object dictionary) | [Download → en.tyzdh.com.cn/Manual.html](http://en.tyzdh.com.cn/Manual.html) |
| **IxLII Selection Guide** (model codes, electrical specs, ordering info) | [Download → en.tyzdh.com.cn/SelectionGuide.html](http://en.tyzdh.com.cn/SelectionGuide.html) |
| **CANopen EDS file** (standard device description file) | [Download → en.tyzdh.com.cn/Software.html](http://en.tyzdh.com.cn/Software.html) |
| **TongYi official website** | [en.tyzdh.com.cn](http://en.tyzdh.com.cn) |

**TongYi Automation contact:**
- 📧 sales@tyzdh.com.cn  
- 📞 +86-021-55897706

---

## License

[MIT](LICENSE) © 2026 Setiawan
