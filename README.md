# Zeus — Bipedal Robot ROS 2 Workspace

Zeus is a 10-DOF bipedal robot controlled from a Jetson Orin Nano running ROS 2 Jazzy.
This workspace contains every package needed to go from raw sensor hardware to
a full state estimate that a walking controller can consume.
(just for testing)

---

## What the Robot Has

| Hardware | Details |
|----------|---------|
| **Compute** | NVIDIA Jetson Orin Nano (8 GB), Ubuntu 20.04 + JetPack 5.x |
| **Actuators** | 10 × ODrive S1 brushless motor drivers, 5 per CAN bus |
| **CAN adapters** | 2 × MKS CANable USB-to-CAN Pro (candlelight / gs_usb firmware) — one per USB port |
| **After-spring encoders** | 4 × AS5048A 13-bit magnetic encoders, SPI1 daisy-chain on `/dev/spidev0.0` (SEA joints only) |
| **IMU** | Adafruit BNO085, SHTP protocol over hardware UART `/dev/ttyTHS0` at 3 Mbaud |
| **Contact switches** | 4 × mechanical switches wired to Jetson Orin Nano 40-pin GPIO header |
| **CAN buses** | 2 × SocketCAN (`can_odrive` / `can1`), CAN-FD at 1 Mbps nominal / 5 Mbps data rate |

> **Real-time scheduling:** The controller manager runs a FIFO-50 RT thread at 1 kHz.
> Jetson Orin Nano ships with a PREEMPT-capable kernel in JetPack 5.x — no extra kernel needed.
> If you see persistent overruns, check `sudo cyclictest -l 1000000 -m -n -p 99` latency.

### CAN Bus Note — USB CANable Pro (gs_usb firmware)

The MKS CANable USB-to-CAN Pro adapters use the `gs_usb` kernel module (candlelight/geschwister-schneider firmware). They appear as native SocketCAN interfaces (`can0`, `can1`) and support full CAN-FD TX and RX at 5 Mbps — no SPI interrupt storms, no workarounds needed.

- **Jetson → ODrive (`Set_Input_Pos`):** CAN-FD frame with `CANFD_BRS` flag at 5 Mbps data rate
- **ODrive → Jetson (encoder, torque):** CAN-FD frames at 5 Mbps data rate
- Both buses run at: `bitrate 1000000 dbitrate 5000000 fd on` (1 Mbps arbitration, 5 Mbps data)

> The `gs_usb` module is included in the Jetson kernel. Plug in the CANable, run `lsusb` and
> confirm the device shows up, then `ip link` should list `can0` and `can1`.

### Leg and Joint Mapping

```
Joint index │ Actuator          │ CAN bus    │ ODrive node ID │ Type │ Encoder
────────────┼───────────────────┼────────────┼────────────────┼──────┼──────────────────────
  joint_0   │ left_hip_pitch    │ can_odrive │  1             │ SEA  │ AS5048A #0 (SPI3)
  joint_1   │ left_hip_roll     │ can_odrive │  2             │ QDD  │ ODrive only
  joint_2   │ left_knee_pitch   │ can_odrive │  3             │ SEA  │ AS5048A #1 (SPI3)
  joint_3   │ left_ankle_pitch  │ can_odrive │  4             │ QDD  │ ODrive only
  joint_4   │ waist_pitch       │ can_odrive │  5             │ QDD  │ ODrive only
  joint_5   │ right_hip_pitch   │ can1       │  1             │ SEA  │ AS5048A #2 (SPI3)
  joint_6   │ right_hip_roll    │ can1       │  2             │ QDD  │ ODrive only
  joint_7   │ right_knee_pitch  │ can1       │  3             │ SEA  │ AS5048A #3 (SPI3)
  joint_8   │ right_ankle_pitch │ can1       │  4             │ QDD  │ ODrive only
  joint_9   │ waist_roll        │ can1       │  5             │ QDD  │ ODrive only
```

SEA = Series Elastic Actuator — spring deflection measured by AS5048A gives `after_spring_angle`.
QDD = Quasi Direct Drive — no spring; output angle equals gearbox output reported by ODrive (`load_encoder_position × 2π rad`).

### CAN Interface Naming — USB CANable udev Rules

Two USB CANable adapters can enumerate as `can0`/`can1` in any order across reboots. Pin them to stable names using udev, matching by USB port path (adjust `1-X.Y` to whatever `udevadm info` shows for each dongle):

```
# /etc/udev/rules.d/99-can.rules
SUBSYSTEM=="net", SUBSYSTEMS=="usb", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", \
  KERNELS=="*-1.1:*", NAME="can_odrive"
SUBSYSTEM=="net", SUBSYSTEMS=="usb", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", \
  KERNELS=="*-1.2:*", NAME="can1"
```

Find the correct KERNELS path for each dongle:
```bash
udevadm info /sys/class/net/can0 | grep KERNELS
```

Reload and test: `sudo udevadm control --reload && sudo udevadm trigger`

All launch files and scripts use `can_odrive` (joints 0-4) and `can1` (joints 5-9).

### Contact Switch GPIO Pins (Jetson Orin Nano 40-pin header)

```
Switch            │ Header pin │ sysfs GPIO (JetPack 5.x) │ Notes
──────────────────┼────────────┼──────────────────────────┼────────────────────────
left_toe_switch   │  Pin 11    │  493                      │ GPIO01 — verify below
left_heel_switch  │  Pin 13    │  492                      │ GPIO11 — verify below
right_toe_switch  │  Pin 15    │  490                      │ GPIO12 — verify below
right_heel_switch │  Pin 16    │  489                      │ GPIO50 — verify below
```

> **Verify GPIO numbers on your board before first boot.** Sysfs GPIO numbers can shift between
> JetPack versions because the tegra234-gpio chip base address is not fixed:
> ```bash
> # Find the base offset of the main GPIO chip
> grep -r . /sys/class/gpio/gpiochip*/label 2>/dev/null
> cat /sys/kernel/debug/gpio 2>/dev/null | grep -E "gpio-[0-9]+ .*(PP|PQ|PH|PN)\."
> # Or install Jetson.GPIO and check the pin map:
> python3 -c "import Jetson.GPIO as GPIO; GPIO.setmode(GPIO.BOARD); \
>   [print(f'Pin {p}:', GPIO.gpio_function(p)) for p in [11,13,15,16]]"
> ```
> Update `gpio_pin` params in `zeus_ros2_control.xacro` if numbers differ.

---

## How Data Flows

```
Physical hardware
  ├── ODrive S1 (CAN) ──────────────────┐
  ├── AS5048A encoders (SPI) ────────────┤
  ├── BNO085 IMU (UART) ────────────────┤──► zeus_hardware_interface
  └── Mechanical switches (GPIO sysfs) ──┘           │
                                                      │ ROS 2 state interfaces
                                                      ▼
                                           ros2_control controller_manager
                                                      │
                          ┌───────────────────────────┼──────────────────┐
                          ▼                           ▼                  ▼
               joint_state_broadcaster   imu_sensor_broadcaster   contact_state_broadcaster
                          │                           │                  │
                          └───────────────┬───────────┘                  │
                                          ▼                              │
                                zeus_sensor_fusion ◄─────────────────────┘
                                          │
                              /zeus/estimated_height
                              /zeus/estimated_velocity
                              /zeus/estimated_pose
```

ROS 2 control vocabulary:
- **command interface** — a value ROS writes to hardware (target joint angle).
- **state interface** — a value hardware reports back to ROS (sensor reading).

---

## Interface Count: 48 state + 10 command

### Command Interfaces (10)

```
joint_0/target_actuator_angle
joint_1/target_actuator_angle
...
joint_9/target_actuator_angle
```

### State Interfaces (48)

```
SEA joints — after_spring_angle + load_encoder_position + torque_estimate + actuator_fault
(4 joints × 4 = 16):
  joint_0/after_spring_angle   joint_0/load_encoder_position   joint_0/torque_estimate   joint_0/actuator_fault
  joint_2/after_spring_angle   joint_2/load_encoder_position   joint_2/torque_estimate   joint_2/actuator_fault
  joint_5/after_spring_angle   joint_5/load_encoder_position   joint_5/torque_estimate   joint_5/actuator_fault
  joint_7/after_spring_angle   joint_7/load_encoder_position   joint_7/torque_estimate   joint_7/actuator_fault

QDD joints — load_encoder_position + torque_estimate + actuator_fault (6 joints × 3 = 18):
  joint_1/load_encoder_position   joint_1/torque_estimate   joint_1/actuator_fault
  joint_3/load_encoder_position   joint_3/torque_estimate   joint_3/actuator_fault
  joint_4/load_encoder_position   joint_4/torque_estimate   joint_4/actuator_fault
  joint_6/load_encoder_position   joint_6/torque_estimate   joint_6/actuator_fault
  joint_8/load_encoder_position   joint_8/torque_estimate   joint_8/actuator_fault
  joint_9/load_encoder_position   joint_9/torque_estimate   joint_9/actuator_fault

IMU (10):
  imu/orientation.x   imu/orientation.y   imu/orientation.z   imu/orientation.w
  imu/linear_acceleration.x   .y   .z
  imu/angular_velocity.x      .y   .z

Mechanical contact switches (4):
  left_toe_switch/contact
  left_heel_switch/contact
  right_toe_switch/contact
  right_heel_switch/contact
```

### Target Update Rates

```
controller_manager loop:    1000 Hz   (FIFO-50 RT thread, PREEMPT_RT kernel required)
Actuator CAN commands:      1000 Hz   (classic CAN 1 Mbps TX; ODrive configured to broadcast at 1 kHz)
AS5048A encoder reads:      1000 Hz   (SPI3 burst, 8 bytes per cycle — 4 SEA joints)
GPIO contact switch reads:  1000 Hz   (pre-opened sysfs fd — no open() overhead)
ODrive CAN telemetry RX:    1000 Hz   (CAN-FD 5 Mbps from ODrive → Pi)
BNO085 IMU UART stream:      400 Hz   (3 Mbaud, FIFO-buffered, no clock stretching)
Sensor fusion publish:       100 Hz
```

---

## Package Layout

```
nexus_final_ws/
├── zeus/                       Metapackage (groups all other packages)
├── zeus_can_interface/         Low-level SocketCAN driver for ODrive CAN messages
├── zeus_hardware_interface/    ROS 2 control hardware plugin — the main hardware bridge
├── zeus_description/           Robot URDF/xacro and ros2_control configuration
├── zeus_bringup/               Launch files, controller YAML, and utility scripts
├── zeus_control_interface/     Python placeholder for RL policy commands
├── zeus_sensor_fusion/         Contact-aided InEKF state estimator
└── zeus_gazebo/                Simulation scaffold (not yet active)
```

---

## Package Details

### `zeus_can_interface`

A thin C++ library wrapping Linux SocketCAN.

- Opens a raw CAN socket on any named interface (`can_odrive`, `can1`, ...).
- Enables `CAN_RAW_FD_FRAMES` so the socket can receive ODrive CAN-FD broadcasts.
- `send_position_target(node_id, position, vel_ff)` — sends ODrive `Set_Input_Pos` (0x00C)
  as a **classic CAN frame** (1 Mbps). Includes velocity feedforward in bytes 4–5.
- `send_axis_state(node_id, state)` — sends `Set_Axis_State` (0x007).
- `read_frame(frame)` — non-blocking read; accepts both classic (16 B) and FD (72 B) frames.
- ODrive CANSimple message IDs decoded:
  - `0x009 Get_Encoder_Estimates` — position (rev) and velocity (rev/s).
  - `0x01C Get_Torques` — torque target and torque estimate (Nm).

Key files:
- [zeus_can_interface/include/zeus_can_interface/socketcan.hpp](zeus_can_interface/include/zeus_can_interface/socketcan.hpp)
- [zeus_can_interface/src/socketcan.cpp](zeus_can_interface/src/socketcan.cpp)

---

### `zeus_hardware_interface`

The ROS 2 control `SystemInterface` plugin. This is where all sensors and actuators live.

Key files:
- [zeus_hardware_interface/include/zeus_hardware_interface/zeus_system.hpp](zeus_hardware_interface/include/zeus_hardware_interface/zeus_system.hpp)
- [zeus_hardware_interface/src/zeus_system.cpp](zeus_hardware_interface/src/zeus_system.cpp)
- [zeus_hardware_interface/src/encoder_utils.cpp](zeus_hardware_interface/src/encoder_utils.cpp) — AS5048A SPI reads
- [zeus_hardware_interface/src/sensor_utils.cpp](zeus_hardware_interface/src/sensor_utils.cpp) — BNO085 SHTP/UART reads

#### Lifecycle

| Stage | What happens |
|-------|-------------|
| `on_init()` | Reads xacro hardware params; allocates all state/command arrays (commands initialised to NaN); detects sensor elements from URDF |
| `on_configure()` | Opens CAN sockets, encoder SPI, IMU UART; exports GPIO pins via sysfs and pre-opens value file descriptors |
| `on_activate()` | Marks hardware ready; resets all fault-monitoring state (e-stop latch, fault gate arming, staleness clocks, TX-fail counters) and re-NaNs commands — this is the recovery path from a latched full stop |
| `read()` | 1. Reads 4 AS5048A encoders (SEA joints) → `after_spring_angle`. 2. Drains ODrive CAN frames → `load_encoder_position`, `torque_estimate` (all joints) + heartbeat (axis_error/axis_state) with per-frame RX timestamps. 3. Reads BNO085 SHTP packets → IMU states. 4. Reads GPIO switches → `contact` states. 5. Evaluates per-joint `actuator_fault` bitmask and the full-stop fault gate |
| `write()` | If the full-stop gate is latched: commands IDLE to all axes (first 10 cycles) then sends nothing. Otherwise, for each joint: passes `hw_commands_[i]` **directly** to `send_position_target()` with velocity feedforward computed as `(cmd[n] - cmd[n-1]) × 1000 Hz`. No smoothing filter — the upstream commander already delivers a smooth 1 kHz interpolated stream. Skips joints where `hw_commands_[i]` is NaN (controller not yet active). Consecutive send failures feed the `0x8` TX-failing fault bit. |
| `on_deactivate()` | Stops issuing commands |
| `on_cleanup()` | Closes all fds; unexports GPIO pins; closes SPI/CAN sockets |

> **NaN initialisation:** `hw_commands_` is initialised to NaN. `forward_command_controller`
> also sets command interfaces to NaN on activate. `write()` skips any joint still at NaN,
> preventing garbage CAN frames until the first real command arrives.

#### AS5048A Encoder Chain

4 encoders daisy-chained on **Jetson SPI1** (`/dev/spidev0.0`), covering the 4 SEA joints only
(left/right hip_pitch and knee_pitch).

QDD joints (hip_roll, ankle_pitch, waist) have no spring and therefore no AS5048A encoder;
their output angle is read directly from the ODrive via CAN (`load_encoder_position`, turns).

Each encoder returns a 13-bit angle (0–8191 counts = 0–2π radians). The driver reads all 4
in one 8-byte SPI burst, applies parity checking, and runs a small first-order low-pass
filter (α = 0.2) to reduce noise.

**Enable SPI1 on Jetson Orin Nano:**
```bash
sudo /opt/nvidia/jetson-io/jetson-io.py
# Navigate: Configure Jetson 40-pin header → Configure header pins manually
# Enable: SPI1 (MOSI/MISO/SCK/CS0) → save and reboot
ls /dev/spidev0.0   # should appear after reboot
```

SPI1 wiring (Jetson Orin Nano 40-pin header):
```
MOSI → Pin 19  (SPI1_MOSI)
MISO → Pin 21  (SPI1_MISO)
SCLK → Pin 23  (SPI1_CLK)
CS0  → Pin 24  (SPI1_CS0)   master chip-select for the daisy-chain
```

#### BNO085 IMU

The BNO085 is driven over **hardware UART** (`/dev/ttyTHS0`), which is Jetson Orin Nano's
UART1 exposed on the 40-pin header.

The SHTP packet framing is identical to the SPI variant. The driver opens `/dev/ttyTHS0`
at 3 Mbaud in raw mode, streams SHTP packets from the UART RX FIFO, and accumulates partial
packets in an internal buffer between `read()` calls.

Three report types enabled at startup:
- Rotation vector → `orientation.{x,y,z,w}`
- Linear acceleration (gravity-removed) → `linear_acceleration.{x,y,z}`
- Gyroscope → `angular_velocity.{x,y,z}`

**Enable UART on Jetson:** `/dev/ttyTHS0` is available by default on Jetson Orin Nano — no extra
configuration needed. If the device does not appear, check `ls /dev/ttyTHS*`.

UART wiring (Jetson Orin Nano 40-pin header):
```
TX (Jetson → IMU RX) → Pin 8   (UART1_TXD)
RX (Jetson ← IMU TX) → Pin 10  (UART1_RXD)
RESET (optional)     → any free GPIO pin; set imu_reset_gpio=-1 in xacro to disable
```

Default config in `zeus_ros2_control.xacro`:
```
/dev/ttyTHS0   3000000 baud   RESET=disabled (imu_reset_gpio=-1)   report_interval=2500µs (400 Hz)
```

#### Mechanical Contact Switches

The 4 switches are wired directly to GPIO pins via Linux sysfs:

1. **`on_configure()`**: exports each pin, sets direction to `in`, opens `/sys/class/gpio/gpioN/value`.
2. **`read()`**: `lseek(fd, 0, SEEK_SET); read(fd, buf, 1)` — ~1 µs latency, no `open()` per cycle.
3. **`on_cleanup()`**: closes fds, unexports pins.

---

### `zeus_description`

URDF and ros2_control xacro files.

Key files:
- [zeus_description/urdf/zeus_urdf.xacro](zeus_description/urdf/zeus_urdf.xacro) — full robot geometry
- [zeus_description/urdf/zeus_ros2_control.xacro](zeus_description/urdf/zeus_ros2_control.xacro) — full hardware plugin config
- [zeus_description/urdf/single_joint_test_robot.xacro](zeus_description/urdf/single_joint_test_robot.xacro) — single joint test robot
- [zeus_description/urdf/single_joint_test.xacro](zeus_description/urdf/single_joint_test.xacro) — single joint hardware config

---

### `zeus_bringup`

Launch files, controller YAML, and utility scripts.

#### Controller configs

| File | Purpose |
|------|---------|
| [zeus_bringup/config/zeus_controllers.yaml](zeus_bringup/config/zeus_controllers.yaml) | Full robot — all 10 joints |
| [zeus_bringup/config/single_joint_controllers.yaml](zeus_bringup/config/single_joint_controllers.yaml) | Single joint test — 1 joint, 1000 Hz |

#### Launch files

| File | Purpose |
|------|---------|
| [single_joint_test.launch.py](zeus_bringup/launch/single_joint_test.launch.py) | **Primary test** — single ODrive actuator, full ROS stack at 1 kHz |
| [hardware.launch.py](zeus_bringup/launch/hardware.launch.py) | Full robot stack — all sensors + actuators + all controllers |
| [single_actuator_command_test.launch.py](zeus_bringup/launch/single_actuator_command_test.launch.py) | Older single-joint command test |
| [hardcoded_single_actuator_test.launch.py](zeus_bringup/launch/hardcoded_single_actuator_test.launch.py) | Hardcoded command sequence |
| [sim.launch.py](zeus_bringup/launch/sim.launch.py) | Simulation bringup (Gazebo — not yet active) |

#### Utility scripts

| Script | Purpose |
|--------|---------|
| [single_joint_commander.py](zeus_bringup/scripts/single_joint_commander.py) | Hip Pitch R gait trajectory commander — homes, enters CLOSED_LOOP, runs ±20° trajectory at 1 kHz |
| [trajectory_plotter.py](zeus_bringup/scripts/trajectory_plotter.py) | Records target vs actual ODrive encoder position and saves a PNG plot |
| [odrive_diag.py](zeus_bringup/scripts/odrive_diag.py) | Reads ODrive heartbeat and encoder frames, prints axis state and errors |

---

### `zeus_sensor_fusion`

A full state estimator for the lower torso. Given IMU data, encoder angles, and contact
switch readings, it outputs: velocity, position, orientation, and height above ground.

Key files:
- [zeus_sensor_fusion/zeus_sensor_fusion/lie_group.py](zeus_sensor_fusion/zeus_sensor_fusion/lie_group.py) — SE_{N+2}(3) Lie group math
- [zeus_sensor_fusion/zeus_sensor_fusion/kinematics.py](zeus_sensor_fusion/zeus_sensor_fusion/kinematics.py) — Zeus leg forward kinematics
- [zeus_sensor_fusion/zeus_sensor_fusion/inekf.py](zeus_sensor_fusion/zeus_sensor_fusion/inekf.py) — the filter itself
- [zeus_sensor_fusion/zeus_sensor_fusion/sensor_fusion_node.py](zeus_sensor_fusion/zeus_sensor_fusion/sensor_fusion_node.py) — ROS 2 node
- [zeus_sensor_fusion/config/kinematics.yaml](zeus_sensor_fusion/config/kinematics.yaml) — link lengths **(must be measured)**
- [zeus_sensor_fusion/config/inekf_params.yaml](zeus_sensor_fusion/config/inekf_params.yaml) — filter noise parameters

#### The Algorithm: Contact-Aided Right-Invariant EKF (InEKF)

Based on Hartley et al. 2019, "Contact-Aided Invariant Extended Kalman Filtering for Robot State Estimation."

The InEKF exploits the geometric structure of the robot's motion: the error dynamics on the
SE_{N+2}(3) Lie group are *independent of the state estimate*, making it far more robust and
fast-converging than a standard EKF.

**State representation**

```
X  =  ┌ R    v    p    d_L   d_R ┐     (7×7 when both feet are in contact)
       │ 0    1    0    0     0   │
       │ 0    0    1    0     0   │
       │ 0    0    0    1     0   │
       └ 0    0    0    0     1   ┘

R     : 3×3 rotation matrix (body → world)
v     : 3-vector, linear velocity in world frame
p     : 3-vector, position of IMU in world frame
d_L/R : 3-vector, world-frame position of left/right foot contact points
θ     : [b_g; b_a], 6-vector, IMU gyro and accel biases
```

**Forward kinematics chain (per leg)**
```
T_hip_offset → Ry(hip_pitch) → Rx(hip_roll) → translate(0, 0, -thigh_length)
  → Ry(knee_pitch) → translate(0, 0, -shank_length)
  → Ry(ankle_pitch) → translate(0, 0, -foot_height) ──► contact point in body frame
```

#### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/zeus/estimated_height` | `std_msgs/Float64` | z-coordinate of IMU in world frame (metres) |
| `/zeus/estimated_velocity` | `geometry_msgs/TwistWithCovariance` | Body-frame linear velocity + covariance |
| `/zeus/estimated_pose` | `geometry_msgs/PoseWithCovariance` | Full position + orientation + covariance |
| `/zeus/contact_state` | `std_msgs/Bool` | True if any foot is in confirmed contact |
| `/zeus/imu_bias_gyro` | `geometry_msgs/Vector3Stamped` | Estimated gyroscope bias (rad/s) |
| `/zeus/imu_bias_accel` | `geometry_msgs/Vector3Stamped` | Estimated accelerometer bias (m/s²) |

---

## Build

Full build from workspace root:

```bash
cd ~/nexus_final_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Faster incremental build (hardware + bringup only — needed after C++ changes):

```bash
colcon build --packages-select zeus_can_interface zeus_hardware_interface zeus_description zeus_bringup
source install/setup.bash
```

Python scripts only (no rebuild needed — they are installed as symlinks):

```bash
colcon build --packages-select zeus_bringup
```

---

## Single Joint Test

The single joint test validates the full ROS 2 control stack end-to-end with one ODrive S1
actuator, **without needing any SPI encoders or IMU**. It uses `command_only_mode` in the
hardware interface so state interfaces mirror the commands instead of reading from SPI.

### What runs and what each node does

```
Terminal 1: ros2 launch zeus_bringup single_joint_test.launch.py
  │
  ├── robot_state_publisher
  │     Reads single_joint_test_robot.xacro → publishes /robot_description topic.
  │     ros2_control_node subscribes to this topic to get hardware config.
  │
  ├── ros2_control_node  (controller_manager)
  │     Loads ZeusSystemHardware plugin → opens CAN socket on can_odrive.
  │     Runs FIFO-50 RT thread at 1000 Hz calling read() → update() → write().
  │     In command_only_mode: read() skips SPI/IMU/GPIO, state mirrors command.
  │     write() sends Set_Input_Pos (0x00C) classic CAN to ODrive at 1 kHz.
  │     Also receives ODrive encoder (0x009) and torque (0x01C) CAN-FD frames.
  │
  ├── spawner → forward_command_controller
  │     Type: forward_command_controller/ForwardCommandController
  │     Subscribes to /forward_command_controller/commands (Float64MultiArray).
  │     Writes the received value directly to hw_commands_[0] each cycle.
  │
  └── spawner → joint_state_broadcaster
        Type: joint_state_broadcaster/JointStateBroadcaster
        Reads hw_states_[]: load_encoder_position, torque_estimate, after_spring_angle,
        actuator_fault. Publishes /joint_states and /dynamic_joint_states at 1 kHz.

Terminal 2: ros2 run zeus_bringup single_joint_commander.py
  │
  └── HipPitchCommander node
        1. Sends IDLE via raw CAN → clears ODrive errors from previous session.
        2. Reads current ODrive pos_estimate via CAN (0x009) → stores as home (0°).
        3. Sends Set_Controller_Mode: POSITION_CONTROL + INPUT_MODE_PASSTHROUGH.
        4. Sends Set_Axis_State: CLOSED_LOOP_CONTROL.
        5. Verifies via ODrive heartbeat (0x001) that CLOSED_LOOP was accepted.
        6. Publishes Hip Pitch R gait trajectory at 1 kHz to
           /forward_command_controller/commands.
           All positions are relative to home: home + lerp(waypoints, t % 0.9s).
        On Ctrl-C: commands home position, then sends IDLE.
```

### Control loop at 1 kHz — what happens every millisecond

```
1ms tick (FIFO-50 RT thread):

  read()
    ├── drain CAN socket (non-blocking) for ODrive frames
    │     0x001 → axis_error + axis_state (heartbeat, expected every 10 ms)
    │     0x009 → hw_states_[0] (load_encoder_position, velocity)
    │     0x01C → hw_states_[0] (torque_estimate)
    │     [SPI encoders, IMU, GPIO skipped in command_only_mode]
    └── evaluate actuator_fault bitmask + full-stop fault gate
          (stale heartbeat/telemetry, axis_error, TX failures)

  update()
    ├── joint_state_broadcaster.update()
    │     copies hw_states_[] → publishes /dynamic_joint_states
    └── forward_command_controller.update()
          reads latest /forward_command_controller/commands message
          writes value → hw_commands_[0]

  write()
    ├── fault gate latched? → send IDLE to all axes (first 10 cycles), then nothing
    └── hw_commands_[0] is not NaN?
          vel_ff = (hw_commands_[0] - prev_hw_commands_[0]) × 1000  [rev/s]
          send_position_target(node_id=0, position=hw_commands_[0], vel_ff=vel_ff)
          → CAN-FD frame (72 bytes, CANFD_BRS) → MKS CANable Pro → CAN bus → ODrive
```

### URDF / hardware config

The single joint test uses its own minimal xacro:

- **[single_joint_test_robot.xacro](zeus_description/urdf/single_joint_test_robot.xacro)** — robot
  structure (base_link + link_0 + continuous joint_0)
- **[single_joint_test.xacro](zeus_description/urdf/single_joint_test.xacro)** — hardware plugin config:

```xml
<plugin>zeus_hardware_interface/ZeusSystemHardware</plugin>
<param name="can0">can_odrive</param>
<param name="command_only_mode">true</param>    <!-- no SPI encoders needed -->
<param name="num_daisy_encoders">1</param>

<joint name="joint_0">
  <command_interface name="target_actuator_angle"/>
  <state_interface name="after_spring_angle"/>
  <state_interface name="load_encoder_position"/>
  <state_interface name="torque_estimate"/>
  <state_interface name="actuator_fault"/>
  <param name="can_bus">can_odrive</param>
  <param name="node_id">0</param>               <!-- ODrive CAN node ID -->
</joint>
```

### Controller config

[zeus_bringup/config/single_joint_controllers.yaml](zeus_bringup/config/single_joint_controllers.yaml):

```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000          # Hz — the RT control loop rate
    forward_command_controller:
      type: forward_command_controller/ForwardCommandController
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

forward_command_controller:
  ros__parameters:
    joints: [joint_0]
    interface_name: target_actuator_angle    # in ODrive turns (revolutions)

joint_state_broadcaster:
  ros__parameters:
    joints: [joint_0]
    interfaces: [after_spring_angle, load_encoder_position, torque_estimate, actuator_fault]
```

### Gait trajectory

The commander replays the **Hip Pitch R** column from the gait table.
22 Hz waypoints (every 45 ms) are linearly interpolated to a smooth 1 kHz stream:

```
Waypoints (22 Hz, ±20° range):
  t=0.000s: -20°   t=0.225s:   0°   t=0.450s: +20°
  t=0.675s:   0°   t=0.900s: -20°  (cycle repeats)

Sent to ODrive at 1 kHz as absolute turns:
  position = home_rev + lerp(waypoints, t % 0.9s) / 360
  vel_ff   = Δposition × 1000 Hz  [computed in hardware interface write()]
```

Positions are always relative to **home** — wherever the motor physically was
when the commander started is declared 0°. No need to zero the ODrive manually.

### Tuned ODrive gains

These gains were found to give ~6.7° RMS tracking error at 1.11 Hz, ±20° trajectory
(down from 24.9° with default gains and no velocity feedforward):

```python
# In odrivetool:
odrv0.axis0.controller.config.pos_gain = 25          # Nm/turn
odrv0.axis0.controller.config.vel_gain = 0.42         # Nm/(turn/s)
odrv0.axis0.controller.config.vel_integrator_gain = 0.1
odrv0.save_configuration()
```

### ODrive CAN broadcast rates (required for fault monitoring)

The hardware interface monitors each ODrive's heartbeat and telemetry freshness at
1 kHz. For that to work, **every one of the 10 ODrives** must broadcast at these
rates (set once per unit via odrivetool, values live in ODrive flash):

```python
# In odrivetool:
odrv0.axis0.config.can.heartbeat_msg_rate_ms = 10   # heartbeat (0x001): axis_error + axis_state
odrv0.axis0.config.can.encoder_msg_rate_ms   = 1    # Get_Encoder_Estimates (0x009) at 1 kHz
odrv0.axis0.config.can.torques_msg_rate_ms   = 1    # Get_Torques (0x01C) at 1 kHz
odrv0.save_configuration()
```

If an ODrive is swapped or re-flashed without re-applying these, its joint will
(correctly) report stale heartbeat/telemetry faults.

### Per-joint actuator_fault state interface

Every joint exports an `actuator_fault` state interface, published on
`/dynamic_joint_states` by the joint_state_broadcaster. `0.0` = healthy; any
nonzero value is an OR'd reason bitmask:

| Bit | Meaning | Trips when |
|-----|---------|-----------|
| `0x1` | Heartbeat stale | No heartbeat frame for > 25 ms (> 2 missed at 10 ms rate) |
| `0x2` | Telemetry stale | No encoder estimate **or** torque frame for > 5 ms (> 5 missed 1 kHz frames) |
| `0x4` | ODrive axis_error | Heartbeat reports a nonzero error (undervoltage, watchdog expired, DRV fault, …) |
| `0x8` | CAN TX failing | 5 consecutive `Set_Input_Pos` send failures from `write()` |

Transitions are logged once (edge-triggered, no 1 kHz spam) via `RCLCPP_WARN`
with the raw `axis_error` hex plus a decoded breakdown (fw 0.6.x error names)
and the current axis state, e.g.:

```
[ZeusSystemHardware]: joint_3 (can0 node 4) FAULT mask=0x5 [HEARTBEAT_STALE|AXIS_ERROR]
  axis_error=0x01000000 [WATCHDOG_TIMER_EXPIRED] axis_state=1 (IDLE)
```

Recovery back to `0.0` is logged at INFO level. At startup the staleness clocks
begin at the first `read()` cycle, so ODrives still booting get one full timeout
window before being flagged.

### Full-stop fault gate (any fault → all joints stop)

A single faulted joint gates **all 10 joints**, not just the faulted one — a dead
ankle with the rest of the leg still tracking a gait is worse than a coordinated
stop. Behavior:

- **Arming** — the gate arms once all 10 joints report healthy at the same time
  (logged: `Fault gate ARMED`). Until then faults are published and warned about
  but do not trip the stop, so launch order at bringup doesn't matter.
- **Trip** — the moment any `actuator_fault` goes nonzero while armed, the
  hardware interface latches a full stop (logged at ERROR with the triggering
  joint and decoded reason): it commands `AxisState = IDLE` (torque off) to all
  10 ODrives for 10 consecutive cycles, then stops sending CAN frames entirely.
  Halting the `Set_Input_Pos` stream also trips each ODrive's own 3 ms CAN
  watchdog — torque dies on every axis even if the IDLE frames are lost.
- **Latched** — the stop does not auto-clear when the fault clears. Recover by
  cycling the hardware component:

  ```bash
  ros2 control set_hardware_component_state ZeusSystem inactive
  ros2 control set_hardware_component_state ZeusSystem active
  ```

  On reactivation all fault state is reset, commands are re-NaN'd (nothing is
  sent until the commander publishes fresh targets), the gate re-arms only once
  every joint is healthy again, and the ODrives must be put back into
  CLOSED_LOOP_CONTROL by the commander before motion resumes.

IDLE (coast) is used rather than position-hold deliberately: holding would
require continuing to trust the exact command/telemetry path that just proved
unhealthy.

### Step-by-step: bring up and run

```bash
# 1. Bring up CAN interface — MKS CANable Pro USB adapter (do once per reboot)
sudo ip link set can_odrive down 2>/dev/null; true
sudo ip link set can_odrive up type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
sudo ip link set can_odrive txqueuelen 100

# 2. (Optional) Verify ODrive is alive and healthy
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
python3 ~/nexus_final_ws/zeus_bringup/scripts/odrive_diag.py

# 3. Terminal 1 — launch the full ROS stack
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
ros2 launch zeus_bringup single_joint_test.launch.py
# Wait for: "Successful set up FIFO RT scheduling policy with priority 50"
# and:      "Configured and activated forward_command_controller"

# 4. Terminal 2 — run the gait trajectory commander
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
ros2 run zeus_bringup single_joint_commander.py
# Watch for: "[5/5] HOME SET" and "ODrive confirmed: CLOSED_LOOP_CONTROL"
# Motor will oscillate ±20° at ~1.11 Hz

# 5. Terminal 3 — record and plot tracking performance (optional)
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
ros2 run zeus_bringup trajectory_plotter.py 10   # records 10 s
# Plot saved to /tmp/trajectory_plot.png
# Copy to laptop: scp vismay@<pi-ip>:/tmp/trajectory_plot.png .
```

### Topics active during single joint test

| Topic | Publisher | Subscriber | Rate |
|-------|-----------|------------|------|
| `/robot_description` | robot_state_publisher | ros2_control_node | once |
| `/forward_command_controller/commands` | single_joint_commander.py | forward_command_controller | 1 kHz |
| `/joint_states` | joint_state_broadcaster | — | 1 kHz |
| `/dynamic_joint_states` | joint_state_broadcaster | single_joint_commander.py | 1 kHz |

---

## Running the Full Hardware Stack

### 1. Bring up CAN buses

Plug both MKS CANable Pro adapters into USB before running. After udev rules are in place they
appear as `can_odrive` and `can1`.

```bash
# Primary CAN bus — MKS CANable #1 (ODrive joints 0-4)
sudo ip link set can_odrive down 2>/dev/null; true
sudo ip link set can_odrive up type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
sudo ip link set can_odrive txqueuelen 100

# Secondary CAN bus — MKS CANable #2 (ODrive joints 5-9)
sudo ip link set can1 down 2>/dev/null; true
sudo ip link set can1 up type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
sudo ip link set can1 txqueuelen 100
```

### 2. Launch the full hardware stack

```bash
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
ros2 launch zeus_bringup hardware.launch.py
```

### 3. Launch sensor fusion (in a second terminal)

```bash
source /opt/ros/jazzy/setup.bash && source ~/nexus_final_ws/install/setup.bash
ros2 launch zeus_sensor_fusion sensor_fusion.launch.py
```

### 4. Check everything started correctly

```bash
ros2 control list_hardware_interfaces    # expect 48 state + 10 command
ros2 control list_controllers
ros2 topic echo /zeus/estimated_height
ros2 topic echo /dynamic_joint_states
```

---

## Sending Actuator Commands (Full Robot)

The full robot forward command controller expects 10 values (one per joint, in ODrive turns):

```bash
ros2 topic pub /rl_forward_command_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}" --once
```

> **Use very small values during initial bring-up.** Commands go directly to the ODrive
> position controller. Units are ODrive turns (revolutions), not radians.

---

## Before You Trust the State Estimates

The kinematics config at [zeus_sensor_fusion/config/kinematics.yaml](zeus_sensor_fusion/config/kinematics.yaml) contains **placeholder link lengths**:

```yaml
thigh_length: 0.30   # PLACEHOLDER — measure hip joint to knee joint (metres)
shank_length: 0.30   # PLACEHOLDER — measure knee joint to ankle joint (metres)
foot_height:  0.05   # PLACEHOLDER — measure ankle joint to contact point (metres)
left_hip_offset:  [0.0,  0.05, 0.0]   # PLACEHOLDER
right_hip_offset: [0.0, -0.05, 0.0]   # PLACEHOLDER
```

Measure the actual distances on the physical robot and update this file before
relying on height or velocity estimates.

---

## Useful Debug Commands

```bash
# ROS 2 control
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers

# Check CAN bus is up and ODrive is broadcasting
candump can_odrive                             # should see 0x001, 0x009, 0x01C frames
python3 ~/nexus_final_ws/zeus_bringup/scripts/odrive_diag.py   # prints axis state + errors

# Joint and sensor states
ros2 topic echo /dynamic_joint_states
ros2 topic echo /imu_sensor_broadcaster/imu

# State estimates
ros2 topic echo /zeus/estimated_height
ros2 topic echo /zeus/estimated_velocity
ros2 topic echo /zeus/estimated_pose

# GPIO switch reading
cat /sys/class/gpio/gpio4/value     # left_toe
cat /sys/class/gpio/gpio5/value     # left_heel
cat /sys/class/gpio/gpio6/value     # right_toe
cat /sys/class/gpio/gpio13/value    # right_heel

# IMU UART stream
stty -F /dev/ttyTHS0 3000000 raw
hexdump -C /dev/ttyTHS0 | head -20    # should show SHTP packets at 400 Hz

# Verify SPI1 encoder device (requires jetson-io SPI1 enable + reboot)
ls /dev/spidev0.0
```

---

## Hardware Wiring Summary

```
┌──────────────────────────────────────────────────────────────────────┐
│                    Jetson Orin Nano (40-pin header)                  │
│                                                                      │
│  USB port 1 ──► MKS CANable Pro ──► can_odrive  (joints 0-4, CAN-FD)│
│  USB port 2 ──► MKS CANable Pro ──► can1        (joints 5-9, CAN-FD)│
│                                                                      │
│  SPI1  Pin 19 (MOSI) ─┐                                             │
│        Pin 21 (MISO) ─┤─► AS5048A daisy-chain (4 SEA encoders)     │
│        Pin 23 (CLK)  ─┤     /dev/spidev0.0                          │
│        Pin 24 (CS0)  ─┘                                             │
│                                                                      │
│  UART1 Pin  8 (TXD) ────────► BNO085 RX                             │
│        Pin 10 (RXD) ◄──────── BNO085 TX   /dev/ttyTHS0              │
│                                                                      │
│  Pin 11 (GPIO01) ──► left_toe_switch   (sysfs GPIO 493)             │
│  Pin 13 (GPIO11) ──► left_heel_switch  (sysfs GPIO 492)             │
│  Pin 15 (GPIO12) ──► right_toe_switch  (sysfs GPIO 490)             │
│  Pin 16 (GPIO50) ──► right_heel_switch (sysfs GPIO 489)             │
└──────────────────────────────────────────────────────────────────────┘
```

All device paths, GPIO numbers, and baud rates can be overridden in
[zeus_description/urdf/zeus_ros2_control.xacro](zeus_description/urdf/zeus_ros2_control.xacro).

> **Enable SPI1** via `sudo /opt/nvidia/jetson-io/jetson-io.py` before first boot — see AS5048A section above.

---

## Current Limitations

- `zeus_gazebo` is a scaffold — simulation is not functional yet.
- `zeus_control_interface/rl_policy_node.py` is a placeholder — no RL policy loaded yet.
- Link lengths in `zeus_sensor_fusion/config/kinematics.yaml` are placeholders.
- SPI1 must be enabled via `jetson-io.py` before first use — see AS5048A section.
- GPIO sysfs numbers for contact switches must be verified on the actual Jetson board — see Contact Switch section.
- ODrive position commands are in revolutions (ODrive native units). Calibrate each axis in
  odrivetool before commanding motion.
- IMU RESET pin is disabled by default (`imu_reset_gpio=-1`); wire a GPIO and set the param if hard-reset is needed.
