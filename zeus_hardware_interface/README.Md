# zeus_hardware_interface

ROS 2 control hardware plugin for the Zeus robot.

This package bridges ROS 2 control to real hardware:

- SocketCAN commands to ODrive S1 motor drivers (2 buses × 5 nodes)
- SocketCAN telemetry from ODrive S1 drivers (encoder estimates, torques, heartbeat)
- AS5048A after-spring encoder SPI daisy-chain reads (4 SEA joints)
- BNO085 IMU UART (SHTP) reads
- Mechanical contact switch GPIO reads (sysfs)
- Per-joint fault monitoring with a system-wide full-stop gate

## Interfaces

Command interfaces:

```text
joint_0/target_actuator_angle
...
joint_9/target_actuator_angle
```

State interfaces:

```text
SEA joints (joint_0, joint_2, joint_5, joint_7):
  <joint>/after_spring_angle
  <joint>/load_encoder_position
  <joint>/torque_estimate
  <joint>/actuator_fault

QDD joints (joint_1, joint_3, joint_4, joint_6, joint_8, joint_9):
  <joint>/load_encoder_position
  <joint>/torque_estimate
  <joint>/actuator_fault

imu/orientation.x .y .z .w
imu/linear_acceleration.x .y .z
imu/angular_velocity.x .y .z

left_toe_switch/contact
left_heel_switch/contact
right_toe_switch/contact
right_heel_switch/contact
```

Total:

```text
10 command interfaces
48 state interfaces  (16 SEA + 18 QDD + 10 IMU + 4 contact)
```

## actuator_fault bitmask

`0.0` = healthy; nonzero = OR'd reasons:

```text
0x1  heartbeat stale   (no 0x001 frame for > 25 ms)
0x2  telemetry stale   (no 0x009 or 0x01C frame for > 5 ms)
0x4  ODrive axis_error (nonzero error in heartbeat, fw 0.6.x codes)
0x8  CAN TX failing    (5 consecutive send failures)
```

Any single nonzero mask (once the gate has armed with all joints healthy)
latches a full stop: IDLE is commanded to all axes and position streaming
halts, which also trips each ODrive's own 3 ms CAN watchdog. Recovery:
deactivate + reactivate the hardware component. See the root README for
details.

## Timing Targets

```text
write() Set_Input_Pos commands: 1000 Hz
read() AS5048A encoder chain: 1000 Hz
read() GPIO contact switches: 1000 Hz
read() ODrive CAN telemetry drain: 1000 Hz
BNO085 report interval: 400 Hz
```

ODrive S1 should be configured to publish:

```text
heartbeat_msg_rate_ms = 10
encoder_msg_rate_ms = 1
torques_msg_rate_ms = 1
```

## Key Files

```text
include/zeus_hardware_interface/zeus_system.hpp
src/zeus_system.cpp
```

Main ROS 2 control hardware plugin (CAN, fault monitoring, full-stop gate).

```text
include/zeus_hardware_interface/encoder_utils.hpp
src/encoder_utils.cpp
```

AS5048A encoder SPI helpers.

```text
include/zeus_hardware_interface/sensor_utils.hpp
src/sensor_utils.cpp
```

BNO085 UART/SHTP helpers.
