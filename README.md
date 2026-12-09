# NEXA Knee Exoskeleton

NEXA is a bilateral knee-exoskeleton research prototype. This source
contains the ROS 2 control and telemetry workspace, real-time CAN bench
models, and STM32 firmware for the foot-pressure sensors.

## ROS 2 workspace

The C++ SocketCAN nodes send motor commands and publish motor, encoder,
IMU and foot-sensor readings. Python nodes handle the locomotion-state
logic, torque references, WebSocket controls, and session logging. Custom
ROS messages are under [tutorial_interfaces](src/tutorial_interfaces), with
orchestration under [nexa_robot_bringup](src/nexa_robot_bringup).

Use Linux with ROS 2 Jazzy, SocketCAN and colcon. The scripts use Python
packages including numpy, pandas, websockets and aiofiles. From a shell with
the Jazzy environment sourced, run colcon build from the repository root.
After sourcing the resulting install/setup.bash, use the Makefile targets to
select the node or stack for your bench setup.

The replay node reads the path in NEXA_SENSOR_CSV. Set it to a synthetic
CSV that matches the columns used by sensors_read_simulator.py. The optional
WebSocket server defaults to loopback and uses NEXA_RECORD_DIR for locally
created records. Start it from the sourced ROS workspace so it can resolve
the ROS executables.

## Development milestones

| Period | Work |
| --- | --- |
| February 2025 | Contributed IMU integration documentation shared across the NEXA and HEXA projects. |
| 26 August 2025 | Preserved seven original ROS 2 changes covering SocketCAN startup, mixed-firmware motor feedback, interface lifecycle and graceful node shutdown. These commits are ancestors of the current branch. |
| August 2026 | Coordinated synchronized CAN polling across encoders, IMUs and pressure sensors, tested the right encoder, and traced a throughput bottleneck to the SPI clock. |
| September 2026 | Delivered a Simulink CAN decoder for plotting sensor feedback. The team moved to eight pressure sensors per insole, with ROS decoding and calibration tracked as follow-up work. |

## Simulink and firmware

[The 5 ms Simulink bench model](simulink/NEXA.slx) requires R2025b,
Simulink Desktop Real-Time and compatible PEAK-System CAN hardware. It
issues fixed bench requests and shows sensor and actuator telemetry.
The archived 1 ms and 2 ms models are under [simulink/history](simulink/history).
[FSR firmware](firmware) covers both the earlier six-channel Keil variant
and the later eight-channel MCU/CAN flow.

The original seven ROS 2 changes retain their sequence, messages, dates and
author display name. Installation paths, network defaults and contributor
email metadata were normalized in the imported trees.

This repository documents research and bench source. Reproduction requires
the matching devices and CAN configuration. The import did not include live
hardware, clinical or end-to-end ROS validation.
