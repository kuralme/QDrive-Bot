# QDrive-Bot

A mixed-criticality differential-drive teleoperation stack running **ROS 2 Jazzy** C++ nodes on **QNX 8.0 (`aarch64le`)** on a Raspberry Pi 4B, paired over UART (`/dev/ser1`) with an **ESP32** controller running a deterministic PID-FF motor control and safety loop.

This repository brings together the QNX 8.0 ROS 2 teleoperation workspace (`qnx-ros2/`) and the ESP-IDF firmware (`esp-firmware/`) which was adapted for this integration, replaced micro-ROS with direct GPIO UART communication.


## Overview & Motivation

Most mobile robots are built on general-purpose operating systems where determinism, reliability, and safety are often treated as secondary concerns until something goes wrong. Background tasks, unpredictable scheduling, and sudden I/O latency can slip timing right when an actuator needs a timely command or a fault needs to be caught.

QNX addresses this with real-time determinism, predictable scheduling, and strict isolation. This project pairs a ROS 2 C++ teleoperation stack on QNX 8.0 with an embedded ESP32 controller so operator input and ROS messaging stay separated from deterministic motor control and hardware fault handling.

## System Architecture

* **QNX 8.0 Target (Raspberry Pi 4B):** Configured with `io-hid` support for gamepad input and a partitioned SD card layout separating the QNX OS from the `/ros2` workspace. I used Logitech F710 controller in D-Mode.

* **ROS 2 Jazzy Nodes (`qnx-ros2/src/`):**
* `joy_teleop_hiddi` (integrated from example qnx project *Baby-Robot-Arm-with-Gamepad-Control*) reads gamepad state via HIDDI and publishes `sensor_msgs/msg/Joy`.

* `joy_serial` (`joy_cmd_node`) subscribes to `/joy`, applies deadzone filtering and velocity limits, enforces a command timeout back to zero, publishes `geometry_msgs/msg/Twist` on `/cmd_vel`, sends commands at $20\text{ Hz}$ ($50\text{ ms}$) over `/dev/ser1`, reads ESP32 frames in an `rx_loop` thread, and unblocks serial reads for clean `SIGINT` teardown.

* **ESP32-WROOM-32U Firmware (`esp-firmware/`):** Built with ESP-IDF / FreeRTOS using dual-core SMP scheduling, running a periodic `esp_timer` PID-FF wheel control loop with encoder velocity filtering, stall detection (`SYSTEM_FAULT_STALL`), command timeout handling, task watchdog supervision, spinlock-protected shared state, and a $20\text{ Hz}$ UART task pinned to `APP_CPU` (`vTaskDelayUntil`).

## Jumper & Hardware Connections

**Raspberry Pi 4B (QNX 8.0) ↔ ESP32 UART2 (`/dev/ser1`):**
* RPi 4B `TX` GPIO14 ↔ ESP32 `RX` GPIO16 (3.3 V TTL)
* RPi 4B `RX` GPIO15 ↔ ESP32 `TX` GPIO17 (3.3 V TTL)
* RPi 4B `GND` Pin 6 ↔ ESP32 `GND` (shared ground reference)

**ESP32 ↔ Motor Driver (PWM / Direction):**
* `GPIO25` (`LEDC_CHANNEL_0`) → Left motor forward PWM
* `GPIO26` (`LEDC_CHANNEL_1`) → Left motor backward PWM
* `GPIO27` (`LEDC_CHANNEL_2`) → Right motor forward PWM
* `GPIO14` (`LEDC_CHANNEL_3`) → Right motor backward PWM

**ESP32 ↔ Wheel Encoders (Quadrature):**
* `GPIO32` → Right encoder channel A (internal pull-up enabled)
* `GPIO33` → Right encoder channel B (internal pull-up enabled)
* `GPIO34` → Left encoder channel A (input-only pin; use external pull-up if needed)
* `GPIO35` → Left encoder channel B (input-only pin; use external pull-up if needed)

**Power & Peripherals (motor rail isolated during bench testing):**
* 3S LiPo / power distribution → Motor driver and regulated rails for RPi 4B and ESP32
* Motor driver outputs → Left and right DC gearmotors
* Gamepad receiver / controller → Connected to RPi 4B USB port (`io-hid` / HIDDI input)


## Building, Transferring, and Running

### ESP32 Firmware (`esp-firmware/`)

0. Install approriate ESP-IDF version using Espressif's installer. IDF version 6.1.1 used for this project
1. Load ESP-IDF environment on the development host.
2. From `esp-firmware/`, configure if needed. The `Makefile` serves as helper to build, and flash to the ESP32:
```bash
cd esp-firmware
make setup
make build
make flash
# or simply:
make
```

### Cross-Compile ROS 2 Packages for QNX 8.0 (`qnx-ros2`)

0. Follow this [tutorial](https://github.com/qnx-ports/build-files/blob/main/ports/ros2/ros2-jazzy/README.md) to setup ros2 image within Docker
1. Ensure the QNX 8.0 SDP environment and QNX `aarch64le` ROS 2 Jazzy installation paths expected by `qnx-ros2/build_qnx_pkgs.sh` are configured on Linux host.
2. Run the build script to cross-compile `joy_teleop_hiddi` and `joy_serial` with `colcon` and the QNX toolchain (note this requires ROS2 Jazzy installed on host system. Use docker if not available):
```bash
cd qnx-ros2
./build_qnx_pkgs.sh
```

### Transfer Artifacts to QNX Target (`qnx-ros2/transfer_pkgs.sh`)

While both devices on same network, you can transfer packages using this script (or do it yourself) with scp. Set appropriate IP within the script and verify target network/transfer settings in `qnx-ros2/transfer_pkgs.sh` (targeting `/ros2/qdrive_ws` on the QNX 8.0 Raspberry Pi 4B).
Transfer the built libraries (`lib/`) and environment script (`ros2_env.sh`) to the target:
```bash
cd qnx-ros2
./transfer_pkgs.sh
```

### Run on QNX 8.0 Target

Source ros2 and start the nodes up and running:
```sh
cd /ros2/qdrive_ws
. ./ros2_env.sh
mkdir -p "$ROS_LOG_DIR"
chmod +x /ros2/opt/ros/jazzy/lib/*.so* ./lib/joy_teleop_hiddi/joy_teleop_node ./lib/joy_serial/joy_cmd_node
```

Launch the teleop node and serial bridge node (in separate shells or backgrounded as needed):

```sh
./lib/joy_teleop_hiddi/joy_teleop_node
./lib/joy_serial/joy_cmd_node
```

## Key Engineering Takeaways

* **Storage & Build Tuning:** Repartitioning the SD card into separate QNX and `/ros2` sections, customizing the QNX build (including `io-hid`), and selectively pruning the ROS 2 Jazzy package set kept deployment clean on the target.
* **Deterministic MCU Boundary:** Keeping real-time PID-FF loops, stall checks, and watchdog supervision on the ESP32 while using ROS 2 for higher-level messaging makes timing and fault behavior easier to reason about.

## Roadmap

* Integrate an IMU to improve localization accuracy.
* Integrate an OAK-D Lite camera for computer vision applications.
* Write a custom global navigation node or integrate ROS 2 Nav2.
