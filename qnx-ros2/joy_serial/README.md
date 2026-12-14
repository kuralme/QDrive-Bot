# joy_serial

ROS 2 (`ament_cmake`) package that bridges `sensor_msgs/msg/Joy` inputs (from `joy_teleop_node` over QNX `hiddi`) to `geometry_msgs/msg/Twist` and ESP32 UART motor commands (`115200 8N1`).

## Prerequisites

* `io-hid` 
* A joystick ROS2 node like `joy_teleop`

### ROS 2 Topics (`joy_cmd_node`)

* **Subscribed:** `/joy` (`sensor_msgs/msg/Joy`) — Joystick axes and button states published at 50 Hz by `joy_teleop_node`.
* **Published:** `/cmd_vel` (`geometry_msgs/msg/Twist`) — Scaled target velocities (`linear.x` in m/s, `angular.z` in rad/s) published at 20 Hz (50 ms timer).

### Serial / UART Interface

* **Port & Framing:** `/dev/ser1` (configurable via `serial_dev`) at `115200` baud, 8N1, raw `termios` mode.
* **Outbound Velocity Stream (20 Hz / 50 ms):** `C,<linear_x>,<angular_z>\n` — Streamed continuously to satisfy the ESP32 500 ms command timeout and zeroed on `/joy` timeout (`joy_timeout_ms`) or node shutdown.
* **Outbound Stall Reset:** `R\n` — Sent once on rising edge of `reset_button` to clear stall/fault state on the ESP32.
* **Inbound Telemetry:** Line-delimited (`\n`) ASCII status/telemetry lines read from the serial device on a background reader thread.

## Key Parameters

* `serial_dev` (`string`, default: `"/dev/ser1"`) — Target UART device path.
* `cmd_vel_topic` (`string`, default: `"/cmd_vel"`) — Output Twist topic name.
* `max_linear_x` (`double`, default: `0.35`) — Maximum forward/reverse speed in m/s.
* `max_angular_z` (`double`, default: `1.20`) — Maximum yaw rate in rad/s.
* `deadzone` (`double`, default: `0.08`) — Stick deadband threshold (`[0.0, 1.0)`).
* `linear_axis` (`int`, default: `1`) — `/joy` axis index for `linear.x`.
* `angular_axis` (`int`, default: `0`) — `/joy` axis index for `angular.z`.
* `enable_button` (`int`, default: `-1`) — Optional deadman button index (`-1` keeps velocity enabled without holding a button).
* `reset_button` (`int`, default: `8`) — Button index that triggers `R\n` on press.
* `joy_timeout_ms` (`int`, default: `300`) — Zeroes target velocities if no `/joy` message arrives within this window.
