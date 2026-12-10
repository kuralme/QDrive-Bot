# QDrive-Bot

ESP32 differential-drive control firmware for a Raspberry Pi running QNX and ROS 2. ROS 2 stays on the Pi; this firmware uses a plain UART2 link and does not include micro-ROS.

## UART2 wiring

Connect the ESP32 and Pi-side 3.3 V UART adapter as follows:

| ESP32 | Pi-side UART |
| --- | --- |
| GPIO 17 (`TX2`) | RX |
| GPIO 16 (`RX2`) | TX |
| GND | GND |

Use 3.3 V UART logic (not RS-232 voltage levels), 921600 baud, 8 data bits, no parity, and 1 stop bit. Cross TX/RX and share ground.

## Wire protocol

Frames are ASCII, newline-terminated (`\n`; `\r\n` is accepted for commands), and use decimal numbers with a period. There is no ROS serialization or timestamp synchronization; the Pi should stamp received telemetry using its ROS clock.

Pi to ESP32:

- `C,<linear_x_mps>,<angular_z_rad_s>\n` — velocity command, equivalent to `/fastbot/cmd_vel`.
- `R\n` — clear a latched motor-stall fault, equivalent to `/fastbot/reset_fault`; reply is `A,R,OK\n`.

ESP32 to Pi, approximately 20 Hz:

- `T,<sequence>,<status>,<x_m>,<y_m>,<yaw_rad>,<linear_x_mps>,<angular_z_rad_s>\n`
- Status values: `0` OK, `1` motor-stall fault; `2` is reserved.
- `E,FORMAT\n` indicates a malformed or overlong command.

The sequence is an unsigned 32-bit counter and wraps naturally. The Pi can translate telemetry to `/fastbot/encoder_odom` and `/fastbot/heartbeat`. A velocity command timeout of 500 ms stops the motors.
