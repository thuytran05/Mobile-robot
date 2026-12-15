---
trigger: glob
globs: "src/linorobot2_hardware/**"
description: Quy tắc bảo toàn kiến trúc firmware, giao tiếp micro-ROS và quy trình kiểm thử khi sửa linorobot2_hardware.
---

# Kiến trúc Firmware và Kiểm thử (`linorobot2_hardware`)

## 1. Bảo toàn Giao tiếp với `ws` (ROS 2 Jazzy)
- Trước khi thay đổi tên topic, `NODE_NAME`, `TOPIC_PREFIX`, frame ID, covariance hoặc chu kỳ timer điều khiển (`firmware.ino` có `#define CONTROL_TIMER 20`, nhưng timer thực tế được khởi tạo qua `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)`), phải đọc consumer tương ứng trong `/home/thuytran/ws` (`bringup.launch.py`, `default_robot.launch.py`, `ekf.yaml`, `navigation.yaml`).
- Các giao tiếp cốt lõi hiện tại trong `firmware.ino` và `esp32s3_config.h` (phân biệt chu kỳ cấu hình với tần số đo thực tế):
  - Publish: `odom/unfiltered` (`nav_msgs/Odometry`, dự kiến 50 Hz theo `control_timeout = 20` ms), `imu/data` hoặc `imu/data_raw` + `imu/mag` (phụ thuộc `USE_FAKE_MAG`, dự kiến 50 Hz), `battery` (`sensor_msgs/BatteryState`, `BATTERY_TIMER = 2000` ms, khoảng `0.5 Hz`).
  - Subscribe: `cmd_vel` (`geometry_msgs/Twist`).
  - Baudrate serial: `921600`, transport `serial` (`/dev/ttyACM0`, `-D ARDUINO_USB_CDC_ON_BOOT`).
- Tham chiếu chi tiết tại `.agents/context/firmware-hardware-context.md`.

## 2. Kiểm thử Firmware
- Đo và ghi nhận baseline trước khi sửa (build log, RAM/Flash usage, tần số đo thực tế từng topic, hành vi reconnect).
- Tuân thủ 4 cấp độ kiểm thử phần cứng: **A. Static analysis & build**, **B. Stationary hardware testing**, **C. Firmware upload & reset**, **D. Motion testing**.
- Mọi thay đổi thông số động học mecanum (CPR, đường kính bánh, khoảng cách bánh, dấu encoder/motor, PID) phải kiểm chứng toán học trước khi nạp.
