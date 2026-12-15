# Ngữ cảnh Phần cứng & Firmware (`ros2_ws` / `Mobile-robot`)

> Tài liệu này tóm tắt ngữ cảnh thực tế đã xác minh từ mã nguồn trong `/home/thuytran/ros2_ws`. Tài liệu tổng thể hệ thống 2 repo (ROS 2, Nav2, Voice, Tracking, bản đồ) nằm tại `/home/thuytran/ws/.agents/context/`.

## 1. Định danh Repository
- **Thư mục local:** `/home/thuytran/ros2_ws`
- **GitHub remote:** `origin` -> `https://github.com/thuytran05/Mobile-robot.git` (nhánh `main`)
- **Đường dẫn firmware:** `src/linorobot2_hardware/firmware/`
- **Đường dẫn cấu hình:** `src/linorobot2_hardware/config/custom/esp32s3_config.h`

## 2. Cấu hình Build & Môi trường (CONFIRMED)
- **PlatformIO trên host Ubuntu 22.04:** `/home/thuytran/.platformio/penv/bin/pio` (PlatformIO Core `6.2.0`).
- **Môi trường đích trong `platformio.ini`:** `[env:esp32s3]`
  - `platform = espressif32`, `board = esp32-s3-devkitc-1`
  - `board_build.f_flash = 80000000L`, `board_build.flash_mode = qio`
  - `monitor_speed = 921600`, `monitor_port = /dev/ttyACM0`, `upload_port = /dev/ttyACM0`, `upload_protocol = esptool`
  - `build_flags`: `-I ../config`, `-D ARDUINO_USB_CDC_ON_BOOT`, `-D __PGMSPACE_H_`, `-D USE_ESP32S3_CONFIG`
- **ROS Distro mục tiêu (`CONFIRMED`):** Toàn bộ hệ thống robot (bao gồm cả micro-ROS firmware) sử dụng **ROS 2 Jazzy**. Host Ubuntu 22.04 có thể cài sẵn ROS 2 Humble nhưng Humble không phải distro mục tiêu; không mặc định firmware đang build bằng Humble. Khi có nhiệm vụ build/upload sau này, luôn xác minh `ROS_DISTRO=jazzy` cùng dependency và cache micro-ROS thực tế (không sửa `platformio.ini` trong phiên setup).

## 3. Thông số Phần cứng trong `esp32s3_config.h` (CONFIRMED)
- **Base:** `MECANUM` (4 bánh), driver `USE_GENERIC_2_IN_MOTOR_DRIVER` (L298N), `USE_SHORT_BRAKE`.
- **IMU:** `USE_GY85_IMU` qua I2C `SDA_PIN = 8`, `SCL_PIN = 9`, `Wire.setClock(400000)`.
- **Động học & Encoder:**
  - `WHEEL_DIAMETER = 0.097` m, `LR_WHEELS_DISTANCE = 0.205` m, `FR_WHEELS_DISTANCE = 0.178` m.
  - `MOTOR_MAX_RPM = 150`, `MAX_RPM_RATIO = 0.85`, `PWM_BITS = 8`, `PWM_FREQUENCY = 20000`.
  - `COUNTS_PER_REV`: M1=`1240`, M2=`1240`, M3=`1442`, M4=`1559`.
  - Encoder pins: M1(`5,4`), M2(`7,6`), M3(`40,1`), M4(`39,47`).
  - Motor pins (PWM/INA/INB): M1(`10/12/11`), M2(`13/14/15`), M3(`21/42/41`), M4(`18/16/17`).
- **Thông số hiệu chỉnh chính thức đã được người dùng xác nhận (`CONFIRMED`):**
  - `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` tại `esp32s3_config.h:273` (`BATTERY_PIN = 2`).
  - **Lưu ý phân biệt trạng thái:** Đây là thông số chính thức của robot (giữ nguyên toàn bộ biểu thức với hệ số `1020.25`, **không** khôi phục về `1000.0` theo GitHub cũ), hiện chỉ đang ở trạng thái Git chưa commit.
- **Giao tiếp micro-ROS & Timing (`firmware.ino`):**
  - `NODE_NAME = "esp32s3"`, `BAUDRATE = 921600`.
  - **Timer điều khiển:** `firmware.ino:79` có `#define CONTROL_TIMER 20`, nhưng timer thực tế được khởi tạo tại `firmware.ino:415-419` qua `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)`.
  - **Phân biệt chu kỳ cấu hình vs tần số đo thực tế (không áp dụng 50 Hz cho mọi topic):**
    - `odom/unfiltered`: dự kiến 50 Hz (theo `control_timeout = 20` ms).
    - `imu/data` (nếu `USE_FAKE_MAG`) hoặc `imu/data_raw` + `imu/mag`: dự kiến 50 Hz (theo `control_timeout = 20` ms).
    - `battery`: `BATTERY_TIMER = 2000` ms, khoảng `0.5 Hz`.
  - Subscribe: `cmd_vel`.

## 4. Điểm cần lưu ý khi điều tra (UNVERIFIED — chưa kết luận lỗi)
- `esp32s3_config.h` đang ghi đè `RCCHECK` thành `flashLED(3)` không chặn/không return `false` (`#ifndef USE_SYSLOG`).
- `WDT_TIMEOUT` hiện đang bị comment trong `esp32s3_config.h`.
- Cần đối chiếu thực tế cờ `USE_FAKE_MAG` và tham số `madgwick` trong `ws/src/linorobot2/linorobot2_bringup/launch/bringup.launch.py` với `ekf.yaml` (`imu0: imu/data`) khi debug bringup.
