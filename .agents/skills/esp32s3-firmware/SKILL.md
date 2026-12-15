---
name: esp32s3-firmware
description: >-
  Quy trình phân tích, cấu hình, biên dịch, xác minh và rollback firmware Linorobot2 trên ESP32-S3 N16R8
  (PlatformIO, platformio.ini, build flags, GPIO, I2C, USB Native CDC, UART, timer, heap, watchdog).
  Kích hoạt khi người dùng nhắc tới: firmware, ESP32-S3, N16R8, PlatformIO, pio, platformio.ini,
  esp32s3_config.h, build flags, GPIO, I2C, SDA/SCL, USB Native, ttyACM0, watchdog, heap, nạp/flash hoặc
  review firmware trong Mobile-robot (ros2_ws). Không tự động build hay flash nếu người dùng chưa yêu cầu.
---

# Skill: ESP32-S3 Firmware (`ros2_ws` / `Mobile-robot`)

- **Phạm vi workspace:** Chuyên biệt cho `/home/thuytran/ros2_ws` (`Mobile-robot`). Mở thêm `/home/thuytran/ws` nếu thay đổi ảnh hưởng topic/frame/baudrate giao tiếp với ROS 2.
- **Lưu ý an toàn:** Không tự ý chạy `pio run`, `pio run -t upload` hay mở `pio device monitor` chỉ vì nhận diện được chủ đề. Mọi thao tác flash hoặc đọc serial chỉ thực hiện khi người dùng yêu cầu rõ và đã qua checklist an toàn.

## 1. Đầu vào cần xác định
- Mục tiêu cụ thể (đọc/review code, kiểm tra build flag, sửa pinout/I2C/watchdog, build kiểm chứng, hay nạp/rollback).
- File trọng tâm:
  - `src/linorobot2_hardware/firmware/platformio.ini` (môi trường `[env:esp32s3]`).
  - `src/linorobot2_hardware/firmware/src/firmware.ino`.
  - `src/linorobot2_hardware/config/custom/esp32s3_config.h`.
- Đường dẫn PlatformIO trên host: `/home/thuytran/.platformio/penv/bin/pio` (Core 6.2.0).

## 2. Bước kiểm tra chỉ đọc (trước khi sửa hoặc build)
1. Kiểm tra cấu hình `[env:esp32s3]` trong `platformio.ini`:
   - `board = esp32-s3-devkitc-1`, `board_build.f_flash = 80000000L`, `board_build.flash_mode = qio`, `monitor_speed = 921600`, `upload_port = /dev/ttyACM0`.
   - `build_flags`: `-I ../config`, `-D ARDUINO_USB_CDC_ON_BOOT`, `-D __PGMSPACE_H_`, `-D USE_ESP32S3_CONFIG`.
   - **ROS Distro mục tiêu (`ROS 2 Jazzy`):** Toàn bộ hệ thống (kể cả micro-ROS firmware) dùng **ROS 2 Jazzy**. Ubuntu host có thể cài sẵn ROS 2 Humble nhưng Humble không phải distro mục tiêu; không mặc định firmware đang build bằng Humble. Vì `[env]` trong `platformio.ini` dùng `board_microros_distro = ${sysenv.ROS_DISTRO}`, khi build/upload sau này phải xác minh rõ `ROS_DISTRO=jazzy`, đồng thời kiểm tra dependency và cache micro-ROS thực tế (`.pio/libdeps/esp32s3/`).
2. Kiểm tra xung đột phần cứng trong `esp32s3_config.h`:
   - **GPIO & Strapping pins (ESP32-S3):** Đối chiếu toàn bộ chân encoder (`5, 4, 7, 6, 40, 1, 39, 47`), L298N (`10, 12, 11, 13, 14, 15, 21, 42, 41, 18, 16, 17`), I2C (`SDA=8, SCL=9`), `BATTERY_PIN=2`, `LIDAR_RXD=2` (chú ý trùng chân 2 nếu bật LiDAR UART).
   - **I2C:** `Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);` với `USE_GY85_IMU`. Kiểm tra khả năng treo bus I2C và tốc độ 400 kHz trên dây dài.
   - **USB Native vs UART:** `-D ARDUINO_USB_CDC_ON_BOOT` dùng USB CDC (`/dev/ttyACM0`) cho micro-ROS serial (`BAUDRATE 921600`). Không bật debug print chồng lấn lên `Serial` đang chạy XRCE-DDS.
   - **Timer, Heap, Watchdog:** `firmware.ino` có `#define CONTROL_TIMER 20`, nhưng timer điều khiển thực tế được khởi tạo bằng `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)` (dự kiến 50 Hz cho `/odom/unfiltered` và `/imu/*`, còn `/battery` dùng `BATTERY_TIMER = 2000` ms ~ `0.5 Hz`). Phân biệt chu kỳ cấu hình với tần số đo thực tế. Kiểm tra `WDT_TIMEOUT` (hiện đang comment trong `esp32s3_config.h`) và heap/stack khi khởi tạo micro-ROS entities.
   - **Thông số hiệu chỉnh chính thức cần bảo toàn:** `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` trong `esp32s3_config.h` đã được người dùng xác nhận là thông số chính thức (dù đang ở trạng thái Git chưa commit). **Giữ nguyên `1020.25`**, không tự động khôi phục về `1000.0`.

## 3. Quy trình thao tác (khi được yêu cầu)
1. **Sao lưu trước thay đổi:** Ghi nhận SHA hiện tại, `git diff`, và bản copy `firmware.bin` / `platformio.ini` / `esp32s3_config.h` (hoặc đối chiếu bản backup mới nhất trong `~/robot_backups/`).
2. **Sửa tối thiểu:** Chỉ sửa đúng dòng/hàm liên quan, giữ nguyên cấu trúc Linorobot2.
3. **Biên dịch kiểm chứng (Cấp A — chỉ khi được yêu cầu build):**
   - Xác minh `ROS_DISTRO=jazzy`, kiểm tra dependency và cache micro-ROS thực tế trước khi chạy:
     `ROS_DISTRO=jazzy /home/thuytran/.platformio/penv/bin/pio run -d /home/thuytran/ros2_ws/src/linorobot2_hardware/firmware -e esp32s3`
   - Ghi nhận RAM usage, Flash usage, cảnh báo compiler.
4. **Nạp firmware (Cấp C — CHỈ khi người dùng yêu cầu và xác nhận an toàn):**
   - Đóng hoàn toàn `micro_ros_agent` và serial monitor.
   - Xác minh cổng `/dev/ttyACM0`, robot kê bánh an toàn.
   - Nạp bằng `pio run -d ... -e esp32s3 -t upload --upload-port /dev/ttyACM0`.

## 4. Xử lý thất bại & Rollback
- Nếu build lỗi: giữ nguyên binary cũ, không xóa `.pio/build/esp32s3/` khi chưa có bản backup.
- Nếu firmware mới lỗi sau khi nạp: dừng thử nghiệm, thu log, hoàn tác thay đổi mã nguồn có chọn lọc (không `git reset --hard`) và nạp lại binary rollback đã xác minh từ `~/robot_backups/<timestamp>/firmware_rollback/esp32s3/` (phân biệt rõ binary build local với flash thực tế trước đó).

## 5. Xác minh & Đầu ra chuẩn
- Báo cáo rõ: file/dòng đã kiểm tra hoặc sửa, kết quả build (`PASS`/`FAIL`/`NOT TESTED`), RAM/Flash usage (nếu có build), mức độ bằng chứng (`CONFIRMED`/`PROBABLE`/`UNVERIFIED`), giới hạn và cách rollback.
