---
trigger: always_on
description: Nguyên tắc làm việc, ngữ cảnh firmware ESP32-S3 và kỷ luật bằng chứng cho Mobile-robot (ros2_ws)
---

# Quy tắc Cốt lõi, Ngữ cảnh và Bằng chứng (`ros2_ws` / `Mobile-robot`)

## 1. Cách làm việc
- Giao tiếp bằng tiếng Việt tự nhiên, ngắn gọn, rõ bằng chứng.
- Chủ động kiểm tra code và cấu hình thực tế trước khi đề xuất sửa; ưu tiên sửa tối thiểu, đúng phạm vi yêu cầu.
- Hỏi xác nhận trước mọi thao tác vật lý trên mạch/robot (cắm/rút USB, nạp firmware, reset nguồn, chạy động cơ, hiệu chỉnh phần cứng) hoặc khi thiếu căn cứ kỹ thuật.

## 2. Ngữ cảnh Repository `Mobile-robot` (thư mục local `/home/thuytran/ros2_ws`)
- Thư mục local `/home/thuytran/ros2_ws` ánh xạ tới GitHub `https://github.com/thuytran05/Mobile-robot.git` (nhánh `main`). Không đổi tên folder local, không đổi tên repo GitHub, không đổi remote.
- Chứa firmware Linorobot2 Hardware cho mạch **ESP32-S3 N16R8** tại:
  - Firmware: `src/linorobot2_hardware/firmware/` (`src/firmware.ino`, `platformio.ini`).
  - Cấu hình phần cứng: `src/linorobot2_hardware/config/custom/esp32s3_config.h`.
- Phân biệt rõ **phần tùy chỉnh của Đồ án II** (`esp32s3_config.h`, pinout L298N/encoder/I2C, CPR từng bánh, thông số mecanum, PID) với **mã nguồn nền Linorobot2 Hardware và micro-ROS**.
- Môi trường build PlatformIO nằm trên Ubuntu host: `/home/thuytran/.platformio/penv/bin/pio` (PlatformIO Core 6.2.0).
- **ROS Distro mục tiêu thống nhất:** Toàn bộ hệ thống robot (bao gồm cả micro-ROS firmware) sử dụng **ROS 2 Jazzy**. Ubuntu host có thể có ROS 2 Humble cài sẵn nhưng Humble không phải distro mục tiêu; không mặc định firmware đang build bằng Humble và không ghi nhận distro mismatch là lỗi đã xác nhận. Khi có nhiệm vụ build/upload sau này, luôn xác minh `ROS_DISTRO=jazzy` cùng dependency và cache micro-ROS thực tế.

## 3. Kỷ luật Bằng chứng
- Mọi kết luận kỹ thuật phải gắn nhãn rõ:
  - `CONFIRMED`: xác minh trực tiếp bằng file/dòng code, lệnh chạy hoặc log thật.
  - `PROBABLE`: có dấu hiệu mạnh nhưng chưa loại trừ hết nguyên nhân khác.
  - `UNVERIFIED`: chưa kiểm chứng trong phiên hiện tại.
  - `REJECTED`: đã có bằng chứng bác bỏ.
- Trạng thái kiểm thử dùng đúng 5 nhãn: `PASS`, `FAIL`, `PARTIAL`, `BLOCKED`, `NOT TESTED`.
- Luôn phân biệt **binary build local** (`.pio/build/esp32s3/firmware.bin`) với **binary thực tế đang chạy trên flash ESP32-S3**. Không bịa số liệu hoặc kết quả đo.
