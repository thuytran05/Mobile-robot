---
trigger: always_on
description: Quy tắc an toàn phần cứng ESP32-S3 và chất lượng code firmware Linorobot2
---

# An toàn Phần cứng & Chất lượng Code Firmware (`ros2_ws`)

## 1. An toàn Phần cứng (Bắt buộc)
- **Phân biệt 4 cấp độ kiểm thử:**
  - **A. Static analysis và build** (phân tích mã nguồn, biên dịch — không tác động phần cứng).
  - **B. Stationary hardware testing** (kiểm thử phần cứng đứng yên — mặc định tối đa khi chưa có xác nhận thêm).
  - **C. Firmware upload và reset** (chỉ thực hiện khi người dùng yêu cầu & xác nhận).
  - **D. Motion testing** (chuyển động có giám sát — chỉ thực hiện khi người dùng yêu cầu & xác nhận).
- **Không coi việc nhận diện một Skill là quyền được tự động thực hiện thao tác phần cứng.** Không tự ý phát lệnh chuyển động, chạy calibration động cơ, chạy Nav2/teleop, cấp công suất động cơ, bỏ watchdog hoặc nạp firmware khi chưa được người dùng giao và xác nhận.
- **Điều kiện an toàn cho debug bringup (Cấp B — đứng yên):** Robot đứng yên, nguồn công suất động cơ được cô lập, giữ kết nối tín hiệu driver/encoder/IMU, ESP32-S3 dùng USB Native (`/dev/ttyACM0`), không phát lệnh chuyển động, không calibration động cơ, không chạy Nav2 hoặc teleop.
- Trước khi thực hiện Cấp C hoặc Cấp D:
  1. Xác minh đúng cổng thiết bị (`/dev/ttyACM0` cho USB Native ESP32-S3 hoặc cổng tương ứng).
  2. Đảm bảo robot đã kê bánh lên khỏi mặt đất (nếu có nguy cơ quay bánh), nguồn công suất và E-stop sẵn sàng.
  3. Đảm bảo đã có bản backup binary build local và cấu hình để rollback.
- **Tuyệt đối không chạy đồng thời serial monitor (`pio device monitor` / `minicom`) và `micro_ros_agent`** trên cùng cổng serial.
- **Bảo toàn thông số hiệu chỉnh đã xác nhận:** Trong `esp32s3_config.h`, biểu thức `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` là thông số hiệu chỉnh chính thức của robot (dù đang ở trạng thái Git chưa commit). **Tuyệt đối giữ nguyên giá trị `1020.25`**, không tự động khôi phục về `1000.0` theo GitHub cũ.

## 2. Chất lượng Code Firmware
- Kiểm tra đầy đủ return code (`RCL_RET_OK`, `RMW_RET_OK`) và tình trạng khởi tạo từng phần trong `createEntities()`; lưu ý `esp32s3_config.h` hiện ghi đè `RCCHECK` thành không chặn (`flashLED(3)`), phải kiểm chứng kỹ hành vi khi tạo entity thất bại từng phần.
- Đảm bảo `destroyEntities()` và `fullStop()` dọn sạch tài nguyên và dừng động cơ khi mất kết nối Agent (`AGENT_DISCONNECTED`).
- Không dùng `delay()` dài hoặc thao tác blocking trong `controlCallback` (50 Hz / 20 ms) hoặc `loop()`.
- Chú ý đồng bộ thời gian `syncTime()`, heap khả dụng trên ESP32-S3 và cấu hình watchdog (`WDT_TIMEOUT`).
- Không che lỗi bằng cách tăng delay tùy tiện hoặc tắt log/cảnh báo.
