---
name: micro-ros-debugging
description: >-
  Quy trình chẩn đoán lỗi kết nối và vòng đời micro-ROS giữa ESP32-S3 và ROS 2 Jazzy Agent:
  XRCE-DDS, rmw_uros_ping_agent, tạo session, syncTime, rclc_executor, lỗi khởi tạo từng phần
  (RCCHECK/partial init), cleanup destroyEntities, reboot và reconnect.
  Kích hoạt khi người dùng mô tả: micro-ROS, XRCE-DDS, agent chỉ hiện hai dòng xanh, không có topic từ ESP32,
  ping agent thất bại, session không tạo được, mất kết nối, reconnect lỗi, syncTime sai, hoặc treo sau reboot.
  Yêu cầu mở đủ hai folder ws và ros2_ws.
---

# Skill: Micro-ROS Debugging (Xuyên 2 Repo: `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **BẮT BUỘC mở đủ 2 folder** `/home/thuytran/ws` (phía `micro_ros_agent` & `bringup.launch.py`) và `/home/thuytran/ros2_ws` (phía `firmware.ino` & `esp32s3_config.h`).
- **An toàn:** Không mở đồng thời serial monitor và `micro_ros_agent` trên cùng cổng `/dev/ttyACM0`. Không tự ý reset/flash mạch khi chưa được yêu cầu.

## 1. Đầu vào cần thu thập
- Log đầy đủ của `micro_ros_agent` (xác định đã tới bước mở cổng, nhận `create_client`, `create_session`, hay tạo publisher/subscriber chưa).
- Cổng thiết bị thực tế (`/dev/ttyACM0` hay `/dev/ttyUSB*`), baudrate (`921600`), `ROS_DOMAIN_ID` (mặc định `0`).
- Trạng thái LED trên ESP32-S3 (lưu ý `RCCHECK` trong `esp32s3_config.h` nháy LED 3 lần khi lỗi mà không trả `false`).

## 2. Bước kiểm tra chỉ đọc (Phân tầng lỗi)
1. **Tầng 1 — Vận chuyển & Cổng serial (`ws` + host/container):**
   - Đối chiếu `default_robot.launch.py`: `micro_ros_transport:=serial`, `base_serial_port:=/dev/ttyACM0`, `micro_ros_baudrate:=921600`.
   - Đối chiếu `esp32s3_config.h` (`BAUDRATE 921600`) và `platformio.ini` (`-D ARDUINO_USB_CDC_ON_BOOT`).
   - Kiểm tra có tiến trình nào khác đang giữ `/dev/ttyACM0` không (chỉ đọc bằng `fuser`/`lsof` khi debug thật).
2. **Tầng 2 — Ping & Session XRCE-DDS (`firmware.ino`):**
   - Kiểm tra state machine `WAITING_AGENT -> AGENT_AVAILABLE -> AGENT_CONNECTED -> AGENT_DISCONNECTED` trong `loop()` (`firmware.ino` dòng 276–308).
   - `rmw_uros_ping_agent(150, 2)` chạy mỗi 500 ms ở `WAITING_AGENT` và mỗi 400 ms ở `AGENT_CONNECTED` (trừ khi bật `USE_STAY_CONNECTED`).
   - **Dấu hiệu "chỉ hiện hai dòng xanh" trên Agent:** Thường có nghĩa Agent mới mở cổng thành công nhưng chưa hoàn tất bắt tay `create_client`/session hoặc firmware đang kẹt trước `WAITING_AGENT` (ví dụ treo `initIMU()` / I2C trong `setup()`, sai cổng/baudrate, hoặc cần kiểm chứng lại dependency/cache micro-ROS Jazzy khi build). Phải kiểm chứng bằng bằng chứng, không kết luận vội.
3. **Tầng 3 — Khởi tạo từng phần (`createEntities`) & Cleanup (`destroyEntities`):**
   - Đọc `createEntities()` (`firmware.ino` dòng 336–438) và macro `RCCHECK` (`esp32s3_config.h` dòng 287–295).
   - Cảnh giác: `RCCHECK` hiện tại không return `false` khi một lời gọi `rclc_*_init` thất bại, có thể dẫn tới `createEntities()` trả `true` dù publisher/timer/executor khởi tạo dở dang!
   - Kiểm tra `rclc_executor_init(&executor, &support.context, 2, &allocator)` (đủ handle cho 1 subscription + 1 timer) và `destroyEntities()` khi chuyển `AGENT_DISCONNECTED`.
4. **Tầng 4 — Đồng bộ thời gian (`syncTime`) & Reboot/Reconnect:**
   - Kiểm tra `syncTime()` ngay sau khi tạo entities: nếu `rmw_uros_sync_session` thất bại hoặc timestamp bằng 0 / lệch lớn, EKF ở `ws` sẽ bỏ qua hoặc trễ dữ liệu.
   - Kiểm tra chuỗi reboot ESP32-S3 khi Agent đang chạy và restart Agent khi ESP32-S3 đang chạy (đảm bảo `fullStop()` được gọi ở `AGENT_DISCONNECTED`).

## 3. Quy trình chẩn đoán & Xác minh (khi được phép chạy thử)
1. Tách biến: chạy riêng `micro_ros_agent` với `-v6` (verbose) ở chế độ đứng yên trước khi chạy full `bringup.launch.py`.
2. Kiểm tra lần lượt: cổng mở -> ping OK -> session created -> `ros2 node list` thấy `/esp32s3` -> `ros2 topic list` thấy `/odom/unfiltered`, `/imu/data` (hoặc `/imu/data_raw`), `/battery`, `/cmd_vel` -> `ros2 topic hz` (phân biệt chu kỳ cấu hình với tần số đo thực tế: `/odom/unfiltered` và `/imu/*` dự kiến ~50 Hz theo `control_timeout = 20` ms; `/battery` dự kiến ~0.5 Hz theo `BATTERY_TIMER = 2000` ms).
3. Kiểm tra timestamp header của `/odom/unfiltered` và `/imu/*` so với ROS clock hiện tại.

## 4. Xử lý thất bại & Rollback
- Nếu cần sửa firmware để thêm log chẩn đoán hoặc sửa `RCCHECK`/cleanup, tạo thay đổi tối thiểu, build riêng `esp32s3` và chỉ nạp khi người dùng xác nhận. Giữ nguyên binary rollback nếu kết nối xấu đi.

## 5. Đầu ra chuẩn
- Bảng phân tầng trạng thái (Cổng -> Ping -> Session -> Node -> Publishers -> Dữ liệu mới -> Time sync -> Reconnect) kèm nhãn `CONFIRMED`/`PROBABLE`/`UNVERIFIED`/`REJECTED` và log đã lọc bí mật.
