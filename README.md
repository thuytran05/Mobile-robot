# Cập nhật Firmware Linorobot2 – ESP32-S3

Tài liệu này tóm tắt các thay đổi của firmware ESP32-S3 hiện tại so với phiên bản trước đợt sửa lỗi bringup (`e3cd638`), dành cho thành viên đang trực tiếp vận hành robot.

> README gốc của Linorobot2 Hardware vẫn được giữ nguyên trong `src/linorobot2_hardware/`.

---

## 1. Tổng quan bản cập nhật

Bản cập nhật tập trung vào độ ổn định kết nối micro-ROS, an toàn dừng động cơ và trực quan hóa trạng thái ngay trên mạch:

- Khắc phục tình trạng bringup treo ở 2 dòng log mở cổng của micro-ROS Agent.
- Giảm đáng kể tình trạng phải nhấn nút RESET trên ESP32-S3 hoặc rút/cắm lại cáp USB.
- Cải thiện khả năng tự động kết nối lại (reconnect) khi dừng và chạy lại Agent/bringup.
- Cải thiện cơ chế dừng an toàn khi hết hạn lệnh điều khiển, nhận lệnh dừng `(0, 0, 0)` hoặc mất kết nối.
- Nâng cao độ ổn định tần số dữ liệu IMU/odometry khi vận hành liên tục.
- Bổ sung LED RGB tích hợp trên mạch để quan sát nhanh trạng thái hoạt động của robot.

---

## 2. So sánh firmware cũ và firmware mới

Mốc đối chiếu firmware cũ là commit [`e3cd638`](https://github.com/thuytran05/Mobile-robot/commit/e3cd63866ebe0b1a8e6838d1cfcb5000f8e6839f).

| Hạng mục | Firmware cũ (`e3cd638`) | Firmware mới |
| :--- | :--- | :--- |
| **Khởi tạo micro-ROS** | `createEntities()` luôn trả về thành công dù có bước khởi tạo lỗi | Kiểm tra từng bước khởi tạo; chỉ chuyển sang trạng thái kết nối khi đủ entity và đồng bộ thời gian |
| **Xử lý lỗi `RCCHECK`** | Không thoát khi lỗi; gọi `flashLED(3)` gây **chặn ~1,9 giây** mỗi lần lỗi | Bỏ chặn `flashLED(3)`, trả lỗi ngay để dọn dẹp và thử kết nối lại |
| **Quản lý & giải phóng entity** | Gọi giải phóng lên mọi entity kể cả phần chưa khởi tạo | Theo dõi trạng thái từng entity, zero-init trước khi tạo và giải phóng đúng thứ tự ngược |
| **Tự động kết nối lại Agent** | Dễ treo sau vài lần dừng/chạy lại bringup, phải nhấn RESET hoặc rút USB | Tự phát hiện mất kết nối, dọn session sạch và tự reconnect có backoff (`250 ms` → `2000 ms`) |
| **Đồng bộ thời gian** | Không kiểm tra kết quả đồng bộ; không đồng bộ lại khi reconnect | Thử đồng bộ tối đa 3 lần mỗi phiên kết nối; kiểm tra `clock_settime()` và `clock_gettime()`, chặn phát bản tin nếu timestamp lỗi |
| **Khởi tạo & hiệu chuẩn IMU** | Lỗi IMU lúc boot gây kẹt vĩnh viễn trong `while(1)` và in log lên cổng USB | Thử lại có giới hạn lúc boot, không kẹt vĩnh viễn, giữ phanh an toàn và tự thử khởi tạo lại định kỳ; reset bias gyro trước khi hiệu chuẩn lại |
| **Xử lý lỗi publish & executor** | Bỏ qua lỗi từ `rclc_executor_spin_some()` và `rcl_publish()` | Tách timeout chờ bình thường (`RCL_RET_TIMEOUT`) khỏi lỗi thật; tự phanh và tái kết nối khi executor hoặc đường gửi dữ liệu hỏng kéo dài |
| **Giám sát vòng điều khiển** | Không phát hiện trường hợp `controlCallback` ngừng chạy khi ping vẫn OK | Giám sát thời điểm `controlCallback` chạy gần nhất (ngưỡng `1000 ms`) để tự phục hồi kết nối |
| **Watchdog lệnh vận tốc 200 ms** | Chỉ kiểm tra bên trong `moveBase()` | Kiểm tra cả trong `loop()` trước và sau các bước giao tiếp (nhưng không bảo đảm cứng 200 ms nếu lời gọi blocking treo lâu hơn) |
| **Xử lý khi mất kết nối** | Phanh động cơ nhưng chưa xóa trạng thái tích phân PID | Gọi `fullStop()`: tắt cho phép chuyển động, xóa lệnh vận tốc, reset PID và phanh cả 4 bánh |
| **Xử lý lệnh `cmd_vel` bằng `(0, 0, 0)`** | Vẫn đưa qua `PID::compute()`, thành phần tích phân cũ có thể tiếp tục đẩy bánh khi xe đang trôi | Gọi `fullStop()`, reset tích phân PID và phanh dứt khoát |
| **Reset tích phân PID khi dừng** | Chỉ reset khi đồng thời `setpoint == 0` và `error == 0` | Chủ động gọi `PID::reset()` mỗi khi vào trạng thái dừng an toàn |
| **Chống chạy lại lệnh cũ sau reconnect** | Có nguy cơ giữ trạng thái lệnh/thời gian cũ | Khóa chuyển động và xóa sạch lệnh cũ khi kết nối lại; chỉ chạy khi có lệnh `/cmd_vel` mới hợp lệ |
| **Duy trì odometry khi robot dừng** | Cập nhật qua `moveBase()` | Vẫn đọc encoder, cập nhật odometry và phát dữ liệu bình thường khi đang phanh đứng yên |
| **LED báo trạng thái** | LED đơn sắc nháy theo từng gói `/cmd_vel` | LED RGB tích hợp hiển thị 8 trạng thái rõ ràng, không gây blocking và không nháy loạn theo từng gói lệnh |

---

## 3. Ý nghĩa màu LED RGB

| Màu LED | Hiệu ứng | Ý nghĩa |
| :--- | :--- | :--- |
| ⚪ **Trắng** | Sáng liên tục | Đang khởi động và hiệu chuẩn IMU (~2 giây). |
| 🔵 **Xanh dương** | Nhấp nháy chậm (`500 ms` sáng / `500 ms` tắt) | Đã khởi động xong, đang chờ kết nối micro-ROS Agent lần đầu. |
| 🟡 **Vàng** | Nhấp nháy nhanh (`150 ms` sáng / `150 ms` tắt) | Đang thiết lập session, tạo entity và đồng bộ thời gian. |
| 🟢 **Xanh lá** | Sáng liên tục | Kết nối micro-ROS thành công, sẵn sàng nhận lệnh (đang đứng yên). |
| 🩵 **Cyan** | Sáng liên tục | Đang nhận lệnh chuyển động `/cmd_vel` khác `0` còn hiệu lực (chỉ phản ánh trạng thái lệnh, không khẳng định bánh xe đang quay). |
| 🟠 **Cam** | Nhấp nháy chậm (`500 ms` sáng / `500 ms` tắt) | Đã từng kết nối nhưng bị mất Agent (ví dụ sau `Ctrl+C`), đang chờ tự reconnect. |
| 🔴 **Đỏ** | Nhấp nháy nhanh (`150 ms` sáng / `150 ms` tắt) | Lỗi khởi tạo cảm biến bắt buộc (IMU); robot giữ phanh an toàn và tự thử lại mỗi giây. |
| 🟣 **Tím** | Nhấp nháy nhanh (`150 ms` sáng / `150 ms` tắt) | Lỗi tạo entity micro-ROS hoặc đồng bộ thời gian (hiển thị ngắn `1,5 giây` rồi tự chuyển về chờ reconnect). |

**Trình tự hoạt động bình thường:**

`Cấp nguồn` → ⚪ Trắng → 🔵 Xanh dương → `Chạy bringup` → 🟡 Vàng → 🟢 Xanh lá → `Điều khiển robot` → 🩵 Cyan → `Dừng robot` → 🟢 Xanh lá → `Ctrl+C bringup` → 🟠 Cam.

> **Lưu ý:** LED 🟢 Xanh lá chỉ xác nhận kết nối micro-ROS giữa ESP32-S3 và Agent đang hoạt động, **không** xác nhận toàn bộ hệ thống Nav2, EKF hay các cảm biến khác trên laptop đã sẵn sàng.

---

## 4. Người đang sử dụng robot cần thay đổi gì?

Đây là bản cập nhật **hoàn toàn phía firmware ESP32-S3**. Người vận hành robot **không cần thay đổi gì ở phía ROS 2 hay laptop**:

- Không thay đổi cách chạy bringup.
- Không thay đổi `bringup.launch.py` hoặc `ekf.yaml`.
- Không thay đổi tên ROS topic (`/cmd_vel`, `/odom/unfiltered`, `/imu/data`, `/odom`, `/battery`).
- Không thay đổi baudrate (`921600`) hay cổng USB Native (`/dev/ttyACM0`).
- Không cần cập nhật Docker, không cần build lại ROS workspace và không cần nạp lại firmware khi đổi laptop.

Tiếp tục chạy bringup như trước:

```bash
ros2 launch linorobot2_bringup bringup.launch.py
```

> **Khuyến nghị khi vận hành:** Nếu dừng bringup (`Ctrl+C`) rồi chạy lại, hãy ưu tiên chờ vài giây (LED chuyển từ 🟠 Cam sang 🟡 Vàng → 🟢 Xanh lá) để firmware tự kết nối lại thay vì nhấn RESET ESP32 hoặc rút cáp USB ngay lập tức.

---

## 5. Lịch sử phiên bản & Kết quả kiểm thử đứng yên

| Phiên bản / Mốc | Mô tả | Liên kết |
| :--- | :--- | :--- |
| **`e3cd638`** | Firmware trước đợt sửa lỗi bringup | [commit `e3cd638`](https://github.com/thuytran05/Mobile-robot/commit/e3cd63866ebe0b1a8e6838d1cfcb5000f8e6839f) |
| **`862fda5`** | Cải thiện khởi tạo entity, đồng bộ thời gian và reconnect micro-ROS | [commit `862fda5`](https://github.com/thuytran05/Mobile-robot/commit/862fda5e0866d5cae88addeab28fa0eef52f9e22) |
| **`firmware-v2.1`** | Bổ sung watchdog lệnh, giám sát `controlCallback`, xử lý `PID::reset()` và dừng `(0, 0, 0)` | [tag `firmware-v2.1`](https://github.com/thuytran05/Mobile-robot/releases/tag/firmware-v2.1) / [commit `f3bd780`](https://github.com/thuytran05/Mobile-robot/commit/f3bd780202996f8397c3e9bf6e9909a5e3f6ee5d) |
| **`firmware-v2.2`** | Bổ sung LED RGB tích hợp hiển thị 8 trạng thái hoạt động (GPIO 48, độ sáng 12%) | [tag `firmware-v2.2`](https://github.com/thuytran05/Mobile-robot/releases/tag/firmware-v2.2) |

### Tóm tắt kết quả kiểm thử đứng yên (cô lập động cơ, không `/cmd_vel`)

| Chỉ tiêu | Trước sửa (`e3cd638`) | Firmware `V2.1` (`f3bd780`) | Firmware `V2.2` (RGB) |
| :--- | :--- | :--- | :--- |
| **Bringup lặp lại (không reset ESP32)** | 4/5 (treo ở lần 5) | **10/10** | **5/5** |
| **Agent reconnect (không reset ESP32)** | 0/5 (chỉ 2 dòng xanh) | **5/5** | **5/5** |
| **Chạy liên tục — `/imu/data` & `/odom/unfiltered`** | `46,28 Hz` (120s) | **`47,41 Hz`** (300s) | **`47,40 Hz`** (120s) |
| **Chạy liên tục — `/odom` (EKF)** | `48,68 Hz` (120s) | **`48,79 Hz`** (300s) | **`49,17 Hz`** (120s) |
| **Lỗi EKF lúc chạy liên tục** | 0 (120s) | **0** (300s; 1 cảnh báo startup ở 1/10 lượt) | **0** (5x + 120s) |
| **Kiểm thử chuyển động có tải** | — | *Chưa thực hiện trong đợt này* | *Chưa thực hiện trong đợt này* |
