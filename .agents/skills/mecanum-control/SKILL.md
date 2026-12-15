---
name: mecanum-control
description: >-
  Quy trình kiểm tra toán học và hiệu chỉnh điều khiển bánh mecanum 4 bánh trên firmware Linorobot2 ESP32-S3:
  vx, vy, wz, ma trận động học thuận/nghịch, quy ước dấu motor và encoder, CPR từng bánh, RPM, PID và giới hạn PWM.
  Kích hoạt khi người dùng nhắc tới: mecanum, đi ngang, strafe, xoay tại chỗ, lệch hướng, ngược chiều bánh,
  vx, vy, wz, kinematics, CPR, encoder, RPM, PID, PWM, WHEEL_DIAMETER, LR_WHEELS_DISTANCE, FR_WHEELS_DISTANCE.
  Chuyên biệt cho ros2_ws (mở thêm ws khi đối chiếu cmd_vel hoặc EKF).
---

# Skill: Mecanum Control (`ros2_ws` / `Mobile-robot`)

- **Phạm vi workspace:** Chuyên biệt cho `/home/thuytran/ros2_ws` (`Mobile-robot`). Mở thêm `/home/thuytran/ws` khi cần đối chiếu `/cmd_vel`, `odom/unfiltered` và `ekf.yaml`.
- **Nguyên tắc vàng:** **Kiểm tra toán học và quy ước dấu trên giấy/code TRƯỚC**, chỉ kiểm thử chuyển động khi người dùng yêu cầu và robot đã kê bánh an toàn.

## 1. Thông số hiện có (nguồn: `esp32s3_config.h`)
- Kiểu base: `#define LINO_BASE MECANUM`, driver `#define USE_GENERIC_2_IN_MOTOR_DRIVER` (L298N), `#define USE_SHORT_BRAKE`.
- Bố trí bánh (`FRONT` ở trên): `MOTOR1` (trước-trái), `MOTOR2` (trước-phải), `MOTOR3` (sau-trái), `MOTOR4` (sau-phải).
- Hình học & công suất:
  - `WHEEL_DIAMETER = 0.097` m, `LR_WHEELS_DISTANCE = 0.205` m, `FR_WHEELS_DISTANCE = 0.178` m.
  - `MOTOR_MAX_RPM = 150`, `MAX_RPM_RATIO = 0.85`, `PWM_BITS = 8` (`PWM_MAX = 255`), `PWM_FREQUENCY = 20000` Hz.
  - `COUNTS_PER_REV1 = 1240`, `COUNTS_PER_REV2 = 1240`, `COUNTS_PER_REV3 = 1442`, `COUNTS_PER_REV4 = 1559`.
  - Chiều đảo: `MOTOR*_ENCODER_INV` (`false, true, false, false`), `MOTOR*_INV` (`false, true, true, false`).
  - PID: M1/M2/M4 `Kp=4.0, Ki=0.5, Kd=0.01`; M3 `Kp=3.85, Ki=0.5, Kd=0.01`.

## 2. Bước kiểm tra chỉ đọc & Kiểm chứng toán học
1. Đọc `firmware/lib/kinematics/kinematics.cpp` (và `.h`), `firmware/lib/pid/pid.cpp`, `firmware/lib/motor/`, `firmware/src/firmware.ino` (`moveBase()`).
2. Xác minh **ma trận động học nghịch** (từ $(v_x, v_y, \omega_z)$ sang $\text{RPM}_{1..4}$) và **ma trận động học thuận** (từ $\text{RPM}_{1..4}$ sang $(v_x, v_y, \omega_z)$) theo hệ trục ROS REP-103 (`+x` tiến, `+y` sang trái, `+z` quay ngược chiều kim đồng hồ):
   - Tiến (`vx > 0, vy = 0, wz = 0`): cả 4 bánh quay tiến (`+ + + +`).
   - Sang trái (`vx = 0, vy > 0, wz = 0`): đối chiếu cấu hình con lăn X-pattern thực tế trên robot với dấu công thức trong `kinematics.cpp`.
   - Quay trái (`vx = 0, vy = 0, wz > 0`): bánh trái lùi, bánh phải tiến (`- + - +`).
   - Kiểm tra hệ số cánh tay đòn $L_x + L_y = (\text{FR\_WHEELS\_DISTANCE} + \text{LR\_WHEELS\_DISTANCE})/2$ có khớp thực tế trong `kinematics.cpp` không (chú ý Linorobot2 có bản chỉ dùng `LR_WHEELS_DISTANCE`!).
3. Kiểm tra quy ước dấu từng bánh:
   - Với từng bánh $i \in \{1..4\}$, chiều quay dương của lệnh motor (`MOTORi_INV`) phải làm encoder bánh đó tăng dương (`MOTORi_ENCODER_INV`).
4. Kiểm tra giới hạn RPM và PWM:
   - Kiểm tra saturation khi kết hợp $v_x + v_y + \omega_z$ vượt `MAX_RPM_ALLOWED`, kiểm tra anti-windup của PID (`Ki`) và deadzone của L298N ở tốc độ thấp.

## 3. Quy trình kiểm thử phân cấp (chỉ khi người dùng yêu cầu)
1. **Bước 1 — Kê bánh lên không trung (bắt buộc):** Kiểm tra từng bánh quay đúng chiều dương và encoder đếm đúng chiều dương; đo CPR thực tế khi quay đúng 1 vòng tay.
2. **Bước 2 — Test từng trục độc lập:** `vx` nhỏ -> `wz` nhỏ -> `vy` nhỏ; đối chiếu `/odom/unfiltered` với chuyển động thực tế.
3. **Bước 3 — Hạ bánh chạy quãng ngắn có giám sát:** Đo sai số quãng đường 1 m và góc quay 90°/360° trước khi tinh chỉnh PID hoặc `WHEEL_DIAMETER` / `LR_WHEELS_DISTANCE`.

## 4. Xử lý thất bại & Rollback
- Nếu bánh quay ngược, giật mạnh hoặc chạy không dừng: ngắt lệnh `/cmd_vel`, cắt nguồn động cơ ngay, ghi lại dấu của 4 bánh và log `/odom/unfiltered`.
- Chỉ đổi **một biến mỗi lần** (dấu -> CPR -> hình học -> PID) và giữ diff sạch để hoàn tác ngay nếu sai lệch tăng.

## 5. Đầu ra chuẩn
- Bảng đối chiếu công thức lý thuyết vs code thực tế (`kinematics.cpp` + `esp32s3_config.h`), bảng dấu 4 bánh, kết quả đo trước/sau và nhãn `CONFIRMED`/`PROBABLE`/`UNVERIFIED`.
