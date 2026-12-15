---
trigger: always_on
description: Quy tắc Git bắt buộc và an toàn cho repository Mobile-robot (/home/thuytran/ros2_ws)
---

# Quy tắc Git — Repository `Mobile-robot` (`/home/thuytran/ros2_ws`)

- **Đường dẫn gốc:** `/home/thuytran/ros2_ws`
- **Remote hợp lệ:** `origin` -> `https://github.com/thuytran05/Mobile-robot.git` (hoặc SSH tương ứng cùng chủ sở hữu/tên repo). Không tự đổi remote, không đổi tên folder local hay repo GitHub.
- **Nhánh mặc định:** `main`. Luôn chạy lệnh Git bằng `git -C /home/thuytran/ros2_ws ...`.

## Trước khi commit hoặc push
1. Kiểm tra `rev-parse --show-toplevel`, `status --short --branch`, `branch -vv`, `remote get-url --all <remote>`, `remote get-url --push --all <remote>` và các cấu hình override (`branch.*.pushRemote`, `remote.pushDefault`, `remote.*.push`, `mirror`, `insteadOf`). Chỉ tiếp tục khi xác nhận **đúng một đích push khớp**.
2. Kiểm tra `git diff` và xác minh build/test tương ứng với phạm vi thay đổi của riêng `ros2_ws`.
3. Không bao giờ in token, URL có credentials, email cá nhân hoặc nội dung khóa bí mật.

## Stage và Commit
- Chỉ stage đúng đường dẫn hoặc hunk thuộc nhiệm vụ bằng `git add <path>` hoặc `git add -p`. **Cấm dùng `git add .` hoặc `git add -A`.**
- Bảo toàn tuyệt đối phần đã staged sẵn và các thay đổi chưa commit của người dùng (ví dụ chỉnh sửa đang có trong `esp32s3_config.h` hay file untracked của người dùng); không gộp vào commit khác. Nếu không tách sạch được, dừng phần commit và báo rõ.
- Không đưa secret (`wifi_config.h`, `.env*`), `build/`, `install/`, `log/`, `.pio/`, binary (`.bin`, `.elf`, `.map`), log thô hay `.zip` vào Git.
- Cho phép version-control `.agents/` của riêng `ros2_ws` khi người dùng yêu cầu đẩy phần setup; không tự thêm `.agents/` vào `.gitignore`.
- Không dùng `git reset --hard` hoặc `git clean -fd`.

## Push
- Chỉ push khi người dùng **yêu cầu push rõ ràng**.
- Tạo commit độc lập cho `ros2_ws`; không sửa repo `ws` nếu nhiệm vụ chỉ thuộc `ros2_ws`.
- Push đúng nhánh đã xác minh bằng refspec cụ thể: `git -C /home/thuytran/ros2_ws push <remote> HEAD:refs/heads/<nhánh>`.
- **Cấm dùng** `--force`, `--mirror`, `--all`, `--tags`, hoặc `--no-verify` khi push thật.
- Kiểm tra SHA remote sau push và báo rõ repo, nhánh, SHA, trạng thái từng bên. Nếu một bên lỗi khi đẩy hai repo, không tự hoàn tác lịch sử bên đã thành công.
