# AMR-SCARA-Warehouse — Autonomous Warehouse Robot

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green.svg)

Hệ thống Robot kho hàng tự hành **ROS 2 Humble** hỗ trợ cả **Mô phỏng Gazebo** và **Robot thật** (Mecanum + cánh tay SCARA 2 tầng + căn chỉnh ArUco + điều hướng Nav2 A\*/MPPI + Web Dashboard `http://127.0.0.1:8000`). Mã nguồn không gán cứng đường dẫn người dùng — cài đặt và chạy ngay trên bất kỳ máy Ubuntu 22.04 nào.

```mermaid
flowchart LR
    subgraph Laptop["Laptop / PC (Ubuntu 22.04)"]
        Web["Web Dashboard :8000"] --> Nav2["Nav2 (AMCL + A* + MPPI)"]
        Nav2 --> Aruco["ArUco Detector & Align"]
    end
    subgraph Pi4["Raspberry Pi 4 (ROS_DOMAIN_ID=42 · CycloneDDS)"]
        ROS["reald_robotics_real"]
    end
    Laptop <-->|"WiFi LAN"| Pi4
    Pi4 <-->|"USB Serial"| ESP32["ESP32 · 4 Bánh Mecanum"]
    Pi4 <-->|"USB Serial"| Lidar["RPLidar A1 · 360°"]
    Pi4 <-->|"USB Serial"| Mega["Mega 2560 · Tay SCARA"]
    Pi4 <-->|"USB Video"| Cam["Camera USB · ArUco"]
```

---

## 1. Yêu cầu hệ thống

| Thành phần | Yêu cầu |
|---|---|
| **Laptop / PC** | Ubuntu 22.04 LTS (64-bit), CPU ≥ 4 nhân, RAM ≥ 8 GB, ROS 2 Humble *(script tự cài nếu chưa có)* |
| **Raspberry Pi 4** *(Robot thật)* | Ubuntu Server 22.04 (64-bit), bật SSH, kết nối cùng WiFi với Laptop |
| **Phần cứng Robot thật** | ESP32 (Mecanum PID), RPLidar A1, Arduino Mega 2560 + RAMPS 1.6 (SCARA), Camera USB |

> Code trên Pi 4 **tự dò đúng cổng USB** của ESP32, RPLidar và Arduino Mega — cắm vào cổng USB nào cũng chạy được.

---

## 2. Cài đặt trên Laptop mới (1 lệnh)

```bash
# Cách A: Clone từ GitHub
git clone https://github.com/HuyThienLe/AMR-SCARA-Warehouse.git
cd AMR-SCARA-Warehouse

# (Hoặc Cách B: Giải nén từ file ZIP)
# mkdir -p ~/AMR-SCARA-Warehouse && unzip Real_robotics_Full_2026-12-03.zip -d ~/AMR-SCARA-Warehouse && cd ~/AMR-SCARA-Warehouse

# Cài toàn bộ ROS 2 Humble (nếu thiếu), Nav2, Gazebo, FastAPI, cấp quyền USB & build workspace
bash scripts/install_laptop.sh
```

> Sau lần cài đầu, mở Terminal mới (hoặc chạy `source ~/.bashrc`). Nếu cần nạp code USB cho ESP32/Mega trên máy này, đăng xuất và đăng nhập lại 1 lần để nhóm `dialout` có hiệu lực.

---

## 3. Chạy Mô phỏng (Không cần phần cứng)

```bash
# Bản đồ Phòng Riêng (mặc định — đồng bộ 1:1 bản đồ thật)
bash scripts/run_sim.sh room

# Hoặc bản đồ Phòng Lab
bash scripts/run_sim.sh lab

# Tùy chọn bật thêm RViz2 (mặc định tắt để Gazebo mượt FPS cao)
bash scripts/run_sim.sh room use_rviz:=true
```

Mở trình duyệt tại **`http://127.0.0.1:8000`** để lái tay (`WASD`/`QE`), chạy Nhập/Xuất/Sắp hàng, về `HOME` hoặc chuyển đổi bản đồ. Nhấn `Ctrl + C` ở Terminal để dừng.

---

## 4. Triển khai & Chạy Robot thật

### Bước 1 — Nạp Firmware (Chỉ làm 1 lần nếu bo mạch chưa nạp)
- **ESP32 (4 bánh Mecanum):** Mở `firmware/esp32_mecanum_pid/` bằng VS Code + **PlatformIO** → bấm **Upload** (`115200` baud).
- **Arduino Mega 2560 + RAMPS 1.6 (SCARA):** Mở `firmware/scara_mega2560_datn/datn.ino` bằng **Arduino IDE** → chọn *Arduino Mega 2560* → **Upload** (`115200` baud).
  - *Lưu ý:* Nếu sửa tọa độ `GAP_X/Y`, `Z_T1`, `NHAC` trong `datn.ino`, chỉ cần lưu vào `firmware/scara_mega2560_datn/datn.ino` rồi chạy lại `deploy_to_pi4.sh` — ROS 2 tự đọc tọa độ mới.

### Bước 2 — Đẩy code & tự cài đặt sang Raspberry Pi 4
Tìm IP của Pi 4 (cùng mạng WiFi với Laptop):
```bash
ping -c 2 pi4.local
# Nếu không thấy pi4.local, quét IP trong mạng LAN (thay 192.168.1 theo dải mạng của bạn):
nmap -sn 192.168.1.0/24
```
Đẩy code, tự cài ROS 2/gói thiếu, tắt WiFi power-save, cấu hình `ROS_DOMAIN_ID=42` và build trên Pi 4:
```bash
PI_USER=<ten_user_pi4> bash scripts/deploy_to_pi4.sh <IP_PI4>
# Ví dụ: PI_USER=ubuntu bash scripts/deploy_to_pi4.sh 192.168.1.101
```
*(Lần đầu deploy trên Pi 4 mới, nên chạy `ssh <ten_user_pi4>@<IP_PI4> "sudo reboot"` một lần để quyền USB có hiệu lực.)*

### Bước 3 — Kết nối & Khởi chạy (2 Terminal)
Cắm đủ 4 USB (ESP32, RPLidar, Mega 2560, Camera) vào Pi 4, bật nguồn robot, đặt robot tại điểm **HOME**:

1. **Terminal 1 — SSH vào Pi 4 và bật phần cứng:**
   ```bash
   ssh <ten_user_pi4>@<IP_PI4>
   bash ~/Real_robotics/scripts/run_real_pi4.sh
   ```
2. **Terminal 2 — Trên Laptop, bật Nav2 + ArUco + Web Dashboard:**
   ```bash
   bash scripts/run_real_laptop.sh room     # Bản đồ Phòng Riêng (map_phong_rieng)
   # hoặc: bash scripts/run_real_laptop.sh lab
   # hoặc bản đồ tự quét: bash scripts/run_real_laptop.sh map:=/duong/dan/ban_do.yaml
   ```
3. **Mở Web Dashboard:** **`http://127.0.0.1:8000`** *(trên điện thoại cùng WiFi: `http://<IP_LAPTOP>:8000`)*.
   - Kiểm tra trạng thái `Online`, tia LiDAR đỏ và hình Camera.
   - Nếu tia LiDAR đỏ lệch tường bản đồ → bấm **Định vị** (hoặc *2D Pose Estimate* trên RViz2) để kéo khớp tường.
   - Chọn ô kệ **Nhập / Xuất / Sắp hàng**, bấm **HOME** để về gốc, hoặc **STOP** đỏ để dừng khẩn cấp.

<details>
<summary><b>Lệnh ros2 launch đầy đủ & tham số tùy biến</b></summary>

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 launch reald_robotics_real laptop_nav2.launch.py \
  map_profile:=room \
  align_distance:=0.20 \
  align_x_offset:=0.030 \
  use_web:=true \
  use_rviz:=true
```
- `map_profile`: `room` (`map_phong_rieng.yaml`) hoặc `lab` (`map_kho_that.yaml`).
- `align_distance`: khoảng cách dừng trước mã ArUco (m, mặc định `0.20`).
- `align_x_offset`: bù lệch ngang giữa Camera và tâm kẹp SCARA (m, dương = dịch hộp sang trái).
- `use_rviz:=false`: tắt RViz2 để tiết kiệm CPU.

</details>

---

## 5. Quét bản đồ SLAM mới

```bash
# 1. Trên Pi 4 (Terminal 1): bật chế độ SLAM
bash ~/Real_robotics/scripts/run_real_pi4.sh slam

# 2. Trên Laptop (Terminal 2): xem bản đồ RViz2 trực tiếp
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source install/setup.bash && ros2 launch reald_robotics_real view_slam_rviz.launch.py

# 3. Trên Laptop (Terminal 3): lái robot thật chậm quanh phòng
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source install/setup.bash && ros2 run reald_robotics_real keyboard_teleop_node.py

# 4. Lưu bản đồ sau khi quét xong (lưu vào src/reald_robotics_real/maps/)
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
bash scripts/save_real_map.sh ten_ban_do_moi
```

---

## 6. Cấu trúc dự án

```text
AMR-SCARA-Warehouse/
├── scripts/                    # install_laptop.sh, run_sim.sh, run_real_laptop.sh, run_real_pi4.sh, deploy_to_pi4.sh, save_real_map.sh
├── firmware/                   # esp32_mecanum_pid/ (PlatformIO), scara_mega2560_datn/datn.ino (Arduino IDE)
├── aruco_markers/              # Ảnh mã ArUco (DICT_4X4_50, 5×5 cm) để in dán lên kệ & hộp
├── docs/                       # Bản vẽ & file PDF in mã ArUco 1:1
└── src/
    ├── reald_robotics_real/    # Driver phần cứng (ESP32, LiDAR, Camera, ArUco, SCARA), Nav2 & maps thật
    ├── reald_robotics_sim/     # Mô phỏng Gazebo (worlds, models, URDF, maps)
    ├── wh_interfaces/          # ROS 2 custom messages / services / actions
    ├── wh_task_manager/        # Quản lý nhiệm vụ kho & SQLite inventory
    └── wh_web/                 # FastAPI Web Server & Web Dashboard UI
```

---

## 7. Xử lý lỗi nhanh

| Sự cố | Cách xử lý |
|---|---|
| `Could not resolve hostname pi4.local` | Kiểm tra cùng WiFi → tìm IP bằng `nmap -sn 192.168.1.0/24` → SSH/deploy trực tiếp qua IP. |
| Không thấy tín hiệu LiDAR `/scan` | Trên Pi 4 kiểm tra `ls /dev/ttyUSB*` và đĩa LiDAR có quay; đảm bảo cả 2 máy chạy qua `run_real_pi4.sh` & `run_real_laptop.sh` (`ROS_DOMAIN_ID=42`, `rmw_cyclonedds_cpp`). |
| `Permission denied /dev/ttyUSB0` | `sudo usermod -aG dialout,video $USER` rồi reboot (hoặc tạm thời `sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video*`). |
| Laptop không thấy topic từ Pi 4 | Tắt tường lửa thử trên Laptop (`sudo ufw status` / `sudo ufw disable`) và đảm bảo `ROS_LOCALHOST_ONLY=0`. |
| Web không mở được cổng `8000` | Giải phóng cổng cũ bằng `fuser -k 8000/tcp` rồi khởi chạy lại. |
| Bấm lái tay trên Web xe không chạy | Bấm nút **STOP** đỏ 1 lần để hủy nhiệm vụ cũ, kiểm tra thanh trạng thái về **Sẵn sàng** và kiểm tra nguồn động cơ. |

---

## License

Phát hành theo giấy phép [MIT License](LICENSE).
