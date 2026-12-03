#!/usr/bin/env bash
# ==============================================================================
# deploy_to_pi4.sh – Tự động chuyển code reald_robotics_real sang Raspberry Pi 4,
# cài các gói ROS 2 còn thiếu (SLAM Toolbox, RPLidar, CycloneDDS, OpenCV, pyserial),
# tắt WiFi power-save chống rớt mạng, đồng bộ ROS_DOMAIN_ID=42 và biên dịch colcon.
#
# Cách dùng từ Laptop:
#   bash scripts/deploy_to_pi4.sh <IP_PI4_hoac_pi4.local>
#   (Nếu tên user trên Pi 4 KHÁC tên user Laptop, thêm PI_USER=... phía trước:)
#   PI_USER=ubuntu bash scripts/deploy_to_pi4.sh 192.168.1.101
# ==============================================================================
set -eo pipefail

PI_HOST="${1:-pi4.local}"
PI_USER="${PI_USER:-$USER}"
REMOTE_WS="${REMOTE_WS:-/home/${PI_USER}/Real_robotics}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "============================================================"
echo "  [1/4] Kiểm tra kết nối tới ${PI_USER}@${PI_HOST}..."
echo "============================================================"
if ! ping -c 1 -W 2 "${PI_HOST}" >/dev/null 2>&1; then
  FOUND_PI=""
  if [ "${PI_HOST}" = "pi4.local" ]; then
    for cand_ip in 192.168.1.102 192.168.1.103; do
      if ping -c 1 -W 2 "${cand_ip}" >/dev/null 2>&1; then
        FOUND_PI="${cand_ip}"
        break
      fi
    done
  fi
  if [ -n "${FOUND_PI}" ]; then
    PI_HOST="${FOUND_PI}"
  else
    echo "LỖI: Không thể ping tới ${PI_HOST} (đã thử 192.168.1.102, 192.168.1.103). Kiểm tra nguồn Pi 4 và WiFi cùng mạng!"
    exit 1
  fi
fi
echo "OK: Kết nối mạng tới ${PI_HOST} thông suốt."

# Khởi tạo kết nối SSH tái sử dụng (ControlMaster) để chỉ cần nhập mật khẩu 1 lần
CTRL_SOCK="/tmp/ssh-pi4-${USER}-$$"
cleanup() {
  ssh -O exit -o ControlPath="${CTRL_SOCK}" "${PI_USER}@${PI_HOST}" 2>/dev/null || true
}
trap cleanup EXIT

ssh -M -f -N -o ControlPath="${CTRL_SOCK}" -o StrictHostKeyChecking=accept-new "${PI_USER}@${PI_HOST}"

echo "============================================================"
echo "  [2/4] Đồng bộ mã nguồn reald_robotics_real & scripts lên Pi 4..."
echo "============================================================"
if [ -f "${HOME}/RB_warehouse_ws/datn.ino" ]; then
  cp -f "${HOME}/RB_warehouse_ws/datn.ino" "${LOCAL_WS}/src/reald_robotics_real/config/datn.ino"
  echo "  -> Đã đồng bộ tọa độ T1/T2 mới nhất từ ~/RB_warehouse_ws/datn.ino"
elif [ -f "${LOCAL_WS}/firmware/scara_mega2560_datn/datn.ino" ]; then
  cp -f "${LOCAL_WS}/firmware/scara_mega2560_datn/datn.ino" "${LOCAL_WS}/src/reald_robotics_real/config/datn.ino"
  echo "  -> Đã đồng bộ tọa độ T1/T2 từ firmware/scara_mega2560_datn/datn.ino"
fi
ssh -o ControlPath="${CTRL_SOCK}" "${PI_USER}@${PI_HOST}" \
  "mkdir -p '${REMOTE_WS}/src' '${REMOTE_WS}/scripts'"

rsync -avz --delete \
  --exclude '__pycache__' \
  --exclude '*.pyc' \
  -e "ssh -o ControlPath=${CTRL_SOCK}" \
  "${LOCAL_WS}/src/reald_robotics_real/" \
  "${PI_USER}@${PI_HOST}:${REMOTE_WS}/src/reald_robotics_real/"

rsync -avz \
  -e "ssh -o ControlPath=${CTRL_SOCK}" \
  "${LOCAL_WS}/scripts/save_real_map.sh" \
  "${LOCAL_WS}/scripts/run_real_pi4.sh" \
  "${PI_USER}@${PI_HOST}:${REMOTE_WS}/scripts/"

echo "============================================================"
echo "  [3/4] Kiểm tra ROS 2 Humble, cài gói còn thiếu, quyền USB & ROS_DOMAIN_ID=42..."
echo "============================================================"
ssh -t -o ControlPath="${CTRL_SOCK}" "${PI_USER}@${PI_HOST}" bash -s <<'REMOTE_EOF'
set -e
export DEBIAN_FRONTEND=noninteractive

# Tự động cài ROS 2 Humble Base nếu Pi 4 mới tinh chưa có ROS 2
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "Pi 4 chưa có ROS 2 Humble -> Đang tự động thêm kho ROS 2 & cài ros-humble-ros-base..."
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl gnupg lsb-release locales
  sudo locale-gen en_US en_US.UTF-8 || true
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 || true
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME}") main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y ros-humble-ros-base
fi

PKGS=(
  ros-humble-slam-toolbox
  ros-humble-rplidar-ros
  ros-humble-robot-localization
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-xacro
  ros-humble-tf2-ros
  ros-humble-cv-bridge
  ros-humble-nav2-map-server
  ros-humble-rmw-cyclonedds-cpp
  python3-colcon-common-extensions
  python3-serial
  python3-opencv
  python3-yaml
  v4l-utils
  usbutils
  iw
)

MISSING=()
for p in "${PKGS[@]}"; do
  dpkg -s "$p" >/dev/null 2>&1 || MISSING+=("$p")
done

if [ "${#MISSING[@]}" -gt 0 ]; then
  echo "Đang cài các gói còn thiếu trên Pi 4: ${MISSING[*]}"
  sudo apt-get update
  sudo apt-get install -y "${MISSING[@]}"
else
  echo "Tất cả gói ROS 2 & thư viện cần thiết đã có sẵn trên Pi 4!"
fi

# Cấp quyền đọc/ghi cổng USB (ESP32, RPLidar) & Camera
sudo usermod -aG dialout,video,plugdev "$USER" || true
sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null || true

# Tắt chế độ tiết kiệm điện WiFi trên Pi 4 để tránh rớt SSH / rớt gói SLAM
sudo iw dev wlan0 set power_save off 2>/dev/null || true

# Cấu hình môi trường ROS 2 trong ~/.bashrc
if ! grep -q "# --- REALD ROBOTICS PI4 ---" ~/.bashrc; then
  cat << 'EOF' >> ~/.bashrc

# --- REALD ROBOTICS PI4 ---
source /opt/ros/humble/setup.bash
if [ -f ~/Real_robotics/install/setup.bash ]; then
  source ~/Real_robotics/install/setup.bash
fi
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
EOF
fi
REMOTE_EOF

echo "============================================================"
echo "  [4/4] Biên dịch workspace ~/Real_robotics trên Pi 4..."
echo "============================================================"
ssh -o ControlPath="${CTRL_SOCK}" "${PI_USER}@${PI_HOST}" \
  "chmod +x '${REMOTE_WS}/scripts/save_real_map.sh' '${REMOTE_WS}/scripts/run_real_pi4.sh' '${REMOTE_WS}/src/reald_robotics_real/scripts/'*.py && \
   cd '${REMOTE_WS}' && source /opt/ros/humble/setup.bash && \
   colcon build --symlink-install --parallel-workers 2 --packages-select reald_robotics_real"

echo ""
echo "============================================================"
echo "  HOÀN TẤT CHUYỂN CODE & BIÊN DỊCH TRÊN RASPBERRY PI 4!"
echo "  1. Chạy ROBOT THẬT trên Pi 4 (SSH vào Pi 4 rồi chạy):"
echo "     bash ~/Real_robotics/scripts/run_real_pi4.sh"
echo "  2. Chạy bộ não & Web Dashboard trên Laptop:"
echo "     bash ${LOCAL_WS}/scripts/run_real_laptop.sh room"
echo "     (hoặc bản đồ Phòng Lab: bash ${LOCAL_WS}/scripts/run_real_laptop.sh lab)"
echo "     -> Mở trình duyệt: http://127.0.0.1:8000"
echo "  3. Hoặc QUÉT BẢN ĐỒ SLAM MỚI trên Pi 4:"
echo "     bash ~/Real_robotics/scripts/run_real_pi4.sh slam"
echo "     Sau khi quét xong, lưu bản đồ:"
echo "     bash ~/Real_robotics/scripts/save_real_map.sh ten_ban_do_moi"
echo "============================================================"

