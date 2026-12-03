#!/usr/bin/env bash
# ==============================================================================
# install_laptop.sh – Cài đặt TỪ A-Z trên Laptop/PC Ubuntu 22.04 mới hoàn toàn
#
# Tự động làm tất cả các bước:
#   1. Kiểm tra Ubuntu 22.04 & ROS 2 Humble (tự cài ROS 2 Humble nếu máy chưa có)
#   2. Cài toàn bộ gói ROS 2 (Nav2, Gazebo, SLAM, CycloneDDS, RViz2, ArUco...)
#   3. Cài thư viện Python cho Web Dashboard (FastAPI, Uvicorn, WebSockets...)
#   4. Cấp quyền thực thi (+x) & quyền cổng USB (dialout, video)
#   5. Biên dịch toàn bộ workspace (colcon build --symlink-install)
#   6. Thêm biến môi trường sạch vào ~/.bashrc (không ép ROS_DOMAIN_ID để tránh
#      đụng độ giữa Mô phỏng và Robot thật)
#
# Cách chạy (từ bất kỳ thư mục giải nén nào):
#   bash scripts/install_laptop.sh
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
AUTO_YES=false
for arg in "$@"; do
  case "$arg" in
    -y|--yes|--install-ros2) AUTO_YES=true ;;
  esac
done

echo "============================================================"
echo "  REALD ROBOTICS — CÀI ĐẶT TỰ ĐỘNG CHO LAPTOP / PC"
echo "  Thư mục workspace: ${WS_DIR}"
echo "============================================================"

# 1. Kiểm tra hệ điều hành
if [ -f /etc/os-release ]; then
  # shellcheck disable=SC1091
  source /etc/os-release
  echo "[1/6] Hệ điều hành: ${PRETTY_NAME:-Unknown}"
  if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
    echo "CẢNH BÁO: Dự án tối ưu cho Ubuntu 22.04 LTS (jammy) + ROS 2 Humble."
    echo "          Máy hiện tại là '${VERSION_CODENAME:-unknown}'. Vẫn tiếp tục..."
  fi
fi

# 2. Kiểm tra & cài ROS 2 Humble nếu chưa có
echo ""
echo "[2/6] Kiểm tra ROS 2 Humble (/opt/ros/humble/setup.bash)..."
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "  -> Máy chưa cài ROS 2 Humble!"
  DO_INSTALL_ROS="y"
  if [ "${AUTO_YES}" = false ]; then
    read -r -p "  Bạn có muốn tự động cài ROS 2 Humble Desktop ngay bây giờ? [Y/n]: " ans || true
    DO_INSTALL_ROS="${ans:-y}"
  fi
  if [[ "${DO_INSTALL_ROS}" =~ ^[Yy]$ ]]; then
    echo "  -> Đang thêm kho ROS 2 Humble chính thức và cài ros-humble-desktop (mất 5-10 phút)..."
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
    sudo apt-get install -y ros-humble-desktop
  else
    echo "LỖI: Cần cài ROS 2 Humble trước khi tiếp tục. Chạy lại script và chọn Y."
    exit 1
  fi
else
  echo "  -> OK: Đã có sẵn ROS 2 Humble."
fi

# 3. Cài toàn bộ gói ROS 2 & thư viện hệ thống còn thiếu
echo ""
echo "[3/6] Kiểm tra & cài các gói ROS 2 (Nav2, Gazebo, SLAM, CycloneDDS, OpenCV...)"
APT_PKGS=(
  ros-humble-navigation2
  ros-humble-nav2-bringup
  ros-humble-nav2-mppi-controller
  ros-humble-nav2-rotation-shim-controller
  ros-humble-nav2-smac-planner
  ros-humble-slam-toolbox
  ros-humble-robot-localization
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-xacro
  ros-humble-tf2-ros
  ros-humble-cv-bridge
  ros-humble-rmw-cyclonedds-cpp
  ros-humble-gazebo-ros-pkgs
  ros-humble-rplidar-ros
  ros-humble-rviz2
  python3-colcon-common-extensions
  python3-pip
  python3-serial
  python3-opencv
  python3-yaml
  python3-pil
  python3-numpy
  python3-matplotlib
  rsync
  nmap
  avahi-utils
  openssh-client
  curl
  unzip
)

MISSING_APT=()
for pkg in "${APT_PKGS[@]}"; do
  dpkg -s "${pkg}" >/dev/null 2>&1 || MISSING_APT+=("${pkg}")
done

if [ "${#MISSING_APT[@]}" -gt 0 ]; then
  echo "  -> Đang cài ${#MISSING_APT[@]} gói còn thiếu..."
  sudo apt-get update
  sudo apt-get install -y "${MISSING_APT[@]}"
else
  echo "  -> OK: Tất cả gói apt cần thiết đã có sẵn!"
fi

# 4. Cài thư viện Python cho Web Dashboard (chỉ cài gói thiếu, không đụng numpy hệ thống)
echo ""
echo "[4/6] Kiểm tra thư viện Python cho Web Dashboard (FastAPI / Uvicorn / WebSockets)..."
MISSING_PIP=()
python3 -c "import fastapi" 2>/dev/null || MISSING_PIP+=("fastapi")
python3 -c "import uvicorn" 2>/dev/null || MISSING_PIP+=("uvicorn[standard]")
python3 -c "import pydantic" 2>/dev/null || MISSING_PIP+=("pydantic")
python3 -c "import websockets" 2>/dev/null || MISSING_PIP+=("websockets")

if [ "${#MISSING_PIP[@]}" -gt 0 ]; then
  echo "  -> Đang cài pip (--user): ${MISSING_PIP[*]}"
  pip3 install --user "${MISSING_PIP[@]}"
else
  echo "  -> OK: Đã có sẵn FastAPI, Uvicorn, Pydantic, WebSockets!"
fi

# Kiểm tra nhanh các module cốt lõi (đặc biệt cv2.aruco)
python3 -c "import cv2, yaml, serial, PIL, numpy, fastapi, uvicorn; assert hasattr(cv2, 'aruco'), 'cv2.aruco missing'" \
  && echo "  -> OK: Kiểm tra import Python & cv2.aruco thành công!"

# 5. Cấp quyền thực thi script & quyền cổng USB (Serial / Camera)
echo ""
echo "[5/6] Cấp quyền thực thi (+x) cho script & quyền cổng USB (dialout, video)..."
chmod +x "${WS_DIR}/scripts/"*.sh
chmod +x "${WS_DIR}/src/reald_robotics_real/scripts/"*.py
chmod +x "${WS_DIR}/src/reald_robotics_sim/scripts/"*.py
sudo usermod -aG dialout,video "${USER}" 2>/dev/null || true

# 6. Biên dịch toàn bộ 5 package bằng colcon
echo ""
echo "[6/6] Biên dịch workspace ROS 2 (colcon build --symlink-install)..."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "${WS_DIR}"
colcon build --symlink-install

# Thêm cấu hình vào ~/.bashrc (tự cập nhật đường dẫn nếu người dùng dời thư mục)
MARKER_BEGIN="# --- REALD ROBOTICS LAPTOP BEGIN ---"
MARKER_END="# --- REALD ROBOTICS LAPTOP END ---"
if grep -q "${MARKER_BEGIN}" "${HOME}/.bashrc" 2>/dev/null; then
  sed -i "/${MARKER_BEGIN}/,/${MARKER_END}/d" "${HOME}/.bashrc"
fi
cat << EOF >> "${HOME}/.bashrc"

${MARKER_BEGIN}
export REAL_ROBOTICS_WS="${WS_DIR}"
source /opt/ros/humble/setup.bash
if [ -f "${WS_DIR}/install/setup.bash" ]; then
  source "${WS_DIR}/install/setup.bash"
fi
${MARKER_END}
EOF

echo ""
echo "============================================================"
echo "  CÀI ĐẶT & BIÊN DỊCH HOÀN TẤT 100%!"
echo "============================================================"
echo "  BƯỚC TIẾP THEO (không cần nhớ đường dẫn dài):"
echo ""
echo "  1) Chạy thử MÔ PHỎNG ngay (không cần phần cứng):"
echo "     bash ${WS_DIR}/scripts/run_sim.sh room"
echo "     (hoặc bản đồ Phòng Lab: bash ${WS_DIR}/scripts/run_sim.sh lab)"
echo "     -> Mở trình duyệt: http://127.0.0.1:8000"
echo ""
echo "  2) Nạp code lên Raspberry Pi 4 (khi đã kết nối cùng WiFi):"
echo "     PI_USER=<ten_user_pi4> bash ${WS_DIR}/scripts/deploy_to_pi4.sh <IP_PI4>"
echo ""
echo "  3) Chạy ROBOT THẬT trên Laptop (sau khi Pi 4 đã khởi động):"
echo "     bash ${WS_DIR}/scripts/run_real_laptop.sh room"
echo "     (hoặc Phòng Lab: bash ${WS_DIR}/scripts/run_real_laptop.sh lab)"
echo "     -> Mở trình duyệt: http://127.0.0.1:8000"
echo ""
echo "  LƯU Ý: Nếu bạn sẽ nạp code ESP32/Arduino Mega qua USB trên máy này,"
echo "         hãy đăng xuất và đăng nhập lại 1 lần để nhóm 'dialout' có hiệu lực."
echo "============================================================"
