#!/usr/bin/env bash
# ==============================================================================
# run_real_pi4.sh – Khởi chạy phần cứng trên RASPBERRY PI 4 (1 lệnh)
#
# Cách dùng trên Pi 4 (sau khi SSH vào Pi 4):
#   bash ~/Real_robotics/scripts/run_real_pi4.sh        # Chế độ TỰ HÀNH (Nav2 + Camera + Tay SCARA)
#   bash ~/Real_robotics/scripts/run_real_pi4.sh nav    # Giống lệnh trên
#   bash ~/Real_robotics/scripts/run_real_pi4.sh slam   # Chế độ QUÉT BẢN ĐỒ SLAM mới
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "LỖI: Pi 4 chưa cài ROS 2 Humble!"
  exit 1
fi
if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
  echo "LỖI: Pi 4 chưa biên dịch workspace! Hãy chạy deploy_to_pi4.sh từ Laptop trước."
  exit 1
fi

MODE="nav"
if [ $# -gt 0 ]; then
  case "${1,,}" in
    nav|real|run) MODE="nav"; shift ;;
    slam|map|mapping) MODE="slam"; shift ;;
  esac
fi

# Môi trường mạng bắt buộc trùng 100% với Laptop
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export REAL_ROBOTICS_WS="${WS_DIR}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"

echo "============================================================"
echo "  RASPBERRY PI 4 — CHẾ ĐỘ: ${MODE^^}"
echo "  ROS_DOMAIN_ID : ${ROS_DOMAIN_ID} | RMW: ${RMW_IMPLEMENTATION}"
echo "  Thiết bị USB đang cắm:"
ls -1 /dev/ttyUSB* /dev/ttyACM* /dev/video0 /dev/video1 2>/dev/null | sed 's/^/    - /' || echo "    (Chưa thấy cổng USB/Camera — kiểm tra lại dây cắm!)"
echo "============================================================"

if [ "${MODE}" = "slam" ]; then
  exec ros2 launch reald_robotics_real real_robot_slam.launch.py \
    run_slam:=true \
    enable_camera:=false \
    enable_scara:=false \
    "$@"
else
  exec ros2 launch reald_robotics_real real_robot_slam.launch.py \
    run_slam:=false \
    enable_camera:=true \
    enable_scara:=true \
    "$@"
fi
