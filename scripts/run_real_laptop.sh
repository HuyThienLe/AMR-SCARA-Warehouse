#!/usr/bin/env bash
# ==============================================================================
# run_real_laptop.sh – Khởi chạy bộ não Laptop cho ROBOT THẬT (Nav2 + ArUco + Web)
#
# Cách dùng:
#   bash scripts/run_real_laptop.sh                 # Mặc định: Phòng Riêng (map_profile:=room)
#   bash scripts/run_real_laptop.sh room            # Bản đồ Phòng Riêng
#   bash scripts/run_real_laptop.sh lab             # Bản đồ Phòng Lab
#   bash scripts/run_real_laptop.sh map:=/duong/dan/ban_do_moi.yaml
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "LỖI: Chưa cài ROS 2 Humble! Hãy chạy: bash ${WS_DIR}/scripts/install_laptop.sh"
  exit 1
fi
if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
  echo "LỖI: Workspace chưa được biên dịch! Hãy chạy: bash ${WS_DIR}/scripts/install_laptop.sh"
  exit 1
fi

PROFILE="room"
if [ $# -gt 0 ]; then
  case "${1,,}" in
    room|real_room|phong_rieng|map_phong_rieng)
      PROFILE="room"; shift ;;
    lab|real_lab|kho|map_kho_that)
      PROFILE="lab"; shift ;;
  esac
fi

# Môi trường mạng bắt buộc trùng 100% với Raspberry Pi 4
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export REAL_ROBOTICS_WS="${WS_DIR}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"

echo "============================================================"
echo "  KHỞI CHẠY ROBOT THẬT (LAPTOP NAV2 + ARUCO + WEB)"
echo "  Bản đồ        : ${PROFILE^^}"
echo "  ROS_DOMAIN_ID : ${ROS_DOMAIN_ID} | RMW: ${RMW_IMPLEMENTATION}"
echo "  Web UI        : http://127.0.0.1:8000"
echo "  Lưu ý         : Đảm bảo Pi 4 đang chạy 'bash ~/Real_robotics/scripts/run_real_pi4.sh'"
echo "============================================================"

exec ros2 launch reald_robotics_real laptop_nav2.launch.py \
  map_profile:="${PROFILE}" \
  align_distance:=0.20 \
  align_x_offset:=0.030 \
  use_web:=true \
  "$@"
