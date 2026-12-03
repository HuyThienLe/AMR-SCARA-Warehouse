#!/usr/bin/env bash
# ==============================================================================
# run_sim.sh – Khởi chạy Mô phỏng Gazebo + Nav2 + ArUco + Web Dashboard (1 lệnh)
#
# Cách dùng:
#   bash scripts/run_sim.sh                  # Mặc định: Phòng Riêng (map_profile:=room)
#   bash scripts/run_sim.sh room             # Bản đồ Phòng Riêng (đồng bộ 1:1 bản đồ thật)
#   bash scripts/run_sim.sh lab              # Bản đồ Phòng Lab
#   bash scripts/run_sim.sh room use_rviz:=true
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
    room|sim_room|phong_rieng|map_phong_rieng)
      PROFILE="room"; shift ;;
    lab|sim_lab|kho|map_kho_that)
      PROFILE="lab"; shift ;;
  esac
fi

# Tách biệt ROS_DOMAIN_ID=0 để Mô phỏng không bị nhiễu nếu Robot thật (Domain 42) đang bật
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
export REAL_ROBOTICS_WS="${WS_DIR}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"

echo "============================================================"
echo "  KHỞI CHẠY MÔ PHỎNG GAZEBO — BẢN ĐỒ: ${PROFILE^^}"
echo "  Workspace : ${WS_DIR}"
echo "  Web UI    : http://127.0.0.1:8000"
echo "  (Nhấn Ctrl+C để dừng toàn bộ mô phỏng)"
echo "============================================================"

exec ros2 launch reald_robotics_sim sim_robot.launch.py \
  map_profile:="${PROFILE}" \
  "$@"
