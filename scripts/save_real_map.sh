#!/usr/bin/env bash
# save_real_map.sh – Lưu bản đồ SLAM thực tế từ topic /map vào reald_robotics_real/maps
# Cách dùng:
#   bash ~/Real_robotics/scripts/save_real_map.sh [ten_ban_do]
# Mặc định: real_map
set -e

MAP_NAME="${1:-real_map}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
MAP_DIR="${WS_DIR}/src/reald_robotics_real/maps"

source /opt/ros/humble/setup.bash
if [ -f "${WS_DIR}/install/setup.bash" ]; then
  source "${WS_DIR}/install/setup.bash"
fi

mkdir -p "${MAP_DIR}"
echo "============================================================"
echo "  Đang lưu bản đồ /map -> ${MAP_DIR}/${MAP_NAME}.(pgm|yaml)"
echo "============================================================"

ros2 run nav2_map_server map_saver_cli \
  -f "${MAP_DIR}/${MAP_NAME}" \
  --ros-args -p save_map_timeout:=15.0

echo "============================================================"
echo "  ĐÃ LƯU BẢN ĐỒ THÀNH CÔNG:"
echo "  - ${MAP_DIR}/${MAP_NAME}.pgm"
echo "  - ${MAP_DIR}/${MAP_NAME}.yaml"
echo "============================================================"

