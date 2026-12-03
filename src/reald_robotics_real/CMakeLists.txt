cmake_minimum_required(VERSION 3.8)
project(reald_robotics_real)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

# Cài đặt các thư mục tài nguyên
install(DIRECTORY
  config
  launch
  maps
  meshes
  urdf
  DESTINATION share/${PROJECT_NAME}
)

# Cài đặt scripts thực thi
install(PROGRAMS
  scripts/esp32_driver_node.py
  scripts/rplidar_launcher.py
  scripts/lidar_scan_filter_node.py
  scripts/camera_node.py
  scripts/aruco_detector_node.py
  scripts/aruco_align_node.py
  scripts/astar_planner_node.py
  scripts/astar.py
  scripts/cardinal_navigator_node.py
  scripts/arm_pick_node.py
  scripts/scara_arm_node.py
  scripts/real_shelf_pick_node.py
  scripts/go_to_tag_node.py
  scripts/keyboard_teleop_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

