cmake_minimum_required(VERSION 3.8)
project(reald_robotics_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

# Cài đặt các thư mục tài nguyên mô phỏng
install(DIRECTORY
  config
  launch
  maps
  meshes
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  model.config
  DESTINATION share/${PROJECT_NAME}
)

# Cài đặt scripts thực thi
install(PROGRAMS
  scripts/auto_initial_pose.py
  scripts/aruco_detector_node.py
  scripts/astar_planner_node.py
  scripts/astar.py
  scripts/arm_pick_node.py
  scripts/cardinal_navigator_node.py
  scripts/go_to_tag_node.py
  scripts/randomize_boxes.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

