#!/usr/bin/env python3
"""real_pick_system.launch.py – Hệ thống ROS 2 Robot Thật hoàn chỉnh:
  1. Nav2 (map_kho_that.yaml) + RViz2 + Web Dashboard (TẮT hoàn toàn Camera ArUco)
  2. scara_arm_node.py (Arduino Mega 2560 + RAMPS 1.6, hỗ trợ điểm T1/T2 của datn.ino)
  3. real_shelf_pick_node.py (Điều phối Nav2 chạy tới kệ thực tế -> gọi T1/T2 -> về HOME)

Cách chạy trên Laptop (Pi 4 chạy real_robot_slam.launch.py):
  export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  ros2 launch reald_robotics_real real_pick_system.launch.py scara_port:=/dev/ttyUSB0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")
    laptop_nav2_launch = os.path.join(pkg_share, "launch", "laptop_nav2.launch.py")
    default_map = os.path.join(pkg_share, "maps", "map_kho_that.yaml")
    default_shelves = os.path.join(pkg_share, "config", "tag_locations.yaml")

    map_arg = DeclareLaunchArgument("map", default_value=default_map, description="File bản đồ kho thật .yaml")
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="true", description="Mở RViz2")
    use_web_arg = DeclareLaunchArgument("use_web", default_value="true", description="Mở Web Dashboard cổng 8000")
    use_scara_arg = DeclareLaunchArgument(
        "use_scara", default_value="false",
        description="Mặc định 'false' vì Arduino Mega 2560 cắm Serial trên Raspberry Pi 4 (đổi 'true' nếu cắm trực tiếp vào Laptop)",
    )
    scara_port_arg = DeclareLaunchArgument(
        "scara_port", default_value="auto",
        description="Cổng USB nối Arduino Mega 2560 nếu chạy trên Laptop (/dev/ttyACM0, /dev/ttyUSB0, hoặc 'auto')",
    )
    scara_baud_arg = DeclareLaunchArgument("scara_baud", default_value="115200", description="Baudrate Mega 2560")
    auto_home_arg = DeclareLaunchArgument(
        "auto_home_arm", default_value="false",
        description="Tự động HOME cánh tay SCARA khi mới khởi chạy",
    )
    default_col_arg = DeclareLaunchArgument("default_col", default_value="1", description="Cột mặc định (1/2 cho Kệ IN & Lưu Kho; 1 cho Kệ OUT)")
    return_home_arg = DeclareLaunchArgument(
        "return_home", default_value="true",
        description="Tự chạy về HOME sau khi lấy hàng T1/T2 xong",
    )

    # 1. Nav2 + RViz2 + Web (TẮT hoàn toàn Camera ArUco & Auto-Align ArUco)
    nav2_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(laptop_nav2_launch),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "use_web": LaunchConfiguration("use_web"),
            "use_aruco": "false",
            "auto_align_aruco": "false",
        }.items(),
    )

    # 2. SCARA Arm Driver (Arduino Mega 2560 chạy datn.ino: T1, T2, HOME)
    scara_node = Node(
        package="reald_robotics_real",
        executable="scara_arm_node.py",
        name="scara_arm_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_scara")),
        parameters=[{
            "serial_port": LaunchConfiguration("scara_port"),
            "baud_rate": ParameterValue(LaunchConfiguration("scara_baud"), value_type=int),
            "auto_home": ParameterValue(LaunchConfiguration("auto_home_arm"), value_type=bool),
            "auto_home_before_pick": True,
            "poll_rate_hz": 1.0,
        }],
    )

    # 3. Real Shelf Pick Orchestrator (Nav2 -> Kệ thực tế -> Gọi T1/T2 -> Về HOME, không dùng ArUco)
    pick_orchestrator = Node(
        package="reald_robotics_real",
        executable="real_shelf_pick_node.py",
        name="real_shelf_pick_node",
        output="screen",
        parameters=[{
            "shelves_file": default_shelves,
            "default_col": ParameterValue(LaunchConfiguration("default_col"), value_type=int),
            "default_return_home": ParameterValue(LaunchConfiguration("return_home"), value_type=bool),
            "home_arm_before_drive": True,
            "settle_before_pick_sec": 0.8,
        }],
    )

    return LaunchDescription([
        map_arg,
        use_rviz_arg,
        use_web_arg,
        use_scara_arg,
        scara_port_arg,
        scara_baud_arg,
        auto_home_arg,
        default_col_arg,
        return_home_arg,
        LogInfo(msg="[REAL PICK SYSTEM] Khởi chạy Nav2 (Không ArUco) + SCARA T1/T2 + Điều phối lấy hàng kệ thực tế..."),
        nav2_include,
        scara_node,
        pick_orchestrator,
    ])

