#!/usr/bin/env python3
"""view_slam_rviz.launch.py – Chạy SLAM Toolbox + Bộ lọc LiDAR + RViz2 trên Laptop mạnh
khi Raspberry Pi 4 chạy chế độ cầu nối cảm biến siêu nhẹ (real_robot_slam.launch.py).

Yêu cầu cùng ROS_DOMAIN_ID (mặc định 42) và RMW_IMPLEMENTATION=rmw_cyclonedds_cpp với Pi 4:
  export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  ros2 launch reald_robotics_real view_slam_rviz.launch.py

Nếu muốn CHỈ mở RViz2 (khi bạn đã chạy SLAM ngay trên Pi 4 với run_slam:=true):
  ros2 launch reald_robotics_real view_slam_rviz.launch.py run_slam:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")
    rviz_config_file = os.path.join(pkg_share, "config", "lidar_slam.rviz")
    slam_params_file = os.path.join(pkg_share, "config", "slam_toolbox_real_lidar.yaml")

    run_slam = LaunchConfiguration("run_slam")

    scan_filter_node = Node(
        package="reald_robotics_real",
        executable="lidar_scan_filter_node.py",
        name="lidar_scan_filter_node",
        output="screen",
        condition=IfCondition(run_slam),
        parameters=[{
            "min_range": 0.26,
            "max_range": 6.5,
            "neighbor_radius": 3,
            "neighbor_dist_thresh": 0.22,
            "min_neighbors": 1,
            "smooth_thresh": 0.08,
            "max_angular_vel_for_scan": 0.22,
            "rotation_settle_sec": 0.20,
            "stamp_offset_sec": -0.05,
        }],
    )

    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        condition=IfCondition(run_slam),
        parameters=[slam_params_file],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_slam_viewer",
        output="screen",
        arguments=["-d", rviz_config_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "run_slam",
            default_value="true",
            description="Chạy bộ lọc LiDAR + SLAM Toolbox ngay trên Laptop (giảm tải 100% cho Pi 4)",
        ),
        LogInfo(msg="[LAPTOP SLAM + RVIZ2] Nhận /scan_raw & /odom từ Pi 4 -> Xử lý SLAM mượt trên Laptop!"),
        scan_filter_node,
        slam_node,
        rviz_node,
    ])

