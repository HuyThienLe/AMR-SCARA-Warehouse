#!/usr/bin/env python3
"""real_robot_nav2.launch.py – Khởi chạy trọn gói xe thật Reald Robotics:
1. Nạp URDF và khởi động driver phần cứng (ESP32, RPLidar, Camera, EKF).
2. Khởi động hệ thống tự hành Nav2 (AMCL, Smac/NavFn Planner, DWB Mecanum Controller).
3. Khởi động RViz2 giám sát trực quan (Bản đồ, Laser, TF, Quỹ đạo, Camera 2D).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")

    # Launch file phần cứng
    hw_launch_path = os.path.join(pkg_share, "launch", "real_robot_hardware.launch.py")

    # Map và cấu hình mặc định
    nav2_params_file = os.path.join(pkg_share, "config", "nav2_params.yaml")
    default_map = os.path.join(pkg_share, "maps", "warehouse_map.yaml")
    default_rviz = os.path.join(pkg_share, "config", "rviz_nav2.rviz")

    # Arguments
    map_arg = DeclareLaunchArgument("map", default_value=default_map, description="Bản đồ kho .yaml")
    rviz_arg = DeclareLaunchArgument("use_rviz", default_value="true", description="Bật RViz2")
    conn_arg = DeclareLaunchArgument("connection_type", default_value="serial", description="Kiểu kết nối ESP32 ('serial'/'udp')")
    web_arg = DeclareLaunchArgument("web", default_value="true", description="Tự động bật Web Dashboard (wh_web)")
    web_port_arg = DeclareLaunchArgument("web_port", default_value="8000", description="Cổng HTTP cho Web Dashboard")

    web_launch_file = os.path.join(get_package_share_directory("wh_web"), "launch", "web.launch.py")
    web_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(web_launch_file),
        condition=IfCondition(LaunchConfiguration("web")),
        launch_arguments={
            "port": LaunchConfiguration("web_port"),
            "use_sim_time": "false",
        }.items(),
    )

    # 1. Khởi động phần cứng thật
    hardware_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(hw_launch_path),
        launch_arguments={
            "connection_type": LaunchConfiguration("connection_type"),
        }.items(),
    )

    # 2. Khởi động Nav2 Stack
    lifecycle_nodes = [
        "map_server",
        "amcl",
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
    ]

    map_server_node = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[nav2_params_file, {"yaml_filename": LaunchConfiguration("map"), "use_sim_time": False}],
    )

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[nav2_params_file, {"use_sim_time": False}],
    )

    controller_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_params_file, {"use_sim_time": False}],
        remappings=[("cmd_vel", "cmd_vel_nav2_unused")],
    )

    planner_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_params_file, {"use_sim_time": False}],
    )

    behavior_node = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[nav2_params_file, {"use_sim_time": False}],
        remappings=[("cmd_vel", "cmd_vel_nav2_unused")],
    )

    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            nav2_params_file,
            {
                "use_sim_time": False,
                "default_nav_to_pose_bt_xml": os.path.join(pkg_share, "config", "bt_fast_avoidance.xml"),
            },
        ],
        remappings=[
            ("goal_pose", "goal_pose_nav2_unused"),
            ("navigate_to_pose/_action/send_goal", "navigate_to_pose_nav2_unused/_action/send_goal"),
            ("navigate_to_pose/_action/cancel_goal", "navigate_to_pose_nav2_unused/_action/cancel_goal"),
            ("navigate_to_pose/_action/get_result", "navigate_to_pose_nav2_unused/_action/get_result"),
            ("navigate_to_pose/_action/feedback", "navigate_to_pose_nav2_unused/_action/feedback"),
            ("navigate_to_pose/_action/status", "navigate_to_pose_nav2_unused/_action/status"),
        ],
    )

    cardinal_nav_node = Node(
        package="reald_robotics_real",
        executable="cardinal_navigator_node.py",
        name="cardinal_navigator_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": lifecycle_nodes,
        }],
    )

    nav2_group = TimerAction(
        period=2.0,
        actions=[
            map_server_node,
            amcl_node,
            controller_node,
            planner_node,
            behavior_node,
            bt_navigator_node,
            lifecycle_manager_node,
            cardinal_nav_node,
        ],
    )

    # 3. RViz2 giám sát trực quan
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": False}],
    )

    return LaunchDescription([
        map_arg,
        rviz_arg,
        conn_arg,
        web_arg,
        web_port_arg,
        hardware_cmd,
        nav2_group,
        rviz_node,
        web_cmd,
    ])

