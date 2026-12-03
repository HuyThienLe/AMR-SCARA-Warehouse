#!/usr/bin/env python3
"""real_robot_hardware.launch.py – Khởi chạy toàn bộ driver phần cứng cho Robot thật Mecanum:
- Robot State Publisher (URDF xe thật)
- ESP32 Mecanum Base Driver (Serial / UDP)
- RPLidar A1M8 (LaserScan 360 độ)
- Camera 2D Full HD 1080P
- Bộ lọc vị thế EKF (robot_localization)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")

    # Load URDF
    xacro_file = os.path.join(pkg_share, "urdf", "real_robot.urdf.xacro")
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()

    ekf_config = os.path.join(pkg_share, "config", "ekf.yaml")

    # Launch Configurations
    conn_type = LaunchConfiguration("connection_type")
    serial_port = LaunchConfiguration("serial_port")
    baud_rate = LaunchConfiguration("baud_rate")
    lidar_port = LaunchConfiguration("lidar_port")
    lidar_baud = LaunchConfiguration("lidar_baud")
    enable_scara = LaunchConfiguration("enable_scara")
    scara_port = LaunchConfiguration("scara_port")
    scara_baud = LaunchConfiguration("scara_baud")
    enable_camera = LaunchConfiguration("enable_camera")

    # 1. Robot State Publisher
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
    )

    # 2. ESP32 Base Driver Node
    esp32_node = Node(
        package="reald_robotics_real",
        executable="esp32_driver_node.py",
        name="esp32_driver_node",
        output="screen",
        parameters=[{
            "connection_type": conn_type,
            "serial_port": serial_port,
            "baud_rate": baud_rate,
            "wheel_radius": 0.034,
            "half_wheelbase": 0.054,
            "half_trackwidth": 0.130,
            "encoder_cpr": 897.25,
            "roller_pattern": "x",
            "publish_tf": False,
            "use_sim_time": False,
        }],
    )

    # 3. RPLidar A1M8 Driver Node
    rplidar_node = Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar_node",
        output="screen",
        parameters=[{
            "channel_type": "serial",
            "serial_port": lidar_port,
            "serial_baudrate": lidar_baud,
            "frame_id": "lidar_link",
            "inverted": False,
            "angle_compensate": True,
        }],
    )

    # 4. Camera USB Driver Node
    camera_node = Node(
        package="reald_robotics_real",
        executable="camera_node.py",
        name="camera_node",
        output="screen",
        condition=IfCondition(enable_camera),
    )

    # 5. SCARA Arm Driver Node (Arduino Mega 2560 chạy datn.ino nối Serial qua Pi 4)
    scara_node = Node(
        package="reald_robotics_real",
        executable="scara_arm_node.py",
        name="scara_arm_node",
        output="screen",
        condition=IfCondition(enable_scara),
        parameters=[{
            "serial_port": scara_port,
            "baud_rate": ParameterValue(scara_baud, value_type=int),
            "auto_home": False,
            "auto_home_before_pick": True,
            "poll_rate_hz": 1.0,
        }],
    )

    # 6. EKF Filter Node (robot_localization)
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": False}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "connection_type",
            default_value="serial",
            description="Kiểu kết nối ESP32: 'serial' hoặc 'udp'",
        ),
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyUSB0",
            description="Cổng kết nối USB của ESP32",
        ),
        DeclareLaunchArgument(
            "baud_rate",
            default_value="115200",
            description="Tốc độ Baud ESP32",
        ),
        DeclareLaunchArgument(
            "lidar_port",
            default_value="/dev/ttyUSB1",
            description="Cổng kết nối USB của RPLidar A1M8",
        ),
        DeclareLaunchArgument(
            "lidar_baud",
            default_value="115200",
            description="Tốc độ Baud RPLidar (115200 cho A1M8)",
        ),
        DeclareLaunchArgument(
            "enable_scara",
            default_value="true",
            description="Bật cánh tay SCARA Arduino Mega 2560 qua Serial trên Pi 4",
        ),
        DeclareLaunchArgument(
            "scara_port",
            default_value="auto",
            description="Cổng Serial Arduino Mega 2560 ('auto', /dev/ttyACM0, /dev/ttyUSB2, /dev/serial0)",
        ),
        DeclareLaunchArgument(
            "scara_baud",
            default_value="115200",
            description="Baudrate Arduino Mega 2560 (datn.ino)",
        ),
        DeclareLaunchArgument(
            "enable_camera",
            default_value="false",
            description="Bật/tắt Camera USB (mặc định tắt khi không quét ArUco)",
        ),
        rsp_node,
        esp32_node,
        rplidar_node,
        camera_node,
        scara_node,
        ekf_node,
    ])

