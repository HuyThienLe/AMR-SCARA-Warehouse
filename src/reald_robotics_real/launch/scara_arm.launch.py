#!/usr/bin/env python3
"""scara_arm.launch.py – Khởi chạy ROS 2 Node điều khiển cánh tay SCARA (Arduino Mega 2560 + RAMPS 1.6) trên Laptop/Pi."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        "port",
        default_value="/dev/ttyUSB0",
        description="Cổng USB nối Arduino Mega 2560 (vd: /dev/ttyUSB0, /dev/ttyACM0 hoặc 'auto')",
    )
    baud_arg = DeclareLaunchArgument(
        "baud",
        default_value="115200",
        description="Baudrate Serial của Arduino Mega 2560 (115200)",
    )
    auto_home_arg = DeclareLaunchArgument(
        "auto_home",
        default_value="false",
        description="Tự động về HOME (Z -> X -> Y) ngay khi khởi chạy node ('true'/'false')",
    )
    poll_rate_arg = DeclareLaunchArgument(
        "poll_rate_hz",
        default_value="1.0",
        description="Tần số tự đọc trạng thái p/l khi rảnh (Hz, 0 = tắt)",
    )

    scara_node = Node(
        package="reald_robotics_real",
        executable="scara_arm_node.py",
        name="scara_arm_node",
        output="screen",
        parameters=[{
            "serial_port": LaunchConfiguration("port"),
            "baud_rate": ParameterValue(LaunchConfiguration("baud"), value_type=int),
            "auto_home": ParameterValue(LaunchConfiguration("auto_home"), value_type=bool),
            "poll_rate_hz": ParameterValue(LaunchConfiguration("poll_rate_hz"), value_type=float),
        }],
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        auto_home_arg,
        poll_rate_arg,
        LogInfo(msg="[SCARA ARM] Khởi chạy ROS 2 driver cho Arduino Mega 2560 + RAMPS 1.6..."),
        scara_node,
    ])

