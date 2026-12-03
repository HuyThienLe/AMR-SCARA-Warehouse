#!/usr/bin/env python3
"""display.launch.py – Kiểm tra trực quan mô hình URDF xe thật trên RViz2."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")
    xacro_file = os.path.join(pkg_share, "urdf", "real_robot.urdf.xacro")
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc}],
    )

    jsp_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
    )

    return LaunchDescription([rsp_node, jsp_node, rviz_node])

