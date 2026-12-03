import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    tag_id_arg = DeclareLaunchArgument(
        'tag_id',
        default_value='-1',
        description='ID ma ArUco muon Robot di chuyen den (0 den 45). Neu khong truyen se cho lenh terminal hoac topic.'
    )

    go_to_tag_node = Node(
        package='reald_robotics_real',
        executable='go_to_tag_node.py',
        name='go_to_tag_node',
        output='screen',
        parameters=[{
            'tag_id': LaunchConfiguration('tag_id'),
        }]
    )

    return LaunchDescription([
        tag_id_arg,
        go_to_tag_node
    ])

