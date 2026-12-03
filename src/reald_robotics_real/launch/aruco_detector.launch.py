import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera/image_raw',
        description='Topic anh RGB dau vao tu Camera'
    )

    camera_info_arg = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera_info',
        description='Topic thong tin thong so camera (CameraInfo)'
    )

    dict_arg = DeclareLaunchArgument(
        'dictionary',
        default_value='DICT_4X4_50',
        description='Tu dien ma ArUco (DICT_4X4_50, DICT_5X5_100, DICT_6X6_250, ...)'
    )

    marker_size_arg = DeclareLaunchArgument(
        'marker_size',
        default_value='0.05',
        description='Kich thuoc canh ma ArUco (don vi: met)'
    )

    show_gui_arg = DeclareLaunchArgument(
        'show_gui',
        default_value='true',
        description='Hien thi cua so popup OpenCV truc tiep tren man hinh (true/false)'
    )

    publish_debug_arg = DeclareLaunchArgument(
        'publish_debug',
        default_value='true',
        description='Phat luong anh debug len topic /camera/aruco_debug (true/false)'
    )

    aruco_node = Node(
        package='reald_robotics_real',
        executable='aruco_detector_node.py',
        name='aruco_detector_node',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'dictionary': LaunchConfiguration('dictionary'),
            'marker_size': LaunchConfiguration('marker_size'),
            'show_gui': LaunchConfiguration('show_gui'),
            'publish_debug': LaunchConfiguration('publish_debug'),
        }]
    )

    return LaunchDescription([
        image_topic_arg,
        camera_info_arg,
        dict_arg,
        marker_size_arg,
        show_gui_arg,
        publish_debug_arg,
        aruco_node
    ])

