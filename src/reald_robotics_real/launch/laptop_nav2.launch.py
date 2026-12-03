#!/usr/bin/env python3
"""laptop_nav2.launch.py – Chạy Nav2 (Map Server, AMCL, A* SmacPlanner2D, MPPI DiffDrive) + RViz2
trên Laptop khi Raspberry Pi 4 chạy chế độ cầu nối cảm biến nhẹ (real_robot_slam.launch.py).

Luồng dữ liệu qua WiFi (ROS_DOMAIN_ID=42, rmw_cyclonedds_cpp):
  - Pi 4 phát: /odom, /tf (odom->base_footprint), /tf_static, /scan_raw, /joint_states, /robot_description
  - Laptop lọc: /scan_raw -> /scan (giữ đồng hồ Pi 4, không cắt tia khi đang xoay)
  - Laptop chạy: map_server (map_kho_that.yaml), amcl (map->odom), planner_server, controller_server,
                 behavior_server, bt_navigator, lifecycle_manager, rviz2
  - Laptop gửi lệnh: /cmd_vel -> Pi 4 -> ESP32
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_real")
    lab_map = os.path.join(pkg_share, "maps", "map_kho_that.yaml")
    room_map = os.path.join(pkg_share, "maps", "map_phong_rieng.yaml")
    default_params = os.path.join(pkg_share, "config", "nav2_real_robot_params.yaml")
    default_bt_xml = os.path.join(pkg_share, "config", "bt_fast_avoidance.xml")
    default_rviz = os.path.join(pkg_share, "config", "rviz_nav2.rviz")

    map_profile_arg = DeclareLaunchArgument(
        "map_profile",
        default_value="lab",
        description="Chọn nhanh bản đồ tích hợp: 'room' (Phòng Riêng) hoặc 'lab' (Phòng Lab); có thể ghi đè bằng map:=/path/to/map.yaml",
    )
    default_map_expr = PythonExpression([
        "'", room_map, "' if '", LaunchConfiguration("map_profile"),
        "'.strip().lower() in ('room', 'real_room', 'phong_rieng', 'map_phong_rieng') else '",
        lab_map, "'"
    ])

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map_expr,
        description="Đường dẫn file bản đồ .yaml (mặc định tự chọn theo map_profile)",
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="File cấu hình Nav2 cho robot thật",
    )
    rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Mở RViz2 giám sát & đặt điểm đến Nav2 Goal",
    )
    aruco_arg = DeclareLaunchArgument(
        "use_aruco",
        default_value="true",
        description="Bật nhận diện mã ArUco từ Camera Pi 4 (/camera/image_raw/compressed -> /camera/aruco_debug)",
    )
    aruco_dict_arg = DeclareLaunchArgument(
        "aruco_dict",
        default_value="DICT_4X4_50",
        description="Từ điển ArUco chính (tự động hỗ trợ thêm 5x5 & 6x6)",
    )
    marker_size_arg = DeclareLaunchArgument(
        "marker_size",
        default_value="0.05",
        description="Kích thước cạnh mã ArUco (mét, mặc định 0.05 = 5cm)",
    )
    aruco_gui_arg = DeclareLaunchArgument(
        "show_aruco_gui",
        default_value="false",
        description="Mở thêm cửa sổ OpenCV riêng (mặc định tắt vì đã hiển thị sẵn trong RViz)",
    )
    auto_align_arg = DeclareLaunchArgument(
        "auto_align_aruco",
        default_value="true",
        description="Khởi chạy node aruco_align_node ở chế độ chờ (chỉ kích hoạt căn ArUco khi vào kệ gắp/đặt)",
    )
    align_on_start_arg = DeclareLaunchArgument(
        "align_on_start",
        default_value="false",
        description="Có tự bật căn ArUco ngay lúc mới khởi chạy hay không (mặc định false để không tự bắt mã khi mới vào)",
    )
    align_dist_arg = DeclareLaunchArgument(
        "align_distance",
        default_value="0.20",
        description="Khoảng cách đứng trước mã ArUco để vươn tay kẹp (mét, mặc định 0.20m = 20cm)",
    )
    align_x_offset_arg = DeclareLaunchArgument(
        "align_x_offset",
        default_value="0.025",
        description="Bù lệch ngang camera <-> tâm kẹp SCARA (mét; dương = đẩy hộp sang TRÁI, mặc định +0.025m = 2.5cm)",
    )
    align_tag_id_arg = DeclareLaunchArgument(
        "align_tag_id",
        default_value="-1",
        description="ID mã ArUco cần căn (-1 = tự căn theo bất kỳ mã nào thấy)",
    )
    use_web_arg = DeclareLaunchArgument(
        "use_web",
        default_value="true",
        description="Tự động bật Web Dashboard hiển thị bản đồ thật & điều khiển robot (cổng 8000)",
    )
    web_port_arg = DeclareLaunchArgument(
        "web_port",
        default_value="8000",
        description="Cổng HTTP/WebSocket cho Web Dashboard",
    )

    map_cfg = LaunchConfiguration("map")
    params_cfg = LaunchConfiguration("params_file")
    use_rviz = LaunchConfiguration("use_rviz")
    use_aruco = LaunchConfiguration("use_aruco")
    aruco_dict = LaunchConfiguration("aruco_dict")
    marker_size = LaunchConfiguration("marker_size")
    show_aruco_gui = LaunchConfiguration("show_aruco_gui")
    auto_align_aruco = LaunchConfiguration("auto_align_aruco")
    align_on_start = LaunchConfiguration("align_on_start")
    align_distance = LaunchConfiguration("align_distance")
    align_x_offset = LaunchConfiguration("align_x_offset")
    align_tag_id = LaunchConfiguration("align_tag_id")
    use_web = LaunchConfiguration("use_web")
    web_port = LaunchConfiguration("web_port")

    # 1. Bộ lọc LiDAR (/scan_raw -> /scan): giữ tia liên tục cả khi xoay cho AMCL & Costmap
    scan_filter_node = Node(
        package="reald_robotics_real",
        executable="lidar_scan_filter_node.py",
        name="lidar_scan_filter_node",
        output="screen",
        parameters=[{
            "min_range": 0.26,
            "max_range": 6.5,
            "neighbor_radius": 3,
            "neighbor_dist_thresh": 0.22,
            "min_neighbors": 1,
            "smooth_thresh": 0.08,
            "max_angular_vel_for_scan": 10.0,
            "rotation_settle_sec": 0.0,
            "stamp_offset_sec": -0.05,
        }],
    )

    # 2. Nav2 Core Nodes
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
        parameters=[params_cfg, {"yaml_filename": map_cfg, "use_sim_time": False}],
    )

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[params_cfg, {"use_sim_time": False}],
    )

    controller_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[params_cfg, {"use_sim_time": False}],
    )

    planner_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[params_cfg, {"use_sim_time": False}],
    )

    behavior_node = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[params_cfg, {"use_sim_time": False}],
    )

    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            params_cfg,
            {
                "use_sim_time": False,
                "default_nav_to_pose_bt_xml": default_bt_xml,
            },
        ],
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

    # 3. Nhận diện mã ArUco trên Laptop (giải mã JPEG từ Pi 4 -> vẽ khung & khoảng cách lên /camera/aruco_debug)
    aruco_node = Node(
        package="reald_robotics_real",
        executable="aruco_detector_node.py",
        name="aruco_detector_node",
        output="screen",
        condition=IfCondition(use_aruco),
        parameters=[{
            "image_topic": "/camera/image_raw",
            "compressed_topic": "/camera/image_raw/compressed",
            "camera_info_topic": "/camera/camera_info",
            "dictionary": aruco_dict,
            "auto_fallback_dicts": True,
            "marker_size": ParameterValue(marker_size, value_type=float),
            "show_gui": ParameterValue(show_aruco_gui, value_type=bool),
            "publish_debug": True,
            "best_effort": True,
        }],
    )

    # 3b. Tự động căn chỉnh tư thế & giữ khoảng cách vươn tay kẹp (mặc định STANDBY, chỉ bật khi mission vào kệ!)
    aruco_align_node = Node(
        package="reald_robotics_real",
        executable="aruco_align_node.py",
        name="aruco_align_node",
        output="screen",
        condition=IfCondition(auto_align_aruco),
        parameters=[{
            "enabled": ParameterValue(align_on_start, value_type=bool),
            "target_tag_id": ParameterValue(align_tag_id, value_type=int),
            "target_distance": ParameterValue(align_distance, value_type=float),
            "target_x_offset": ParameterValue(align_x_offset, value_type=float),
            "dist_tolerance": 0.015,
            "lateral_tolerance": 0.015,
            "yaw_tolerance_deg": 5.0,
            "use_strafe": False,
            "max_parallel_retries": 1,
            "camera_forward_offset": 0.141,
            "align_parallel": True,
            "cancel_nav2_on_detect": True,
        }],
    )

    # 4. RViz2 Nav2
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_nav2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": False}],
    )

    # 5. Web Dashboard (wh_web) hiển thị bản đồ map_kho_that + LiDAR + Camera ArUco trực tiếp
    web_actions = []
    try:
        wh_web_share = get_package_share_directory("wh_web")
        web_launch_file = os.path.join(wh_web_share, "launch", "web.launch.py")
        if os.path.exists(web_launch_file):
            web_actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(web_launch_file),
                    condition=IfCondition(use_web),
                    launch_arguments={
                        "port": web_port,
                        "use_sim_time": "false",
                        "map": map_cfg,
                    }.items(),
                )
            )
    except Exception:
        pass

    return LaunchDescription([
        map_profile_arg,
        map_arg,
        params_arg,
        rviz_arg,
        aruco_arg,
        aruco_dict_arg,
        marker_size_arg,
        aruco_gui_arg,
        auto_align_arg,
        align_on_start_arg,
        align_dist_arg,
        align_x_offset_arg,
        align_tag_id_arg,
        use_web_arg,
        web_port_arg,
        LogInfo(msg="[LAPTOP NAV2] Khởi chạy Nav2 (A* + MPC) + ArUco Auto-Align + RViz2 + Web Dashboard..."),
        scan_filter_node,
        map_server_node,
        amcl_node,
        controller_node,
        planner_node,
        behavior_node,
        bt_navigator_node,
        lifecycle_manager_node,
        aruco_node,
        aruco_align_node,
        rviz_node,
        *web_actions,
    ])

