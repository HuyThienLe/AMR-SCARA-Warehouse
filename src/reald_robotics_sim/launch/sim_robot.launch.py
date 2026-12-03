#!/usr/bin/env python3
"""sim_robot.launch.py – Khởi chạy trọn gói mô phỏng Reald Robotics (đồng bộ 1:1 bản đồ kho thật):
1. Gazebo: Khởi động môi trường nhà kho 3D (warehouse.world trích từ map_kho_that)
2. Robot: Spawn robot thật Mecanum tại trạm sạc HOME (x=0.0m, y=0.0m, yaw=0.0)
3. Nav2: Hệ thống tự hành Nav2 (AMCL, Smac/NavFn Planner, MPPI/DWB Controller, v=0.35 m/s)
4. RViz2: Giao diện trực quan 2D/3D (Bản đồ, Laser, TF, Quỹ đạo, Camera)
5. Định vị tự động: Auto Initial Pose tại trạm HOME (0.0, 0.0) cho AMCL
"""

import importlib.util
import os

def _detect_ws_root() -> str:
    _env = os.environ.get("REAL_ROBOTICS_WS", "").strip()
    if _env and os.path.isdir(_env):
        return _env
    _cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        if os.path.isdir(os.path.join(_cur, "src", "reald_robotics_real")) or os.path.isdir(
            os.path.join(_cur, "install", "reald_robotics_real")
        ):
            return _cur
        _par = os.path.dirname(_cur)
        if _par == _cur:
            break
        _cur = _par
    return os.path.expanduser("~/Real_robotics")


_WS_ROOT = _detect_ws_root()

import re
import subprocess
import time as _time
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    AppendEnvironmentVariable,
    SetEnvironmentVariable,
    TimerAction,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _kill_stale_gazebo(context, *args, **kwargs):
    subprocess.run(["pkill", "-9", "gzserver"], capture_output=True)
    subprocess.run(["pkill", "-9", "gzclient"], capture_output=True)
    subprocess.run(["pkill", "-f", "uvicorn.*wh_web.app"], capture_output=True)
    _time.sleep(0.5)
    return []


def _prepare_random_boxes(context, *args, **kwargs):
    do_rand = LaunchConfiguration("randomize_boxes").perform(context).strip().lower()
    if do_rand not in ("true", "1", "yes"):
        return []
    seed_str = LaunchConfiguration("box_seed").perform(context).strip()
    try:
        seed_val = int(seed_str)
        seed = None if seed_val < 0 else seed_val
    except ValueError:
        seed = None

    pkg_share = get_package_share_directory("reald_robotics_sim")
    pkg_prefix = os.path.abspath(os.path.join(pkg_share, "..", ".."))
    candidates = [
        f"{_WS_ROOT}/src/reald_robotics_sim/scripts/randomize_boxes.py",
        os.path.join(pkg_prefix, "lib", "reald_robotics_sim", "randomize_boxes.py"),
    ]
    script_path = next((p for p in candidates if os.path.isfile(p)), None)
    if not script_path:
        return []

    spec = importlib.util.spec_from_file_location("randomize_boxes", script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    prof_cfg = LaunchConfiguration("map_profile").perform(context).strip().lower()
    world_cfg = LaunchConfiguration("world").perform(context).strip()
    is_room = prof_cfg in ("room", "sim_room", "real_room", "phong_rieng", "map_phong_rieng") or ("phong_rieng" in world_cfg)
    target_world_name = "warehouse_phong_rieng.world" if is_room else "warehouse.world"
    base_candidates = (
        [world_cfg] if (world_cfg and ("phong_rieng" in world_cfg) == is_room) else []
    ) + [
        os.path.join(pkg_share, "worlds", target_world_name),
        *(mod.ROOM_WORLD_PATHS if is_room else mod.DEFAULT_WORLD_PATHS),
    ]
    w_paths = []
    for p in base_candidates:
        rp = os.path.realpath(p)
        if os.path.isfile(rp) and rp not in w_paths:
            w_paths.append(rp)
    layout = mod.randomize_world(
        count=4,
        seed=seed,
        allowed_tiers=["t1", "t2"],
        world_paths=w_paths,
        map_profile="room" if is_room else "lab",
    )
    prof_lbl = "Map Phòng Riêng" if is_room else "Map Phòng Lab"
    print(f"[sim_robot.launch] [{prof_lbl}] Đã xếp ngẫu nhiên {len(layout)} hộp hàng trơn lên Tầng 1 & Tầng 2 (1 Kệ IN 2×2 & 1 Kệ Lưu Kho 2×2, 2 Kệ OUT 1×1 trống).")
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory("reald_robotics_sim")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")

    # Đường dẫn tài nguyên mô phỏng (Lab & Phòng Riêng)
    world_file = os.path.join(pkg_share, "worlds", "warehouse.world")
    room_world_file = os.path.join(pkg_share, "worlds", "warehouse_phong_rieng.world")
    models_dir = os.path.join(pkg_share, "models")
    textures_dir = os.path.join(models_dir, "aruco_tags", "materials", "textures")

    # URDF và cấu hình
    xacro_file = os.path.join(pkg_share, "urdf", "real_robot.urdf.xacro")
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()

    clean_xml = re.sub(r"<\?xml.*?\?>", "", robot_desc, flags=re.DOTALL).strip()
    clean_xml = re.sub(r"<!--.*?-->", "", clean_xml, flags=re.DOTALL).strip()

    nav2_params_file = os.path.join(pkg_share, "config", "nav2_params.yaml")
    default_map = os.path.join(pkg_share, "maps", "map_kho_that.yaml")
    room_map = os.path.join(pkg_share, "maps", "map_phong_rieng.yaml")
    default_rviz = os.path.join(pkg_share, "config", "rviz_nav2.rviz")

    # Đăng ký biến môi trường Gazebo Resource Path & Model Path
    home_models = os.path.expanduser("~/.gazebo/models")
    extra_model_dirs = [
        home_models,
        models_dir,
        pkg_share,
        f"{_WS_ROOT}/src",
        f"{_WS_ROOT}/install/reald_robotics_sim/share",
        os.path.expanduser("~/RB_warehouse_ws/src"),
        os.path.expanduser("~/RB_warehouse_ws/install/reald_robotics/share"),
    ]

    current_resource_path = os.environ.get("GAZEBO_RESOURCE_PATH", "")
    resource_paths = ["/usr/share/gazebo-11"]
    for d in extra_model_dirs:
        if os.path.isdir(d) and d not in resource_paths:
            resource_paths.append(d)
    if textures_dir and os.path.isdir(textures_dir) and textures_dir not in resource_paths:
        resource_paths.append(textures_dir)
    if current_resource_path:
        for p in current_resource_path.split(":"):
            if p and p not in resource_paths:
                resource_paths.append(p)
    new_resource_path = ":".join(resource_paths)

    set_resource_path = SetEnvironmentVariable(
        "GAZEBO_RESOURCE_PATH", new_resource_path
    )

    current_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    model_paths = []
    for d in extra_model_dirs:
        if os.path.isdir(d) and d not in model_paths:
            model_paths.append(d)
    if current_model_path:
        for p in current_model_path.split(":"):
            if p and p not in model_paths:
                model_paths.append(p)
    new_model_path = ":".join(model_paths)

    set_model_path = SetEnvironmentVariable(
        "GAZEBO_MODEL_PATH", new_model_path
    )

    # Launch Arguments
    map_profile_arg = DeclareLaunchArgument(
        "map_profile",
        default_value="lab",
        description="Chọn hồ sơ bản đồ mô phỏng: 'lab' (Map Phòng Lab) hoặc 'room' (Map Phòng Riêng)",
    )
    default_world_expr = PythonExpression([
        "'", room_world_file, "' if '", LaunchConfiguration("map_profile"),
        "'.strip().lower() in ('room', 'sim_room', 'real_room', 'phong_rieng', 'map_phong_rieng') else '",
        world_file, "'"
    ])
    default_map_expr = PythonExpression([
        "'", room_map, "' if '", LaunchConfiguration("map_profile"),
        "'.strip().lower() in ('room', 'sim_room', 'real_room', 'phong_rieng', 'map_phong_rieng') else '",
        default_map, "'"
    ])
    default_home_yaw_expr = PythonExpression([
        "'0.1745' if '", LaunchConfiguration("map_profile"),
        "'.strip().lower() in ('room', 'sim_room', 'real_room', 'phong_rieng', 'map_phong_rieng') else '0.0'"
    ])
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=default_world_expr,
        description="Đường dẫn file .world cho Gazebo",
    )
    gui_arg = DeclareLaunchArgument("gui", default_value="true", description="Mở giao diện Gazebo")
    map_arg = DeclareLaunchArgument("map", default_value=default_map_expr, description="Bản đồ kho .yaml")
    rviz_arg = DeclareLaunchArgument("use_rviz", default_value="false", description="Bật RViz2 (mặc định tắt vì đã có Web Dashboard + Gazebo 3D, giúp mượt khung hình)")
    arm_arg = DeclareLaunchArgument(
        "arm", default_value="true",
        description="Bật nhận diện ArUco + node cánh tay gắp hộp (/arm/command)",
    )
    randomize_arg = DeclareLaunchArgument(
        "randomize_boxes", default_value="false",
        description="Xếp ngẫu nhiên các hộp hàng ArUco trên các tầng/ô kệ khi khởi chạy (mặc định false để giữ tồn kho chuẩn)",
    )
    box_seed_arg = DeclareLaunchArgument(
        "box_seed", default_value="-1",
        description="Seed ngẫu nhiên cố định (-1 = ngẫu nhiên hoàn toàn)",
    )
    web_arg = DeclareLaunchArgument(
        "web", default_value="true",
        description="Tự động khởi động giao diện điều khiển Web Dashboard (wh_web)",
    )
    web_port_arg = DeclareLaunchArgument(
        "web_port", default_value="8000",
        description="Cổng HTTP cho Web Dashboard",
    )

    # Khởi động Web Dashboard (wh_web)
    web_launch_file = os.path.join(get_package_share_directory("wh_web"), "launch", "web.launch.py")
    web_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(web_launch_file),
        condition=IfCondition(LaunchConfiguration("web")),
        launch_arguments={
            "port": LaunchConfiguration("web_port"),
            "use_sim_time": "true",
            "map": LaunchConfiguration("map"),
        }.items(),
    )

    # =========================================================================
    # 1. GAZEBO SERVER & CLIENT
    # =========================================================================
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py")
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "verbose": "true",
        }.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    # =========================================================================
    # 2. SPAWN ROBOT & STATE PUBLISHER
    # =========================================================================
    spawn_robot_node = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "reald_robot",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.001",
            "-Y", default_home_yaw_expr,
        ],
        output="screen",
    )

    spawn_robot = TimerAction(
        period=2.5,
        actions=[spawn_robot_node],
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": clean_xml,
            "use_sim_time": True,
        }],
    )

    # Tự động phát Initial Pose tại trạm HOME (0.0, 0.0, yaw khớp map thực) cho AMCL (sau khi spawn ổn định)
    auto_initial_pose_node = Node(
        package="reald_robotics_sim",
        executable="auto_initial_pose.py",
        name="auto_initial_pose",
        output="screen",
        parameters=[{
            "x": 0.0,
            "y": 0.0,
            "yaw": ParameterValue(default_home_yaw_expr, value_type=float),
            "use_sim_time": True,
        }],
    )

    # =========================================================================
    # 3. NAV2 NAVIGATION STACK
    # =========================================================================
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
        parameters=[
            nav2_params_file,
            {
                "yaml_filename": LaunchConfiguration("map"),
                "use_sim_time": True,
            },
        ],
    )

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            nav2_params_file,
            {
                "use_sim_time": True,
                "initial_pose.yaw": ParameterValue(default_home_yaw_expr, value_type=float),
            },
        ],
    )

    controller_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[
            nav2_params_file,
            {"use_sim_time": True},
        ],
        remappings=[("cmd_vel", "cmd_vel_nav2_unused")],
    )

    planner_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[
            nav2_params_file,
            {"use_sim_time": True},
        ],
    )

    behavior_node = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[
            nav2_params_file,
            {"use_sim_time": True},
        ],
        remappings=[("cmd_vel", "cmd_vel_nav2_unused")],
    )

    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            nav2_params_file,
            {"use_sim_time": True},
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
        package="reald_robotics_sim",
        executable="cardinal_navigator_node.py",
        name="cardinal_navigator_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "max_linear_speed": 0.35,
        }],
    )

    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": lifecycle_nodes,
        }],
    )

    # =========================================================================
    # 4. RVIZ2 GIÁM SÁT TRỰC QUAN
    # =========================================================================
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": True}],
    )

    # =========================================================================
    # 5. CÁNH TAY GẮP HỘP: nhận diện ArUco bằng camera + node điều khiển tay
    # =========================================================================
    aruco_node = Node(
        package="reald_robotics_sim",
        executable="aruco_detector_node.py",
        name="aruco_detector_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "show_gui": False,
            "marker_size": 0.03214,
        }],
    )
    arm_node = Node(
        package="reald_robotics_sim",
        executable="arm_pick_node.py",
        name="arm_pick_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # Đợi spawn_entity kết thúc + 2s để Gazebo/Ogre ổn định rồi mới khởi chạy Nav2 & arm
    post_spawn_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_node,
            on_exit=[
                TimerAction(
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
                ),
                TimerAction(
                    period=2.2,
                    actions=[auto_initial_pose_node],
                ),
                TimerAction(
                    period=3.5,
                    actions=[aruco_node, arm_node],
                    condition=IfCondition(LaunchConfiguration("arm")),
                ),
            ],
        )
    )

    return LaunchDescription([
        OpaqueFunction(function=_kill_stale_gazebo),
        set_resource_path,
        set_model_path,
        map_profile_arg,
        world_arg,
        gui_arg,
        map_arg,
        rviz_arg,
        arm_arg,
        randomize_arg,
        box_seed_arg,
        web_arg,
        web_port_arg,
        OpaqueFunction(function=_prepare_random_boxes),
        gzserver_cmd,
        gzclient_cmd,
        spawn_robot,
        rsp_node,
        post_spawn_handler,
        rviz_node,
        web_cmd,
    ])

