#!/usr/bin/env python3
"""web.launch.py – Khởi động Web Server cục bộ phục vụ quản lý kho (Bài 8.5).

Tự động cấu hình PYTHONPATH để đảm bảo import thành công module 'wh_web.app'
ngay cả khi chưa source install/setup.bash ở terminal hiện tại.
"""

import os
import socket
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _is_port_open(port_int: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.3)
        return s.connect_ex(("127.0.0.1", port_int)) == 0


def _launch_web_server(context, *args, **kwargs):
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    candidate_roots = [
        os.path.abspath(os.path.join(launch_dir, "..", "..", "..", "..")),
        os.path.abspath(os.path.join(launch_dir, "..", "..", "..")),
        os.path.abspath(os.path.join(launch_dir, "..", "..")),
    ]
    ws_root = next(
        (r for r in candidate_roots if os.path.isdir(os.path.join(r, "src")) or os.path.isdir(os.path.join(r, "install"))),
        candidate_roots[0],
    )

    py_ver = f"python{sys.version_info.major}.{sys.version_info.minor}"
    candidate_paths = [
        os.path.join(ws_root, "src", "wh_web"),
        os.path.join(ws_root, "src", "wh_task_manager"),
        os.path.join(ws_root, "src", "wh_interfaces"),
        os.path.join(ws_root, "install", "wh_web", "local", "lib", py_ver, "dist-packages"),
        os.path.join(ws_root, "install", "wh_task_manager", "local", "lib", py_ver, "dist-packages"),
        os.path.join(ws_root, "install", "wh_interfaces", "local", "lib", py_ver, "dist-packages"),
        "/opt/ros/humble/local/lib/python3.10/dist-packages",
        "/opt/ros/humble/lib/python3.10/site-packages",
    ]

    valid_paths = [p for p in candidate_paths if os.path.exists(p)]
    env = dict(os.environ)
    curr_pp = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = (":".join(valid_paths) + (":" + curr_pp if curr_pp else ""))
    env["USE_SIM_TIME"] = LaunchConfiguration("use_sim_time").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context).strip()
    if map_yaml:
        env["MAP_YAML_PATH"] = map_yaml
    port = LaunchConfiguration("port").perform(context)
    try:
        if _is_port_open(int(port)):
            return [LogInfo(msg=f"[wh_web] Web Dashboard đang chạy sẵn trên cổng {port} — giữ nguyên server hiện tại.")]
    except Exception:
        pass

    web_server_proc = ExecuteProcess(
        cmd=[sys.executable, "-m", "uvicorn", "wh_web.app:app", "--host", "0.0.0.0", "--port", port],
        env=env,
        output="screen",
    )
    return [web_server_proc]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8000", description="Cổng HTTP/WebSocket cho wh_web"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="Đồng bộ sim time trong ROS 2"),
        DeclareLaunchArgument("map", default_value="", description="Đường dẫn file bản đồ .yaml tùy chọn (vd: map_kho_that.yaml)"),
        OpaqueFunction(function=_launch_web_server),
    ])
