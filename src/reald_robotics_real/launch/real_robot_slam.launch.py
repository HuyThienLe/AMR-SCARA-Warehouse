#!/usr/bin/env python3
"""real_robot_slam.launch.py – Khởi chạy trọn gói quét bản đồ SLAM thực tế cho Robot Mecanum thật.

Tích hợp đầy đủ:
  1. Robot State Publisher (URDF chuẩn xe thật real_robot.urdf.xacro)
  2. ESP32 Driver Node (Động học Mecanum chuẩn theo firmware main.cpp: r=0.034m, L=0.154m, CPR riêng 4 bánh, IMU MPU6050)
  3. Tự động dò giao thức cổng USB giữa RPLidar A1M8 (0xA5 0x5A) và ESP32 (STAT,) -> không bao giờ nhầm cổng
  4. RPLidar A1M8 Launcher (tự reset cứng chống timeout) + Bộ lọc khử nhiễu chống méo góc xoay (/scan_raw -> /scan)
  5. SLAM Toolbox (online_async) dựng bản đồ /map thời gian thực (tự tối ưu cho Raspberry Pi 4)
  6. Camera USB 2D (tự động nhận diện /dev/video*, nhẹ cho Pi 4)
  7. RViz2 (tự động tắt trên Pi 4 Server không màn hình, bật trên Laptop)

Cách chạy trên Raspberry Pi 4:
  ros2 launch reald_robotics_real real_robot_slam.launch.py
"""

import glob
import os
import platform
import subprocess
import time

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_raspberry_pi() -> bool:
    try:
        with open("/sys/firmware/devicetree/base/model", "r", errors="ignore") as f:
            if "raspberry pi" in f.read().lower():
                return True
    except Exception:
        pass
    return platform.machine().lower() in ("aarch64", "armv7l", "arm64")


def _get_tty_driver(port: str) -> str:
    try:
        real_tty = os.path.basename(os.path.realpath(port))
        drv_link = f"/sys/class/tty/{real_tty}/device/driver"
        if os.path.exists(drv_link):
            return os.path.basename(os.path.realpath(drv_link)).lower()
        uevent_file = f"/sys/class/tty/{real_tty}/device/uevent"
        if os.path.exists(uevent_file):
            with open(uevent_file, "r", errors="ignore") as f:
                for line in f:
                    if line.startswith("DRIVER="):
                        return line.split("=", 1)[1].strip().lower()
    except Exception:
        pass
    return ""


def _probe_port_protocol(port: str):
    """Phân biệt chính xác 3 thiết bị phần cứng: RPLidar A1M8, ESP32 Mecanum và Arduino Mega 2560 SCARA (datn.ino)."""
    try:
        subprocess.run(["stty", "-F", port, "-hupcl"], check=False, timeout=1.0)
    except Exception:
        pass

    try:
        import serial
    except ImportError:
        return ("unknown", 0)

    def _classify_text(raw_bytes: bytes) -> str:
        if b"STAT," in raw_bytes:
            return "esp32"
        if b"LIM " in raw_bytes or b"POS X=" in raw_bytes or b"SCARA" in raw_bytes:
            return "scara"
        return ""

    for baud in (115200, 256000):
        ser = None
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.35
            ser.dtr = False
            ser.rts = False
            ser.open()
            time.sleep(0.22)

            waiting = ser.in_waiting
            if waiting > 0:
                raw_in = ser.read(min(waiting, 256))
                role = _classify_text(raw_in)
                if role:
                    ser.close()
                    return (role, 115200)

            # Ở 115200 baud: gửi lệnh 'l' (chỉ đọc công tắc hành trình trong datn.ino, KHÔNG làm quay động cơ)
            if baud == 115200:
                ser.reset_input_buffer()
                ser.write(b"l\n")
                time.sleep(0.18)
                resp_l = ser.read(ser.in_waiting or 128)
                role = _classify_text(resp_l)
                if role:
                    ser.close()
                    return (role, 115200)

            # Kiểm tra gói GET_DEVICE_INFO của RPLidar (0xA5 0x50 -> 0xA5 0x5A)
            ser.write(b"\xa5\x25")
            time.sleep(0.05)
            ser.reset_input_buffer()
            ser.write(b"\xa5\x50")
            resp = ser.read(27)
            if b"\xa5\x5a" in resp:
                ser.reset_input_buffer()
                try:
                    ser.dtr = False
                except Exception:
                    pass
                ser.close()
                return ("lidar", baud)
            role = _classify_text(resp)
            if role:
                ser.close()
                return (role, 115200)
            ser.close()
        except Exception:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
    return ("unknown", 0)


def _detect_ports(
    req_lidar_port: str,
    req_esp_port: str,
    req_scara_port: str = "auto",
    default_baud: int = 115200,
):
    usb_ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))

    extra_devs = []
    for p in (req_lidar_port, req_esp_port, req_scara_port):
        if p and p not in ("auto", "none") and os.path.exists(p):
            extra_devs.append(p)

    for dev in usb_ports + extra_devs + glob.glob("/dev/video*"):
        if os.path.exists(dev) and not os.access(dev, os.R_OK | os.W_OK):
            try:
                subprocess.run(["sudo", "-n", "chmod", "666", dev], check=False, timeout=2.0)
            except Exception:
                pass

    lidar_port = req_lidar_port if req_lidar_port != "auto" else None
    lidar_baud = default_baud
    esp_port = req_esp_port if req_esp_port != "auto" else None
    scara_port = req_scara_port if req_scara_port != "auto" else None
    details = []

    pinned_real = {
        os.path.realpath(p)
        for p in (lidar_port, esp_port, scara_port)
        if p and p != "none" and os.path.exists(p)
    }
    free_ports = [p for p in usb_ports if os.path.realpath(p) not in pinned_real]

    # Nhánh nhanh khi chỉ có đúng 2 thiết bị (1 CP2102 LiDAR + 1 CH340 ESP32, chưa cắm Mega 2560)
    ch34_free = [p for p in free_ports if "ch34" in _get_tty_driver(p)]
    acm_free = [p for p in free_ports if "acm" in _get_tty_driver(p)]
    cp210_free = [p for p in free_ports if "cp210" in _get_tty_driver(p)]

    if (
        len(free_ports) <= 2
        and len(ch34_free) == 1
        and len(acm_free) == 0
        and esp_port is None
        and lidar_port is None
        and len(cp210_free) >= 1
    ):
        esp_port = ch34_free[0]
        lidar_port = cp210_free[0]
        details.append(f"{esp_port}[{_get_tty_driver(esp_port)} -> ESP32]")
        details.append(f"{lidar_port}[{_get_tty_driver(lidar_port)} -> LIDAR]")
    else:
        for p in free_ports:
            drv = _get_tty_driver(p)
            role, baud = _probe_port_protocol(p)
            details.append(f"{p}[{drv or 'usb'} -> {role.upper()}]")
            if role == "lidar" and lidar_port is None:
                lidar_port = p
                if baud > 0:
                    lidar_baud = baud
            elif role == "esp32" and esp_port is None:
                esp_port = p
            elif role == "scara" and scara_port is None:
                scara_port = p

    used = {
        os.path.realpath(p)
        for p in (lidar_port, esp_port, scara_port)
        if p and p not in ("auto", "none") and os.path.exists(p)
    }

    # Fallback an toàn 1: Gán LiDAR (ưu tiên CP2102, KHÔNG BAO GIỜ gán CH340/ACM cho LiDAR)
    if lidar_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            drv = _get_tty_driver(p)
            if rp not in used and "cp210" in drv:
                lidar_port = p
                used.add(rp)
                break
    if lidar_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            drv = _get_tty_driver(p)
            if rp not in used and "ch34" not in drv and "acm" not in drv:
                lidar_port = p
                used.add(rp)
                break

    # Fallback an toàn 2: Gán Arduino Mega SCARA (ưu tiên cổng /dev/ttyACM* ATmega16U2)
    if scara_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            drv = _get_tty_driver(p)
            if rp not in used and ("acm" in drv or p.startswith("/dev/ttyACM")):
                scara_port = p
                used.add(rp)
                break

    # Fallback an toàn 3: Gán ESP32 (ưu tiên CH340 hoặc cổng còn lại)
    if esp_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            drv = _get_tty_driver(p)
            if rp not in used and ("ch34" in drv or "cp210" in drv):
                esp_port = p
                used.add(rp)
                break
    if esp_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            if rp not in used:
                esp_port = p
                used.add(rp)
                break

    # Fallback an toàn 4: Nếu vẫn còn cổng dư chưa dùng (vd Mega clone dùng CH340), gán cho SCARA
    if scara_port is None:
        for p in free_ports:
            rp = os.path.realpath(p)
            if rp not in used:
                scara_port = p
                used.add(rp)
                break

    final_lidar = lidar_port or "auto"
    final_esp = esp_port or "none"
    final_scara = scara_port or "auto"
    summary = ", ".join(details) if details else "Chưa phát hiện cổng /dev/ttyUSB* hoặc /dev/ttyACM*"
    return final_lidar, final_esp, final_scara, lidar_baud, summary


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("reald_robotics_real")
    xacro_file = os.path.join(pkg_share, "urdf", "real_robot.urdf.xacro")
    slam_params_file = os.path.join(pkg_share, "config", "slam_toolbox_real_lidar.yaml")
    ekf_config_file = os.path.join(pkg_share, "config", "ekf.yaml")
    rviz_config_file = os.path.join(pkg_share, "config", "lidar_slam.rviz")

    robot_desc = xacro.process_file(xacro_file).toxml()

    lidar_port_arg = LaunchConfiguration("lidar_port").perform(context).strip()
    esp_port_arg = LaunchConfiguration("esp_port").perform(context).strip()
    scara_port_arg = LaunchConfiguration("scara_port").perform(context).strip()
    scara_baud_arg = int(LaunchConfiguration("scara_baud").perform(context))
    enable_scara = LaunchConfiguration("enable_scara").perform(context).strip().lower() == "true"
    auto_home_arm = LaunchConfiguration("auto_home_arm").perform(context).strip().lower() == "true"
    lidar_baud_arg = int(LaunchConfiguration("lidar_baud").perform(context))
    frame_id = LaunchConfiguration("frame_id").perform(context).strip()
    scan_mode = LaunchConfiguration("scan_mode").perform(context).strip()
    lidar_yaw = LaunchConfiguration("lidar_yaw").perform(context).strip()
    conn_type = LaunchConfiguration("connection_type").perform(context).strip()
    udp_ip = LaunchConfiguration("udp_ip").perform(context).strip()
    udp_port = int(LaunchConfiguration("udp_port").perform(context))
    roller_pattern = LaunchConfiguration("roller_pattern").perform(context).strip().lower()
    use_ekf = LaunchConfiguration("use_ekf").perform(context).strip().lower() == "true"
    run_slam_arg = LaunchConfiguration("run_slam").perform(context).strip().lower()
    enable_camera_arg = LaunchConfiguration("enable_camera").perform(context).strip().lower()
    open_rviz_arg = LaunchConfiguration("open_rviz").perform(context).strip().lower()

    is_pi = _is_raspberry_pi()
    # Mặc định trên Pi 4: chạy chế độ Cầu Nối Siêu Nhẹ (chỉ ESP32 + LiDAR + SCARA Mega 2560 + TF),
    # đẩy Nav2/SLAM/Web sang Laptop để phản hồi tức thì & không nghẽn WiFi!
    enable_slam = (not is_pi) if run_slam_arg == "auto" else (run_slam_arg == "true")
    enable_camera = True if enable_camera_arg == "auto" else (enable_camera_arg == "true")
    enable_rviz = (not is_pi) if open_rviz_arg == "auto" else (open_rviz_arg == "true")

    resolved_lidar, resolved_esp, resolved_scara, resolved_baud, usb_summary = _detect_ports(
        lidar_port_arg,
        esp_port_arg,
        scara_port_arg if enable_scara else "none",
        lidar_baud_arg,
    )

    esp_excludes = ",".join(
        p for p in (resolved_lidar, resolved_scara) if p and p not in ("auto", "none")
    )
    scara_excludes = ",".join(
        p for p in (resolved_lidar, resolved_esp) if p and p not in ("auto", "none")
    )

    mode_desc = (
        "Raspberry Pi 4 (CẦU NỐI SIÊU NHẸ -> Nav2/Web chạy trên Laptop!)"
        if (is_pi and not enable_slam)
        else ("Raspberry Pi 4 (Độc lập + SLAM trên Pi)" if is_pi else "Laptop/PC (All-in-One)")
    )
    info_msg = LogInfo(
        msg=(
            f"\n============================================================\n"
            f"  [REALD ROBOTICS - REAL HARDWARE BRIDGE & SLAM]\n"
            f"  - Nền tảng          : {mode_desc}\n"
            f"  - USB phát hiện     : {usb_summary}\n"
            f"  - RPLidar A1M8      : {resolved_lidar} ({resolved_baud} baud, frame='{frame_id}', yaw={lidar_yaw})\n"
            f"  - ESP32 Mecanum     : mode='{conn_type}', serial='{resolved_esp}', UDP={udp_ip}:{udp_port}, pattern='{roller_pattern}'\n"
            f"  - SCARA Mega 2560   : {'BẬT' if (enable_scara and resolved_scara != 'none') else 'TẮT'} (port='{resolved_scara}', {scara_baud_arg} baud, datn.ino T1/T2)\n"
            f"  - Odometry TF       : {'EKF (robot_localization)' if use_ekf else 'Trực tiếp từ ESP32 (90% IMU + 10% Encoder + ZUPT)'}\n"
            f"  - SLAM tại chỗ      : {'BẬT' if enable_slam else 'TẮT (chạy trên Laptop)'} | Camera 2D: {'BẬT' if enable_camera else 'TẮT'} | RViz2: {'BẬT' if enable_rviz else 'TẮT'}\n"
            f"============================================================"
        )
    )

    # 1. Robot State Publisher
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
    )

    # 2. ESP32 Base Driver (Thông số khớp 100% firmware esp32_mecanum_pid/src/main.cpp)
    esp32_node = Node(
        package="reald_robotics_real",
        executable="esp32_driver_node.py",
        name="esp32_driver_node",
        output="screen",
        parameters=[{
            "connection_type": conn_type,
            "serial_port": resolved_esp,
            "exclude_port": esp_excludes,
            "baud_rate": 115200,
            "udp_ip": udp_ip,
            "udp_port": udp_port,
            "wheel_radius": 0.034,
            "half_wheelbase": 0.054,
            "half_trackwidth": 0.130,
            "encoder_cpr": 897.25,
            "wheel_cpr": [893.8, 900.2, 897.6, 897.4],
            "roller_pattern": roller_pattern,
            "publish_tf": (not use_ekf),
            "use_sim_time": False,
        }],
    )

    # 3. Static TF lidar_link -> laser
    tf_lidar_laser = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_lidar_laser",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--yaw", lidar_yaw,
            "--pitch", "0.0",
            "--roll", "0.0",
            "--frame-id", "lidar_link",
            "--child-frame-id", frame_id,
        ],
    )

    # 4. RPLidar A1M8 Launcher (Reset cứng + xuất /scan_raw)
    rplidar_node = Node(
        package="reald_robotics_real",
        executable="rplidar_launcher.py",
        name="rplidar_launcher",
        output="screen",
        arguments=[
            str(resolved_lidar),
            str(resolved_baud),
            str(frame_id),
            str(scan_mode),
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    # 5. Bộ lọc khử nhiễu & chống méo khi xoay (/scan_raw -> /scan)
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
            "max_angular_vel_for_scan": 0.22,
            "rotation_settle_sec": 0.20,
            "stamp_offset_sec": -0.05,
        }],
    )

    # 6. SLAM Toolbox (online_async)
    slam_overrides = (
        {
            "resolution": 0.05,
            "map_update_interval": 1.5,
            "throttle_scans": 2,
            "minimum_time_interval": 0.4,
            "minimum_travel_distance": 0.08,
            "minimum_travel_heading": 0.08,
        }
        if is_pi
        else {}
    )
    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params_file, slam_overrides],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    # 7. Camera USB 2D (nén JPEG 640x480 @ 10fps ~2Mbps nhẹ WiFi để nhận diện ArUco trên Laptop)
    camera_node = Node(
        package="reald_robotics_real",
        executable="camera_node.py",
        name="camera_node",
        output="screen",
        parameters=[{
            "device_id": "auto",
            "image_topic": "/camera/image_raw",
            "camera_info_topic": "/camera/camera_info",
            "frame_id": "camera_optical_frame",
            "width": 640,
            "height": 480,
            "fps": 8 if is_pi else 20,
            "publish_compressed": True,
            "publish_raw": (not is_pi),
            "jpeg_quality": 70,
        }],
    )

    # 8. Cánh tay SCARA Arduino Mega 2560 (nối Serial trực tiếp qua Pi 4: /dev/ttyACM0, /dev/ttyUSB*, hoặc /dev/serial0)
    scara_node = Node(
        package="reald_robotics_real",
        executable="scara_arm_node.py",
        name="scara_arm_node",
        output="screen",
        parameters=[{
            "serial_port": resolved_scara,
            "baud_rate": scara_baud_arg,
            "exclude_ports": scara_excludes,
            "auto_home": auto_home_arm,
            "auto_home_before_pick": True,
            "poll_rate_hz": 1.0,
        }],
    )

    actions = [info_msg, rsp_node, esp32_node]
    if enable_scara and resolved_scara != "none":
        actions.append(scara_node)
    if use_ekf:
        actions.append(
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_config_file, {"use_sim_time": False}],
            )
        )
    actions.extend([tf_lidar_laser, rplidar_node])

    if enable_slam:
        actions.append(scan_filter_node)
        if is_pi:
            actions.append(TimerAction(period=4.0, actions=[slam_node]))
        else:
            actions.append(slam_node)

    if enable_camera:
        if is_pi:
            actions.append(TimerAction(period=3.0, actions=[camera_node]))
        else:
            actions.append(camera_node)

    if enable_rviz:
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_slam",
                output="screen",
                arguments=["-d", rviz_config_file],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lidar_port", default_value="auto", description="Cổng USB RPLidar ('auto' hoặc /dev/ttyUSB*)"),
        DeclareLaunchArgument("esp_port", default_value="auto", description="Cổng USB ESP32 ('auto', /dev/ttyUSB*, hoặc 'none')"),
        DeclareLaunchArgument("enable_scara", default_value="true", description="Bật driver cánh tay SCARA Arduino Mega 2560 trên Pi 4 ('true'/'false')"),
        DeclareLaunchArgument("scara_port", default_value="auto", description="Cổng Serial Arduino Mega 2560 ('auto', /dev/ttyACM0, /dev/ttyUSB*, /dev/serial0, hoặc 'none')"),
        DeclareLaunchArgument("scara_baud", default_value="115200", description="Baudrate Arduino Mega 2560 (115200 theo datn.ino)"),
        DeclareLaunchArgument("auto_home_arm", default_value="false", description="Tự động HOME cánh tay SCARA khi khởi chạy"),
        DeclareLaunchArgument("lidar_baud", default_value="115200", description="Baudrate RPLidar A1M8 (115200)"),
        DeclareLaunchArgument("frame_id", default_value="laser", description="Frame ID của LaserScan"),
        DeclareLaunchArgument("scan_mode", default_value="Sensitivity", description="Chế độ quét RPLidar A1M8 ('Sensitivity' 8kHz dày nét gấp 4 lần 'Standard' 2kHz)"),
        DeclareLaunchArgument("lidar_yaw", default_value="3.14159265", description="Góc bù hướng lắp LiDAR (rad, 3.14159265 = 180 độ)"),
        DeclareLaunchArgument("connection_type", default_value="auto", description="Kết nối ESP32: 'auto', 'serial', hoặc 'udp'"),
        DeclareLaunchArgument("udp_ip", default_value="192.168.4.1", description="IP ESP32 khi chạy WiFi UDP"),
        DeclareLaunchArgument("udp_port", default_value="8888", description="Cổng UDP ESP32"),
        DeclareLaunchArgument("roller_pattern", default_value="x", description="Cấu hình con lăn Mecanum: 'x' (vy_sign=+1) hoặc 'o' (vy_sign=-1)"),
        DeclareLaunchArgument("use_ekf", default_value="false", description="Dùng robot_localization EKF thay cho TF trực tiếp từ ESP32"),
        DeclareLaunchArgument("run_slam", default_value="auto", description="Chạy SLAM tại chỗ ('auto': TẮT trên Pi 4 để đẩy sang Laptop, BẬT trên Laptop; hoặc 'true'/'false')"),
        DeclareLaunchArgument("enable_camera", default_value="auto", description="Bật Camera USB 2D ('auto': TẮT trên Pi 4 tránh nghẽn WiFi khi quét map, BẬT trên Laptop; hoặc 'true'/'false')"),
        DeclareLaunchArgument("open_rviz", default_value="auto", description="Mở RViz2 ('auto': tắt trên Pi, bật trên Laptop; hoặc 'true'/'false')"),
        OpaqueFunction(function=_launch_setup),
    ])

