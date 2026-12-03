#!/usr/bin/env python3
"""web_bridge.py – ROS 2 Node làm cầu nối giữa Web Backend và Robot Middleware (Bài 8.1 & 8b).

Các nhiệm vụ chính:
- Lắng nghe /robot_status để cập nhật trạng thái robot thời gian thực (5-10 Hz).
- Lắng nghe /map (QoS TRANSIENT_LOCAL) chuyển đổi OccupancyGrid thành PNG trực tiếp trong bộ nhớ (Bài 8b.2).
- Biến đổi điểm LiDAR (/scan) sang hệ tọa độ map qua TF buffer với tần số 5 Hz (Bài 8b.4).
- Ghi nhận quỹ đạo di chuyển (trail) và đường đi Nav2 (/plan) (Bài 8b.3).
- Điều khiển Teleop (/cmd_vel_teleop) kèm cơ chế Watchdog an toàn (ngắt sau 0.3s không có lệnh) (Bài 8b.5).
- Tích hợp các service lưu bản đồ SLAM (SaveMap, SerializePoseGraph, Clear) (Bài 8b.5).
- Đẩy dữ liệu ra ngoài cho WebSocket thông qua callback thread-safe.
"""

import importlib.util
import math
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

import time
import threading
import xml.etree.ElementTree as ET
from typing import Optional, Callable, Dict, Any, Tuple, List

import numpy as np
import cv2
import yaml

# Đảm bảo cấu hình DDS và ROS_DOMAIN_ID đồng bộ
if "ROS_DOMAIN_ID" not in os.environ:
    os.environ["ROS_DOMAIN_ID"] = "0"
os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
import json
from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool, Empty, String, Int32, Float32
from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import Pose, Twist, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
try:
    from nav2_msgs.srv import LoadMap, ClearEntireCostmap
    HAS_NAV2_MAP_SRVS = True
except ImportError:
    LoadMap = None
    ClearEntireCostmap = None
    HAS_NAV2_MAP_SRVS = False
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan, Image, CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from cv_bridge import CvBridge
import tf2_ros

try:
    from gazebo_msgs.msg import ModelStates, EntityState
    from gazebo_msgs.srv import SetEntityState, SpawnEntity, DeleteEntity
    HAS_GAZEBO_MSGS = True
except ImportError:
    ModelStates = None
    EntityState = None
    SetEntityState = None
    SpawnEntity = None
    DeleteEntity = None
    HAS_GAZEBO_MSGS = False

from wh_interfaces.msg import RobotStatus, TagArray, TagDetection
from wh_interfaces.srv import SubmitTask, CancelTask
from slam_toolbox.srv import SaveMap, SerializePoseGraph, Clear
from wh_task_manager.inventory_db import InventoryDB


def make_placeholder_frame(text: str) -> bytes:
    """Sinh ảnh frame placeholder khi chưa nhận luồng camera."""
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    img[:] = (20, 24, 32)
    cv2.rectangle(img, (2, 2), (317, 237), (0, 210, 255), 1)
    cv2.putText(img, text, (20, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 210, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "Waiting for video stream...", (20, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (140, 160, 180), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img)
    return buf.tobytes() if ok else b""


def grid_to_png(msg: OccupancyGrid) -> bytes:
    """Chuyển đổi OccupancyGrid sang ảnh xám PNG chuẩn (Bài 8b.2)."""
    h = msg.info.height
    w = msg.info.width
    if h == 0 or w == 0 or len(msg.data) != h * w:
        return b""

    a = np.array(msg.data, dtype=np.int8).reshape(h, w)
    img = np.full(a.shape, 128, dtype=np.uint8)  # chưa biết (-1) = xám (128)
    img[a == 0] = 255                            # ô trống (0) = trắng (255)
    img[a >= 65] = 0                             # vật cản (>=65) = đen (0)
    img = np.flipud(img)                         # ROS: gốc ở dưới-trái; Ảnh: gốc ở trên-trái

    ok, buf = cv2.imencode(".png", img)
    return buf.tobytes() if ok else b""


def costmap_to_rgba_png(msg: OccupancyGrid) -> bytes:
    """Chuyển OccupancyGrid costmap sang PNG RGBA theo bảng màu RViz2 Costmap."""
    h = msg.info.height
    w = msg.info.width
    if h == 0 or w == 0 or len(msg.data) != h * w:
        return b""

    a = np.array(msg.data, dtype=np.int16).reshape(h, w)
    bgra = np.zeros((h, w, 4), dtype=np.uint8)

    # 22..98: Vùng lạm phát mềm gọn gàng (bỏ qua nhiễu cost thấp <22 tránh che kín lối đi trên Web)
    infl = (a >= 22) & (a < 99)
    if np.any(infl):
        t = (a[infl].astype(np.float32) - 22.0) / 76.0
        bgra[infl, 0] = (235.0 * (1.0 - 0.55 * t)).astype(np.uint8)
        bgra[infl, 1] = (120.0 * (1.0 - t)).astype(np.uint8)
        bgra[infl, 2] = (220.0 * t).astype(np.uint8)
        bgra[infl, 3] = (22.0 + 82.0 * t).astype(np.uint8)

    # 99: Viền cận vật cản (Cyan mảnh)
    insc = a == 99
    if np.any(insc):
        bgra[insc] = [240, 220, 40, 145]

    # 100: Vật cản chết (Magenta gọn)
    lethal = a >= 100
    if np.any(lethal):
        bgra[lethal] = [235, 35, 220, 185]

    bgra = np.flipud(bgra)
    ok, buf = cv2.imencode(".png", bgra)
    return buf.tobytes() if ok else b""


class WebBridge(Node):
    """Cầu nối giữa ROS 2 và FastAPI."""

    def __init__(
        self,
        db: InventoryDB,
        push_callback: Optional[Callable[[Dict[str, Any]], None]] = None,
    ):
        use_sim_env = os.environ.get("USE_SIM_TIME", "true").strip().lower() in ("1", "true", "yes")
        super().__init__(
            "web_bridge_node",
            parameter_overrides=[
                rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, use_sim_env)
            ]
        )
        self.db = db
        self.push_callback = push_callback
        self.cbg = ReentrantCallbackGroup()
        self.use_sim_time = use_sim_env

        # Trạng thái robot (đồng bộ HOME = (0.0, 0.0, 0.0) cho cả robot thật và mô phỏng Gazebo)
        init_x = 0.0
        init_y = 0.0
        self.latest_status: Dict[str, Any] = {
            "x": init_x,
            "y": init_y,
            "yaw": 0.00,
            "state": "IDLE",
            "task_id": 0,
            "slot_id": "",
            "battery_pct": 100.0,
            "holding_box": False,
            "held_box_tag": 0,
            "last_error": "",
            "linear_speed": 0.0,
            "angular_speed": 0.0,
            "is_estopped": False,
            "is_enabled": True,
            "arm_status": "IDLE",
            "attached_box": "",
            "arm_joints": [0.000, -1.8918, 1.9647, 0.48, -0.48],
            "localized": False,
        }
        self.prev_state = "IDLE"
        self.prev_last_error = ""
        self.active_task_id = 0
        self.last_push_time = 0.0
        self.is_estopped = False
        self.is_robot_enabled = True
        self.is_navigating_home = False
        self.is_localized = False
        self.live_box_poses: Dict[str, Tuple[float, float, float, float]] = {}
        self.arm_status_seq = 0
        self.arm_status_text = "IDLE"
        self.attached_box_name = ""
        self.scara_state: Dict[str, Any] = {
            "connected": False,
            "port": "",
            "status": "DISCONNECTED",
            "is_homing": False,
            "is_picking": False,
            "is_moving": False,
            "holding_box": False,
            "active_tier": 0,
            "homed": {"x": False, "y": False, "z": False},
            "pos_deg_mm": {"x": 0.0, "y": 0.0, "z": 0.0},
            "steps": {"x": 0, "y": 0, "z": 0},
            "cart_mm": {"x": 0.0, "y": 0.0, "z": 0.0},
            "limits": {"x": 0, "y": 0, "z": 0, "zmax": 0},
            "last_zmax_mm": None,
            "last_error": "",
        }
        self.last_scara_state_time = 0.0
        self._last_scara_push_time = 0.0
        self._last_scara_sig = ""
        self.odom_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_odom_time: float = 0.0
        self._nav_goal_lock = threading.Lock()
        self._active_nav_gh = None
        self.lock = threading.Lock()

        # Chế độ vận hành: "navigation" | "mapping"
        self.current_mode = "navigation"

        # Bản đồ sống (Live Map) — khởi tạo seed theo timestamp để tab trình duyệt đang mở luôn nạp lại ảnh sau khi restart server
        self._version_seed = int(time.time() * 10) % 1_000_000_000
        self.map_version = 0
        self.live_map_png: Optional[bytes] = None
        self.live_map_meta: Dict[str, Any] = {
            "version": 0,
            "width": 0,
            "height": 0,
            "resolution": 0.025,
            "origin_x": 0.0,
            "origin_y": 0.0,
        }
        self.last_map_time = 0.0

        # Lớp LiDAR scan & Quỹ đạo & Đường đi
        self.last_scan_time = 0.0
        self.trail: List[List[float]] = []
        self.last_trail_x = -999.0
        self.last_trail_y = -999.0
        self.path_points: List[List[float]] = []
        self.astar_points: List[List[float]] = []
        self.local_plan_points: List[List[float]] = []
        self.costmap_png: Optional[bytes] = None
        self.costmap_meta: Dict[str, Any] = {
            "version": 0,
            "width": 0,
            "height": 0,
            "resolution": 0.05,
            "origin_x": -4.0,
            "origin_y": -2.5,
        }
        self.last_costmap_time: float = 0.0
        self.last_scan_time: float = 0.0
        self.last_scan_sector_time: float = 0.0
        self.scan_sectors: Dict[str, float] = {
            "front": 9.9,
            "back": 9.9,
            "left": 9.9,
            "right": 9.9,
        }
        self.last_teleop_warn_time: float = 0.0
        self.last_robot_push_time: float = 0.0
        self.last_debug_img_time: float = 0.0
        self.dock_frame_seq: int = 0
        self.hand_frame_seq: int = 0

        # Teleop Watchdog
        self.last_teleop_time = 0.0
        self.is_teleop_active = False

        # TF2 Buffer
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # QoS Latched (TRANSIENT_LOCAL + RELIABLE, depth 1)
        qos_latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # ── 1. Subscribers ───────────────────────────────────────────────────
        self.sub_status = self.create_subscription(
            RobotStatus,
            "/robot_status",
            self.cb_robot_status,
            10,
            callback_group=self.cbg,
        )
        self.sub_cmd_vel = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cb_cmd_vel,
            10,
            callback_group=self.cbg,
        )
        self.sub_mode = self.create_subscription(
            String,
            "/wh/mode",
            self.cb_mode,
            qos_latched,
            callback_group=self.cbg,
        )
        self.sub_map = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.cb_map,
            qos_latched,
            callback_group=self.cbg,
        )
        self.sub_global_costmap = self.create_subscription(
            OccupancyGrid,
            "/global_costmap/costmap",
            self.cb_global_costmap,
            qos_latched,
            callback_group=self.cbg,
        )
        self.sub_scan = self.create_subscription(
            LaserScan,
            "/scan",
            self.cb_scan,
            10,
            callback_group=self.cbg,
        )
        self.sub_plan = self.create_subscription(
            Path,
            "/plan",
            self.cb_plan,
            10,
            callback_group=self.cbg,
        )
        self.sub_transformed_plan = self.create_subscription(
            Path,
            "/transformed_global_plan",
            self.cb_plan,
            10,
            callback_group=self.cbg,
        )
        self.sub_astar_path = self.create_subscription(
            Path,
            "/astar_path",
            self.cb_astar_path,
            10,
            callback_group=self.cbg,
        )
        self.sub_local_plan = self.create_subscription(
            Path,
            "/local_plan",
            self.cb_local_plan,
            10,
            callback_group=self.cbg,
        )

        # ── 1b. Camera & Vision Subscriptions ────────────────────────────────
        self.bridge = CvBridge()
        self.latest_dock_jpeg: Optional[bytes] = None
        self.latest_hand_jpeg: Optional[bytes] = None
        self.last_dock_img_time = 0.0
        self.last_hand_img_time = 0.0
        self.dock_tags_detected: List[Dict[str, Any]] = []
        self.hand_tags_detected: List[Dict[str, Any]] = []

        qos_cam = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        qos_cam_best_effort = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.sub_dock_debug = self.create_subscription(
            Image, "/vision/debug_dock", self.cb_dock_debug_image, qos_cam, callback_group=self.cbg
        )
        self.sub_aruco_debug = self.create_subscription(
            Image, "/camera/aruco_debug", self.cb_dock_debug_image, qos_cam, callback_group=self.cbg
        )
        self.sub_dock_raw = self.create_subscription(
            Image, "/dock_camera/image_raw", self.cb_dock_raw_image, qos_cam, callback_group=self.cbg
        )
        self.sub_front_camera = self.create_subscription(
            Image, "/camera/image_raw", self.cb_dock_raw_image, qos_cam, callback_group=self.cbg
        )
        self.sub_front_camera_compressed = self.create_subscription(
            CompressedImage,
            "/camera/image_raw/compressed",
            self.cb_dock_compressed_image,
            qos_cam_best_effort,
            callback_group=self.cbg,
        )
        self.sub_detected_tags_json = self.create_subscription(
            String, "/vision/detected_tags", self.cb_detected_tags_json, 10, callback_group=self.cbg
        )
        self.sub_arm_status = self.create_subscription(
            String, "/arm/status", self.cb_arm_status, 10, callback_group=self.cbg
        )
        self.sub_scara_state = self.create_subscription(
            String, "/scara/state", self.cb_scara_state, 10, callback_group=self.cbg
        )
        self.sub_joint_states = self.create_subscription(
            JointState, "/joint_states", self.cb_joint_states, 10, callback_group=self.cbg
        )
        self.sub_scara_joint_states = self.create_subscription(
            JointState, "/scara/joint_states", self.cb_scara_joint_states, 10, callback_group=self.cbg
        )
        self.pub_scara_js = self.create_publisher(JointState, "/scara/joint_states", 10)
        self._virtual_arm_override: bool = False
        self._virtual_arm_joints: List[float] = [0.000, -1.8918, 1.9647, 0.48, -0.48]
        self._last_real_scara_js_time: float = 0.0
        self._gazebo_model_names: set = set()
        self._detected_gazebo_world: Optional[str] = None
        self._last_gazebo_seen_t: float = 0.0
        self._gazebo_swap_lock = threading.Lock()
        if HAS_GAZEBO_MSGS:
            self.sub_model_states = self.create_subscription(
                ModelStates, "/gazebo/model_states", self.cb_model_states, 5, callback_group=self.cbg
            )
            self.cli_set_entity = self.create_client(
                SetEntityState, "/gazebo/set_entity_state", callback_group=self.cbg
            )
            self.cli_spawn_entity = self.create_client(
                SpawnEntity, "/spawn_entity", callback_group=self.cbg
            ) if SpawnEntity is not None else None
            self.cli_delete_entity = self.create_client(
                DeleteEntity, "/delete_entity", callback_group=self.cbg
            ) if DeleteEntity is not None else None
        else:
            self.cli_set_entity = None
            self.cli_spawn_entity = None
            self.cli_delete_entity = None
        self.sub_hand_debug = self.create_subscription(
            Image, "/vision/debug_hand", self.cb_hand_debug_image, 5, callback_group=self.cbg
        )
        self.sub_hand_raw = self.create_subscription(
            Image, "/hand_camera/image_raw", self.cb_hand_raw_image, 5, callback_group=self.cbg
        )
        self.sub_vision_tags = self.create_subscription(
            TagArray, "/vision/tags", self.cb_vision_tags, 10, callback_group=self.cbg
        )
        self.sub_obstacle = self.create_subscription(
            PoseStamped, "/dynamic_obstacle/pose", self.cb_obstacle_pose, 10, callback_group=self.cbg
        )
        self.last_robot_seen = 0.0
        self.sub_odom = self.create_subscription(
            Odometry, "/odom", self.cb_odom, 10, callback_group=self.cbg
        )
        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.cb_amcl_pose, 10, callback_group=self.cbg
        )

        # ── 2. Publishers & Action Client ─────────────────────────────────────
        self.pub_estop = self.create_publisher(Bool, "/estop", 10)
        self.pub_estop_reset = self.create_publisher(Empty, "/estop_reset", 10)
        self.pub_goal_pose = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.pub_target_tag_id = self.create_publisher(Int32, "/target_tag_id", 10)
        self.pub_teleop = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_arm_traj = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.pub_arm_cmd = self.create_publisher(String, "/arm/command", 10)
        self.pub_initial_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        # Điều phối ArUco Auto-Align theo từng kệ trong chu trình Lấy & Chuyển Hàng
        self.pub_aruco_align_enable = self.create_publisher(Bool, "/aruco_align/enable", 10)
        self.pub_aruco_align_tid = self.create_publisher(Int32, "/aruco_align/target_id", 10)
        self.pub_aruco_align_dist = self.create_publisher(Float32, "/aruco_align/target_distance", 10)
        self.aruco_align_status: Dict[str, Any] = {}
        self.last_aruco_align_time: float = 0.0
        self.sub_aruco_align_status = self.create_subscription(
            String, "/aruco_align/status", self.cb_aruco_align_status, 10, callback_group=self.cbg
        )
        self.nav_action_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self.cbg
        )

        # ── 3. Timers ────────────────────────────────────────────────────────
        self.timer_watchdog = self.create_timer(0.1, self.teleop_watchdog)
        self.has_tf_pose = False
        self._last_teleop_home_cmd_time = 0.0
        # Luồng riêng 50 Hz cho pose: không bị nghẽn bởi callback scan/costmap/camera nặng
        self._pose_thread_run = True
        self._pose_thread = threading.Thread(target=self._pose_loop, daemon=True)
        self._pose_thread.start()

        # Tự động theo dõi thay đổi tồn kho (giao dịch nhập/xuất kho)
        self.last_tx_id = 0
        try:
            cur = self.db.conn.cursor()
            cur.execute("SELECT max(id) FROM transactions;")
            row = cur.fetchone()
            self.last_tx_id = row[0] if (row and row[0] is not None) else 0
        except Exception:
            self.last_tx_id = 0
        self.timer_inventory = self.create_timer(1.0, self._check_inventory_update, callback_group=self.cbg)

        # ── 4. Service Clients ───────────────────────────────────────────────
        self.cli_submit = self.create_client(
            SubmitTask,
            "/wh/submit_task",
            callback_group=self.cbg,
        )
        self.cli_cancel = self.create_client(
            CancelTask,
            "/wh/cancel_task",
            callback_group=self.cbg,
        )
        self.cli_save_map = self.create_client(
            SaveMap,
            "/slam_toolbox/save_map",
            callback_group=self.cbg,
        )
        self.cli_serialize_map = self.create_client(
            SerializePoseGraph,
            "/slam_toolbox/serialize_map",
            callback_group=self.cbg,
        )
        self.cli_clear_slam = self.create_client(
            Clear,
            "/slam_toolbox/clear",
            callback_group=self.cbg,
        )
        self.cli_gripper = self.create_client(
            SetBool,
            "/gripper/switch",
            callback_group=self.cbg,
        )
        self.cli_clear_out = self.create_client(
            Trigger,
            "/wh/clear_station_out",
            callback_group=self.cbg,
        )
        self.cli_replenish_in = self.create_client(
            Trigger,
            "/wh/replenish_station_in",
            callback_group=self.cbg,
        )
        # SCARA Real-Robot Trigger Services (scara_arm_node.py / datn.ino)
        self.scara_clients = {
            "home": self.create_client(Trigger, "/scara/home", callback_group=self.cbg),
            "home_x": self.create_client(Trigger, "/scara/home_x", callback_group=self.cbg),
            "home_y": self.create_client(Trigger, "/scara/home_y", callback_group=self.cbg),
            "home_z": self.create_client(Trigger, "/scara/home_z", callback_group=self.cbg),
            "pick_t1": self.create_client(Trigger, "/scara/pick_t1", callback_group=self.cbg),
            "pick_t2": self.create_client(Trigger, "/scara/pick_t2", callback_group=self.cbg),
            "place_t1": self.create_client(Trigger, "/scara/place_t1", callback_group=self.cbg),
            "place_t2": self.create_client(Trigger, "/scara/place_t2", callback_group=self.cbg),
            "extend_pick_t1": self.create_client(Trigger, "/scara/extend_pick_t1", callback_group=self.cbg),
            "extend_pick_t2": self.create_client(Trigger, "/scara/extend_pick_t2", callback_group=self.cbg),
            "grip_t1": self.create_client(Trigger, "/scara/grip_t1", callback_group=self.cbg),
            "grip_t2": self.create_client(Trigger, "/scara/grip_t2", callback_group=self.cbg),
            "extend_place_t1": self.create_client(Trigger, "/scara/extend_place_t1", callback_group=self.cbg),
            "extend_place_t2": self.create_client(Trigger, "/scara/extend_place_t2", callback_group=self.cbg),
            "release_t1": self.create_client(Trigger, "/scara/release_t1", callback_group=self.cbg),
            "release_t2": self.create_client(Trigger, "/scara/release_t2", callback_group=self.cbg),
            "retract_home": self.create_client(Trigger, "/scara/retract_home", callback_group=self.cbg),
            "gripper_open": self.create_client(Trigger, "/scara/gripper_open", callback_group=self.cbg),
            "gripper_close": self.create_client(Trigger, "/scara/gripper_close", callback_group=self.cbg),
            "enable": self.create_client(Trigger, "/scara/enable", callback_group=self.cbg),
            "disable": self.create_client(Trigger, "/scara/disable", callback_group=self.cbg),
            "stop": self.create_client(Trigger, "/scara/stop", callback_group=self.cbg),
        }
        if HAS_NAV2_MAP_SRVS:
            self.cli_load_map = self.create_client(
                LoadMap,
                "/map_server/load_map",
                callback_group=self.cbg,
            )
            self.cli_clear_global_costmap = self.create_client(
                ClearEntireCostmap,
                "/global_costmap/clear_entirely_global_costmap",
                callback_group=self.cbg,
            )
            self.cli_clear_local_costmap = self.create_client(
                ClearEntireCostmap,
                "/local_costmap/clear_entirely_local_costmap",
                callback_group=self.cbg,
            )
        else:
            self.cli_load_map = None
            self.cli_clear_global_costmap = None
            self.cli_clear_local_costmap = None

        self.get_logger().info("WebBridge node (Vision & Arm Enhanced) khởi động thành công.")

    def _make_goal_pose(self, x: float, y: float, yaw: float = 0.0) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def clear_paths(self):
        """Xóa sạch vết di chuyển (trail) và các đường quỹ đạo (/plan, /astar_path, /local_plan) sau khi đi xong."""
        with self.lock:
            self.trail = []
            self.last_trail_x = -999.0
            self.last_trail_y = -999.0
            self.path_points = []
            self.astar_points = []
            self.local_plan_points = []
        self.push("trail", {"points": []})
        self.push("path", {"points": []})
        self.push("astar_path", {"points": []})
        self.push("local_plan", {"points": []})

    def send_nav_goal(self, x: float, y: float, yaw: float = 0.0, move_arm: bool = True):
        """Gửi tọa độ mục tiêu tới Nav2 / NavigateToPose."""
        if move_arm and not self.attached_box_name:
            self.send_arm_command("home", silent=True)
        self.clear_paths()
        self._is_navigating_active = True
        pose_msg = self._make_goal_pose(x, y, yaw)
        if self.nav_action_client.server_is_ready():
            goal = NavigateToPose.Goal()
            goal.pose = pose_msg
            fut = self.nav_action_client.send_goal_async(goal)

            def _on_goal(f):
                try:
                    gh = f.result()
                    if gh and gh.accepted:
                        with self._nav_goal_lock:
                            self._active_nav_gh = gh

                        def _on_res(_rf):
                            with self._nav_goal_lock:
                                if self._active_nav_gh is gh:
                                    self._active_nav_gh = None
                            self._is_navigating_active = False
                            self.clear_paths()

                        gh.get_result_async().add_done_callback(_on_res)
                    else:
                        self._is_navigating_active = False
                        self.clear_paths()
                except Exception:
                    self._is_navigating_active = False

            fut.add_done_callback(_on_goal)
        else:
            self.pub_goal_pose.publish(pose_msg)
        self.get_logger().info(f"[Goal] Đã gửi Goal Pose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

    def cancel_navigation(self):
        """Hủy mục tiêu di chuyển Nav2 đang chạy, tắt căn ArUco, xóa đường đi và dừng xe."""
        self.set_aruco_align_enabled(False)
        self._is_navigating_active = False
        with self._nav_goal_lock:
            gh = self._active_nav_gh
            self._active_nav_gh = None
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
        stop_cmd = Twist()
        self.pub_teleop.publish(stop_cmd)
        self.clear_paths()

    def navigate_and_wait(
        self,
        x: float,
        y: float,
        yaw: float = 0.0,
        timeout_s: float = 65.0,
        cancel_event: Optional[threading.Event] = None,
        move_arm: bool = True,
        aruco_handoff_dist_m: float = 0.0,
        home_handoff_dist_m: float = 0.0,
    ) -> Tuple[bool, str]:
        self.clear_paths()
        self._is_navigating_active = True
        try:
            return self._navigate_and_wait_impl(
                x, y, yaw, timeout_s=timeout_s, cancel_event=cancel_event,
                move_arm=move_arm, aruco_handoff_dist_m=aruco_handoff_dist_m,
                home_handoff_dist_m=home_handoff_dist_m,
            )
        finally:
            self._is_navigating_active = False
            self.clear_paths()

    def navigate_home_and_dock(
        self,
        hx: float,
        hy: float,
        hyaw: float = 0.0,
        timeout_s: float = 65.0,
        cancel_event: Optional[threading.Event] = None,
        move_arm: bool = True,
    ) -> Tuple[bool, str]:
        """Điều hướng về HOME kèm tự bắt kẹt (handoff) và căn chỉnh tinh khép kín đúng tâm (hx, hy) + đúng góc hyaw."""
        self.is_navigating_home = True
        try:
            ok, reason = self.navigate_and_wait(
                hx,
                hy,
                hyaw,
                timeout_s=timeout_s,
                cancel_event=cancel_event,
                move_arm=move_arm,
                home_handoff_dist_m=0.28,
            )
            if self.is_estopped or (cancel_event and cancel_event.is_set()):
                return False, reason
            if ok:
                return self.fine_dock_home(hx, hy, hyaw, cancel_event=cancel_event)
            # Nếu Nav2 dừng lỗi ngay sát vùng HOME (<= 0.38m) -> vẫn cứu căn tinh vào chuẩn HOME!
            with self.lock:
                has_tf = bool(self.has_tf_pose)
                rx = float(self.latest_status.get("x", 0.0))
                ry = float(self.latest_status.get("y", 0.0))
            if has_tf and math.hypot(hx - rx, hy - ry) <= 0.38:
                return self.fine_dock_home(hx, hy, hyaw, cancel_event=cancel_event)
            return ok, reason
        finally:
            self.is_navigating_home = False

    def fine_dock_home(
        self,
        hx: float,
        hy: float,
        hyaw: float = 0.0,
        cancel_event: Optional[threading.Event] = None,
    ) -> Tuple[bool, str]:
        """Căn chỉnh tinh khép kín (Map TF + LiDAR an toàn) tại trạm HOME khi Nav2 dừng lệch/ì:
        1) Nếu lệch tâm > 4cm (và <= 42cm): quay hướng ngắn nhất (tiến hoặc lùi) vào đúng tâm (hx, hy) ±3cm.
        2) Xoay dứt khoát (0.92 rad/s trên xe thật phá ma sát tĩnh L298N, hoặc P-control mượt ở mô phỏng) về chuẩn hyaw ±3.5°.
        """
        def _wrap(a: float) -> float:
            return math.atan2(math.sin(a), math.cos(a))

        def _read_pose() -> Tuple[bool, float, float, float]:
            with self.lock:
                return (
                    bool(self.has_tf_pose),
                    float(self.latest_status.get("x", 0.0)),
                    float(self.latest_status.get("y", 0.0)),
                    float(self.latest_status.get("yaw", 0.0)),
                )

        def _stop_now():
            for _ in range(2):
                self.pub_teleop.publish(Twist())
                time.sleep(0.025)

        has_tf, rx, ry, ryaw = _read_pose()
        if not has_tf:
            return True, "Đã về tới HOME"
        dist0 = math.hypot(hx - rx, hy - ry)
        yaw_err0 = _wrap(hyaw - ryaw)
        pos_tol = 0.030 if self.use_sim_time else 0.038
        yaw_tol = 0.040 if self.use_sim_time else 0.065  # ~2.3° sim, ~3.7° real
        if dist0 <= pos_tol and abs(yaw_err0) <= yaw_tol:
            return True, f"Đã về chuẩn HOME (lệch {dist0*100:.1f}cm, {math.degrees(yaw_err0):+.1f}°)"
        if dist0 > 0.42:
            return False, f"Còn cách HOME {dist0*100:.0f}cm (quá xa để căn tinh)"

        is_real = not self.use_sim_time
        self.get_logger().info(
            f"[HOME-DOCK] Căn tinh vào chuẩn HOME ({hx:.2f}, {hy:.2f}, {math.degrees(hyaw):.1f}°) "
            f"từ lệch {dist0*100:.1f}cm, góc {math.degrees(yaw_err0):+.1f}°..."
        )
        try:
            # ── PHA 1: Căn tâm vị trí (hx, hy) nếu lệch > 4.0cm ───────────────
            if dist0 > (0.032 if self.use_sim_time else 0.042):
                ang_to_home = math.atan2(hy - ry, hx - rx)
                err_fwd = _wrap(ang_to_home - ryaw)
                err_rev = _wrap(_wrap(ang_to_home + math.pi) - ryaw)
                dir_sign = 1.0 if abs(err_fwd) <= abs(err_rev) else -1.0
                sector_key = "front" if dir_sign > 0.0 else "back"
                aim_yaw = ang_to_home if dir_sign > 0.0 else _wrap(ang_to_home + math.pi)

                with self.lock:
                    scan_fresh = (time.time() - self.last_scan_sector_time) < 1.5
                    clr_dir = float(self.scan_sectors.get(sector_key, 9.9))

                if (not scan_fresh) or clr_dir >= 0.09:
                    # 1a) Xoay mũi (hoặc đuôi nếu lùi ngắn hơn) thẳng về tâm HOME
                    t_aim = time.time()
                    while (time.time() - t_aim) < 2.2:
                        if self.is_estopped or (cancel_event and cancel_event.is_set()):
                            return False, "Đã hủy căn HOME"
                        _, rx, ry, ryaw = _read_pose()
                        err_aim = _wrap(aim_yaw - ryaw)
                        if abs(err_aim) <= (0.08 if self.use_sim_time else 0.14):
                            break
                        tw = Twist()
                        if is_real:
                            tw.angular.z = 0.92 if err_aim > 0.0 else -0.92
                        else:
                            wz_s = max(-0.90, min(0.90, err_aim * 1.8))
                            tw.angular.z = math.copysign(max(0.20, abs(wz_s)), err_aim)
                        self.pub_teleop.publish(tw)
                        time.sleep(0.04)
                    _stop_now()
                    time.sleep(0.12)

                    # 1b) Tiến/lùi thẳng vào tâm HOME (giữ hướng + chống vượt lố)
                    t_drv = time.time()
                    min_dist = dist0
                    while (time.time() - t_drv) < 3.2:
                        if self.is_estopped or (cancel_event and cancel_event.is_set()):
                            return False, "Đã hủy căn HOME"
                        _, rx, ry, ryaw = _read_pose()
                        d_now = math.hypot(hx - rx, hy - ry)
                        if d_now < min_dist:
                            min_dist = d_now
                        if d_now <= (0.025 if self.use_sim_time else 0.032) or d_now > (min_dist + 0.025):
                            break
                        with self.lock:
                            s_fresh = (time.time() - self.last_scan_sector_time) < 1.5
                            s_clr = float(self.scan_sectors.get(sector_key, 9.9))
                        if s_fresh and s_clr < 0.075:
                            break
                        cur_ang = math.atan2(hy - ry, hx - rx)
                        cur_aim = cur_ang if dir_sign > 0.0 else _wrap(cur_ang + math.pi)
                        err_steer = _wrap(cur_aim - ryaw)
                        tw = Twist()
                        spd = 0.095 if is_real else max(0.08, min(0.14, d_now * 1.4))
                        tw.linear.x = dir_sign * spd
                        tw.angular.z = max(-0.35, min(0.35, err_steer * 1.4))
                        self.pub_teleop.publish(tw)
                        time.sleep(0.04)
                    _stop_now()
                    time.sleep(0.14)

            # ── PHA 2: Xoay chuẩn góc hướng hyaw (phá ma sát tĩnh L298N, không bị ì!) ──
            t_yaw = time.time()
            micro_pulses = 0
            while (time.time() - t_yaw) < 3.8:
                if self.is_estopped or (cancel_event and cancel_event.is_set()):
                    return False, "Đã hủy căn HOME"
                _, rx, ry, ryaw = _read_pose()
                yaw_err = _wrap(hyaw - ryaw)
                if abs(yaw_err) <= yaw_tol:
                    break
                if is_real:
                    if abs(yaw_err) > 0.16:
                        # Xoay liên tục dứt khoát + dừng sớm ~3.5° bù quán tính phanh
                        tw = Twist()
                        tw.angular.z = 0.92 if yaw_err > 0.0 else -0.92
                        self.pub_teleop.publish(tw)
                        time.sleep(0.04)
                        _, _, _, ryaw2 = _read_pose()
                        if abs(_wrap(hyaw - ryaw2)) <= 0.10:
                            _stop_now()
                            time.sleep(0.18)
                    else:
                        # Vi chỉnh góc nhỏ 3.7°..9° bằng nhịp xoay ngắn 0.92 rad/s + dừng lấy mẫu
                        if micro_pulses >= 3:
                            break
                        micro_pulses += 1
                        pulse_dur = max(0.08, min(0.16, abs(yaw_err) / 0.85))
                        tw = Twist()
                        tw.angular.z = 0.92 if yaw_err > 0.0 else -0.92
                        t_p = time.time()
                        while (time.time() - t_p) < pulse_dur:
                            if self.is_estopped or (cancel_event and cancel_event.is_set()):
                                return False, "Đã hủy căn HOME"
                            self.pub_teleop.publish(tw)
                            time.sleep(0.03)
                        _stop_now()
                        time.sleep(0.20)
                else:
                    tw = Twist()
                    wz_s = max(-0.90, min(0.90, yaw_err * 1.8))
                    tw.angular.z = math.copysign(max(0.16, abs(wz_s)), yaw_err)
                    self.pub_teleop.publish(tw)
                    time.sleep(0.04)

            _stop_now()
            _, rx, ry, ryaw = _read_pose()
            d_fin = math.hypot(hx - rx, hy - ry)
            y_fin = math.degrees(_wrap(hyaw - ryaw))
            self.get_logger().info(
                f"[HOME-DOCK] Hoàn tất về chuẩn HOME! Lệch tâm={d_fin*100:.1f}cm | Lệch góc={y_fin:+.1f}°"
            )
            return True, f"Đã về chuẩn HOME (lệch {d_fin*100:.1f}cm, góc {y_fin:+.1f}°)"
        finally:
            _stop_now()

    def _navigate_and_wait_impl(
        self,
        x: float,
        y: float,
        yaw: float = 0.0,
        timeout_s: float = 65.0,
        cancel_event: Optional[threading.Event] = None,
        move_arm: bool = True,
        aruco_handoff_dist_m: float = 0.0,
        home_handoff_dist_m: float = 0.0,
    ) -> Tuple[bool, str]:
        """Điều hướng đến (x, y, yaw) qua Action /navigate_to_pose và chờ tới nơi thực sự.
        Nếu aruco_handoff_dist_m > 0: khi xe đã tiến tới gần kệ và đứng kẹt costmap >2.5s
        (hoặc Nav2 abort sát kệ), tự bàn giao luôn cho aruco_align_node thay vì đứng chờ 30s!
        """
        if self.is_estopped:
            return False, "Robot đang E-STOP"
        if move_arm and not self.attached_box_name:
            self.send_arm_command("home", silent=True)

        pose_msg = self._make_goal_pose(x, y, yaw)
        if not self.nav_action_client.wait_for_server(timeout_sec=1.5):
            # Nếu đang chọn chế độ Mô Phỏng trên Web mà chưa bật Nav2/Gazebo -> mô phỏng mượt đường chạy trên Canvas!
            if getattr(self, "active_run_mode", "real") == "sim":
                with self.lock:
                    sx = float(self.latest_status.get("x", 0.0))
                    sy = float(self.latest_status.get("y", 0.0))
                    syaw = float(self.latest_status.get("yaw", 0.0))
                dist_tot = math.hypot(x - sx, y - sy)
                steps = max(8, min(60, int(dist_tot / 0.03) + 6))
                travel_yaw = math.atan2(y - sy, x - sx) if dist_tot > 0.03 else yaw
                with self.lock:
                    self.path_points = [[round(sx + (x - sx) * (k / steps), 3), round(sy + (y - sy) * (k / steps), 3)] for k in range(steps + 1)]
                    self.astar_points = list(self.path_points)
                for k in range(1, steps + 1):
                    if self.is_estopped or (cancel_event and cancel_event.is_set()):
                        return False, "Đã hủy di chuyển"
                    ratio = k / float(steps)
                    cx = sx + (x - sx) * ratio
                    cy = sy + (y - sy) * ratio
                    cyaw = yaw if ratio > 0.82 else travel_yaw
                    with self.lock:
                        self.latest_status["x"] = round(cx, 3)
                        self.latest_status["y"] = round(cy, 3)
                        self.latest_status["yaw"] = round(cyaw, 3)
                        self.odom_pose = (cx, cy, cyaw)
                        self.last_odom_time = time.time()
                        self.trail.append([round(cx, 3), round(cy, 3)])
                        if len(self.trail) > 300:
                            self.trail = self.trail[-300:]
                    self.push("robot", self.get_robot_status())
                    time.sleep(0.05)
                with self.lock:
                    self.path_points = []
                    self.astar_points = []
                self.push("robot", self.get_robot_status())
                return True, "Đã tới đích (Mô phỏng)"

            # Fallback topic /goal_pose + theo dõi TF
            self.pub_goal_pose.publish(pose_msg)
            t0 = time.time()
            while time.time() - t0 < timeout_s:
                if self.is_estopped or (cancel_event and cancel_event.is_set()):
                    self.pub_teleop.publish(Twist())
                    return False, "Đã hủy di chuyển"
                with self.lock:
                    rx = float(self.latest_status.get("x", 0.0))
                    ry = float(self.latest_status.get("y", 0.0))
                if math.hypot(rx - x, ry - y) <= 0.14:
                    return True, "Đã tới đích"
                time.sleep(0.1)
            return False, "Timeout di chuyển"

        goal = NavigateToPose.Goal()
        goal.pose = pose_msg
        gh_fut = self.nav_action_client.send_goal_async(goal)
        t0 = time.time()
        while not gh_fut.done() and (time.time() - t0 < 8.0):
            if self.is_estopped or (cancel_event and cancel_event.is_set()):
                return False, "Đã hủy trước khi gửi goal"
            time.sleep(0.05)
        if not gh_fut.done():
            return False, "Timeout kết nối /navigate_to_pose"
        gh = gh_fut.result()
        if not gh or not gh.accepted:
            return False, "Nav2 từ chối goal"
        with self._nav_goal_lock:
            self._active_nav_gh = gh

        res_fut = gh.get_result_async()
        near_stall_since = 0.0
        last_pose_ref = None
        while time.time() - t0 < timeout_s:
            if self.is_estopped or (cancel_event and cancel_event.is_set()):
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                return False, "Đã hủy di chuyển"
            if res_fut.done():
                res = res_fut.result()
                st = getattr(res, "status", -1)
                with self._nav_goal_lock:
                    if self._active_nav_gh is gh:
                        self._active_nav_gh = None
                if st == GoalStatus.STATUS_SUCCEEDED:
                    return True, "Đã tới đích"
                # Nếu Nav2 dừng sớm nhưng xe đã ở sát HOME -> bàn giao sang căn tinh HOME luôn!
                if home_handoff_dist_m > 0.0:
                    with self.lock:
                        rx = float(self.latest_status.get("x", 0.0))
                        ry = float(self.latest_status.get("y", 0.0))
                    d_goal = math.hypot(rx - x, ry - y)
                    if d_goal <= (home_handoff_dist_m + 0.10):
                        self.get_logger().info(
                            f"[Nav2->HOME] Nav2 kết thúc mã {st} ngay sát HOME (cách {d_goal*100:.0f}cm) -> chuyển sang căn tinh HOME!"
                        )
                        return True, f"Đã tới sát HOME (cách {d_goal*100:.0f}cm) -> căn tinh vào chuẩn"
                # Nếu Nav2 dừng sớm nhưng xe đã ở sát vùng kệ -> bàn giao sang ArUco căn chuẩn luôn!
                if aruco_handoff_dist_m > 0.0:
                    with self.lock:
                        rx = float(self.latest_status.get("x", 0.0))
                        ry = float(self.latest_status.get("y", 0.0))
                        ryaw = float(self.latest_status.get("yaw", 0.0))
                    d_goal = math.hypot(rx - x, ry - y)
                    dyaw = abs(math.atan2(math.sin(ryaw - yaw), math.cos(ryaw - yaw)))
                    if d_goal <= (aruco_handoff_dist_m + 0.12) and dyaw <= 0.90:
                        self.get_logger().info(
                            f"[Nav2->ArUco] Nav2 kết thúc mã {st} ngay sát kệ (cách {d_goal*100:.0f}cm, lệch {math.degrees(dyaw):.0f}°) -> chuyển sang căn ArUco!"
                        )
                        return True, f"Đã vào vùng kệ (cách {d_goal*100:.0f}cm) -> chuyển sang căn ArUco"
                return False, f"Nav2 kết thúc với mã {st}"

            # Theo dõi kẹt cục bộ ngay trước kệ khi có ArUco hậu thuẫn (tránh đứng đóng băng 20-30s)
            if aruco_handoff_dist_m > 0.0 and (time.time() - t0) >= 2.0:
                with self.lock:
                    rx = float(self.latest_status.get("x", 0.0))
                    ry = float(self.latest_status.get("y", 0.0))
                    ryaw = float(self.latest_status.get("yaw", 0.0))
                d_goal = math.hypot(rx - x, ry - y)
                dyaw = abs(math.atan2(math.sin(ryaw - yaw), math.cos(ryaw - yaw)))
                if d_goal <= aruco_handoff_dist_m and dyaw <= 0.45:
                    now_t = time.time()
                    if last_pose_ref is None:
                        last_pose_ref = (rx, ry, ryaw)
                        near_stall_since = now_t
                    else:
                        moved_d = math.hypot(rx - last_pose_ref[0], ry - last_pose_ref[1])
                        moved_a = abs(math.atan2(math.sin(ryaw - last_pose_ref[2]), math.cos(ryaw - last_pose_ref[2])))
                        if moved_d > 0.025 or moved_a > 0.05:
                            last_pose_ref = (rx, ry, ryaw)
                            near_stall_since = now_t
                        elif (now_t - near_stall_since) >= 3.5:
                            try:
                                gh.cancel_goal_async()
                            except Exception:
                                pass
                            with self._nav_goal_lock:
                                if self._active_nav_gh is gh:
                                    self._active_nav_gh = None
                            for _ in range(3):
                                self.pub_teleop.publish(Twist())
                                time.sleep(0.03)
                            self.get_logger().info(
                                f"[Nav2->ArUco] Xe đã đứng ổn định trước kệ >3.5s (cách đích {d_goal*100:.0f}cm, lệch {math.degrees(dyaw):.0f}°) -> bàn giao căn ArUco ngay!"
                            )
                            return True, f"Đã tới trước kệ (cách {d_goal*100:.0f}cm) -> chuyển ngay sang căn ArUco"
                else:
                    last_pose_ref = None
                    near_stall_since = 0.0
            # Theo dõi xe bị ì/kẹt quanh trạm HOME (>2.8s không nhúc nhích trong bán kính home_handoff_dist_m)
            elif home_handoff_dist_m > 0.0 and (time.time() - t0) >= 2.0:
                with self.lock:
                    rx = float(self.latest_status.get("x", 0.0))
                    ry = float(self.latest_status.get("y", 0.0))
                    ryaw = float(self.latest_status.get("yaw", 0.0))
                d_goal = math.hypot(rx - x, ry - y)
                if d_goal <= home_handoff_dist_m:
                    now_t = time.time()
                    if last_pose_ref is None:
                        last_pose_ref = (rx, ry, ryaw)
                        near_stall_since = now_t
                    else:
                        moved_d = math.hypot(rx - last_pose_ref[0], ry - last_pose_ref[1])
                        moved_a = abs(math.atan2(math.sin(ryaw - last_pose_ref[2]), math.cos(ryaw - last_pose_ref[2])))
                        if moved_d > 0.022 or moved_a > 0.05:
                            last_pose_ref = (rx, ry, ryaw)
                            near_stall_since = now_t
                        elif (now_t - near_stall_since) >= 2.8:
                            try:
                                gh.cancel_goal_async()
                            except Exception:
                                pass
                            with self._nav_goal_lock:
                                if self._active_nav_gh is gh:
                                    self._active_nav_gh = None
                            for _ in range(3):
                                self.pub_teleop.publish(Twist())
                                time.sleep(0.03)
                            self.get_logger().info(
                                f"[Nav2->HOME] Xe bị ì >2.8s ngay sát HOME (cách {d_goal*100:.0f}cm) -> bàn giao căn tinh vào chuẩn HOME!"
                            )
                            return True, f"Đã tới sát HOME (cách {d_goal*100:.0f}cm) -> căn tinh vào chuẩn"
                else:
                    last_pose_ref = None
                    near_stall_since = 0.0
            time.sleep(0.1)

        try:
            gh.cancel_goal_async()
        except Exception:
            pass
        if aruco_handoff_dist_m > 0.0:
            with self.lock:
                rx = float(self.latest_status.get("x", 0.0))
                ry = float(self.latest_status.get("y", 0.0))
                ryaw = float(self.latest_status.get("yaw", 0.0))
            d_goal = math.hypot(rx - x, ry - y)
            dyaw = abs(math.atan2(math.sin(ryaw - yaw), math.cos(ryaw - yaw)))
            if d_goal <= (aruco_handoff_dist_m + 0.12) and dyaw <= 0.90:
                return True, f"Xe đã vào vùng kệ (cách {d_goal*100:.0f}cm) -> chuyển sang căn ArUco"
        return False, "Quá thời gian di chuyển (timeout)"

    def drive_straight_distance(
        self,
        dist_m: float,
        speed_mps: float = 0.08,
        cancel_event: Optional[threading.Event] = None,
    ) -> Tuple[bool, str]:
        """Tiến thẳng (+dist_m) hoặc lùi thẳng (-dist_m) chậm, êm theo /odom (tránh giật làm lệch phôi)."""
        if abs(dist_m) < 0.002:
            return True, "Bỏ qua tiến/lùi (0 cm)"
        if self.is_estopped:
            return False, "Robot đang E-STOP"

        spd = max(0.06, abs(float(speed_mps)))
        sign = 1.0 if dist_m > 0.0 else -1.0
        target_abs = abs(dist_m)

        with self.lock:
            self.is_teleop_active = False
            has_odom = (time.time() - self.last_odom_time) < 0.6
            ox0, oy0, oyaw0 = self.odom_pose

        tw = Twist()
        t0 = time.monotonic()
        # Đủ thời gian di chuyển chậm êm nhưng vẫn chặn vọt lố nếu gói /odom WiFi bị trễ
        max_dur = (target_abs / spd) + (2.00 if has_odom else 0.0)
        measured = 0.0
        cur_spd = max(0.06, spd * 0.75)

        while (time.monotonic() - t0) < max_dur:
            if self.is_estopped or (cancel_event is not None and cancel_event.is_set()):
                for _ in range(4):
                    self.pub_teleop.publish(Twist())
                    time.sleep(0.03)
                return False, "Đã dừng khẩn cấp khi xe tiến/lùi"

            elapsed = time.monotonic() - t0
            if has_odom:
                with self.lock:
                    ox, oy, oyaw = self.odom_pose
                proj = (ox - ox0) * math.cos(oyaw0) + (oy - oy0) * math.sin(oyaw0)
                measured = sign * proj
                rem = target_abs - measured
                if rem <= 0.004:
                    break
                # Khởi động mềm 0.20s đầu -> giữ tốc độ chậm đều không giật lệch phôi;
                # chỉ nhích nhẹ tối đa 0.12 m/s nếu sau 0.55s bánh thực sự bị kẹt ma sát tĩnh (<4mm);
                # và giảm tốc êm trong 3cm cuối để dừng chính xác trước hộp.
                if elapsed < 0.20:
                    cur_spd = max(0.06, spd * (0.75 + 0.25 * (elapsed / 0.20)))
                elif elapsed >= 0.55 and measured < 0.004:
                    cur_spd = min(0.12, max(spd * 1.25, 0.10))
                elif rem < 0.030:
                    cur_spd = max(0.06, spd * (0.75 + 0.25 * (rem / 0.030)))
                else:
                    cur_spd = spd
                tw.linear.x = sign * cur_spd
                # Khóa thẳng hướng mũi xe êm bằng IMU (/odom yaw) tránh lắc kẹp đụng lệch phôi
                yaw_err = math.atan2(math.sin(oyaw0 - oyaw), math.cos(oyaw0 - oyaw))
                tw.angular.z = max(-0.25, min(0.25, 1.8 * yaw_err))
            else:
                tw.linear.x = sign * spd
                tw.angular.z = 0.0
                measured = elapsed * spd

            self.pub_teleop.publish(tw)
            time.sleep(0.04)

        # Phanh cứng và chờ khung xe ổn định trước khi đóng/mở kẹp hoặc thu tay
        stop_tw = Twist()
        for _ in range(5):
            self.pub_teleop.publish(stop_tw)
            time.sleep(0.04)
        time.sleep(0.35)
        if has_odom:
            with self.lock:
                ox, oy, _ = self.odom_pose
            measured = sign * ((ox - ox0) * math.cos(oyaw0) + (oy - oy0) * math.sin(oyaw0))

        act_lbl = "tiến vào" if dist_m > 0 else "lùi ra"
        self.get_logger().info(
            f"[Approach] Đã {act_lbl} {measured * 100.0:.1f} cm (mục tiêu {target_abs * 100.0:.1f} cm, odom={'ON' if has_odom else 'TIMED'})"
        )
        return True, f"Đã {act_lbl} {measured * 100.0:.1f} cm"

    def cb_arm_status(self, msg: String):
        text = str(msg.data or "").strip()
        if not text:
            return
        picked_box = None
        with self.lock:
            self.arm_status_seq += 1
            self.arm_status_text = text
            self.latest_status["arm_status"] = text
            if text.startswith("PICKED:"):
                bname = text.split(":", 1)[1].strip()
                self.attached_box_name = bname
                self.latest_status["attached_box"] = bname
                self.latest_status["holding_box"] = True
                try:
                    self.latest_status["held_box_tag"] = int(bname.replace("box_id", ""))
                except Exception:
                    self.latest_status["held_box_tag"] = 0
                picked_box = bname
            elif text.startswith(("PLACED:", "EMPTY:")) or text == "IDLE":
                if text.startswith("PLACED:") or text == "IDLE":
                    self.attached_box_name = ""
                    self.latest_status["attached_box"] = ""
                    self.latest_status["holding_box"] = False
                    self.latest_status["held_box_tag"] = 0
        if picked_box:
            self.record_box_picked(picked_box)
        self.push("arm_status", {
            "status": text,
            "attached_box": self.attached_box_name,
            "joints": self.latest_status.get("arm_joints", []),
        })
        self.push("robot", self.get_robot_status())

    def cb_aruco_align_status(self, msg: String):
        """Nhận trạng thái JSON thời gian thực từ aruco_align_node (/aruco_align/status)."""
        try:
            data = json.loads(str(msg.data or ""))
            if isinstance(data, dict):
                with self.lock:
                    self.aruco_align_status = data
                    self.last_aruco_align_time = time.time()
        except Exception:
            pass

    def set_aruco_align_enabled(self, enabled: bool):
        """Bật/tắt aruco_align_node để tránh tranh chấp /cmd_vel khi Nav2 đang di chuyển hoặc SCARA đang gắp."""
        try:
            m = Bool()
            m.data = bool(enabled)
            self.pub_aruco_align_enable.publish(m)
        except Exception:
            pass

    def align_aruco_and_wait(
        self,
        tag_id: int,
        target_distance: float = 0.15,
        timeout_s: float = 35.0,
        cancel_event: Optional[threading.Event] = None,
        status_cb: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> Tuple[bool, str]:
        """Khóa đúng mã tag_id và chờ aruco_align_node căn xe thẳng & song song (ALIGNED), sau đó tắt align giữ yên /cmd_vel."""
        with self.lock:
            node_alive = (time.time() - self.last_aruco_align_time) < 3.5
        if not node_alive:
            return True, "aruco_align_node chưa bật (bỏ qua căn ArUco, dùng vị trí Nav2)."

        try:
            # 1) Tắt tạm -> đặt đúng Tag ID & cự ly -> bật lại để bắt đầu chu trình căn mới hoàn toàn
            self.set_aruco_align_enabled(False)
            time.sleep(0.12)
            tid_msg = Int32()
            tid_msg.data = int(tag_id)
            self.pub_aruco_align_tid.publish(tid_msg)
            dist_msg = Float32()
            dist_msg.data = float(max(0.15, min(0.60, target_distance)))
            self.pub_aruco_align_dist.publish(dist_msg)
            time.sleep(0.12)
            with self.lock:
                self.aruco_align_status = {}
            self.set_aruco_align_enabled(True)

            t0 = time.time()
            last_cb_t = 0.0
            while time.time() - t0 < timeout_s:
                if self.is_estopped or (cancel_event is not None and cancel_event.is_set()):
                    self.set_aruco_align_enabled(False)
                    return False, "Đã hủy căn chỉnh ArUco theo yêu cầu dừng."
                with self.lock:
                    st = dict(self.aruco_align_status)
                state = str(st.get("state", "IDLE")).upper()
                ready = bool(st.get("ready_for_arm", False))
                locked_id = st.get("locked_tag_id")
                if status_cb and (time.time() - last_cb_t >= 0.5):
                    last_cb_t = time.time()
                    try:
                        status_cb(st)
                    except Exception:
                        pass
                if ready and state == "ALIGNED" and (tag_id < 0 or locked_id == int(tag_id)):
                    self.set_aruco_align_enabled(False)
                    z_cm = (st.get("z_m") or target_distance) * 100.0
                    x_cm = (st.get("x_m") or 0.0) * 100.0
                    yaw_d = st.get("yaw_deg") or 0.0
                    return True, f"Đã căn chuẩn ArUco #{tag_id} (z={z_cm:.1f}cm, x={x_cm:+.1f}cm, yaw={yaw_d:+.1f}°)."
                time.sleep(0.10)

            self.set_aruco_align_enabled(False)
            return False, f"Hết {timeout_s:.0f}s chưa thấy/căn xong mã ArUco #{tag_id}."
        finally:
            self.set_aruco_align_enabled(False)

    def cb_scara_state(self, msg: String):
        """Nhận trạng thái JSON thời gian thực từ scara_arm_node.py (Arduino Mega 2560)."""
        raw = str(msg.data or "").strip()
        if not raw:
            return
        try:
            data = json.loads(raw)
        except Exception:
            return
        if not isinstance(data, dict):
            return

        now = time.time()
        with self.lock:
            self.scara_state.update(data)
            self.last_scara_state_time = now
            if data.get("connected"):
                st = str(data.get("status") or "").strip()
                if st:
                    self.arm_status_text = st
                    self.latest_status["arm_status"] = st
                self.latest_status["holding_box"] = bool(data.get("holding_box", False))

        snapshot = self.get_scara_state()
        sig = f"{snapshot.get('connected')}|{snapshot.get('status')}|{snapshot.get('homed')}|{snapshot.get('holding_box')}|{snapshot.get('limits')}"
        if sig != self._last_scara_sig or (now - self._last_scara_push_time >= 0.4):
            self._last_scara_sig = sig
            self._last_scara_push_time = now
            self.push("scara_state", snapshot)

    def get_scara_state(self) -> Dict[str, Any]:
        """Trả về bản sao trạng thái SCARA phần cứng kèm cờ node_online."""
        with self.lock:
            st = dict(self.scara_state)
            node_online = bool(self.last_scara_state_time > 0.0 and (time.time() - self.last_scara_state_time) < 5.0)
        st["node_online"] = node_online
        if not node_online:
            st["connected"] = False
        return st

    def stop_scara(self) -> Tuple[bool, str]:
        """Dừng khẩn cấp cánh tay SCARA ngay lập tức (/scara/stop + fallback /arm/command '!')."""
        try:
            self.send_arm_command("!", silent=True)
        except Exception:
            pass
        cli = self.scara_clients.get("stop")
        if cli is not None and cli.service_is_ready():
            try:
                fut = cli.call_async(Trigger.Request())
                t0 = time.time()
                while not fut.done() and (time.time() - t0 < 2.0):
                    time.sleep(0.05)
                if fut.done() and fut.result() is not None:
                    res = fut.result()
                    return bool(res.success), str(res.message)
            except Exception as e:
                return False, f"Lỗi gọi /scara/stop: {e}"
        return True, "Đã gửi lệnh dừng khẩn cấp (!) xuống cánh tay SCARA."

    def is_scara_service_ready(self, action: str = "home", wait_sec: float = 0.35) -> bool:
        """Kiểm tra nhanh xem node SCARA thật (scara_arm_node hoặc arm_pick_node) có đang chạy không."""
        cli = self.scara_clients.get(str(action or "home").strip().lower())
        if cli is None:
            return False
        try:
            return bool(cli.wait_for_service(timeout_sec=wait_sec))
        except Exception:
            return False

    def _set_virtual_arm_pose(self, joints: List[float], holding_box: Optional[bool] = None, status_text: Optional[str] = None):
        """Cập nhật góc khớp tay SCARA chế độ test ảo lên Web 2D & /scara/joint_states."""
        j = [round(float(v), 4) for v in joints[:5]]
        with self.lock:
            self._virtual_arm_override = True
            self._virtual_arm_joints = list(j)
            self.latest_status["arm_joints"] = list(j)
            if holding_box is not None:
                self.latest_status["holding_box"] = bool(holding_box)
                self.latest_status["attached_box"] = "virtual_box" if holding_box else ""
                self.attached_box_name = "virtual_box" if holding_box else ""
            if status_text is not None:
                self.arm_status_text = status_text
                self.latest_status["arm_status"] = status_text
        try:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [
                "elevator_joint",
                "shoulder_joint",
                "elbow_joint",
                "gripper_left_joint",
                "gripper_right_joint",
            ]
            js.position = list(j)
            self.pub_scara_js.publish(js)
        except Exception:
            pass
        self.push("arm", {"status": self.arm_status_text, "joints": list(j)})

    def _animate_virtual_arm(
        self,
        target: List[float],
        duration_s: float = 0.9,
        cancel_event: Optional[threading.Event] = None,
        holding_box: Optional[bool] = None,
        status_text: Optional[str] = None,
    ) -> bool:
        with self.lock:
            start = list(self._virtual_arm_joints)
        steps = max(4, int(duration_s / 0.06))
        for i in range(1, steps + 1):
            if self.is_estopped or (cancel_event is not None and cancel_event.is_set()):
                return False
            t = i / float(steps)
            s = t * t * (3.0 - 2.0 * t)
            cur = [start[k] + (target[k] - start[k]) * s for k in range(5)]
            self._set_virtual_arm_pose(cur, holding_box=holding_box, status_text=status_text)
            time.sleep(0.06)
        return True

    def run_virtual_scara_action(
        self,
        action: str,
        cancel_event: Optional[threading.Event] = None,
    ) -> Tuple[bool, str]:
        """Mô phỏng mượt động tác cánh tay SCARA (chuẩn Hình 2 HOME <-> GAP T1/T2 datn.ino)
        khi chưa cắm Arduino Mega 2560 để người dùng vẫn test được toàn bộ bảng Hình 4 trên Web!"""
        act = str(action or "").strip().lower()
        HOME_SH, HOME_EL = -1.8918, 1.9647
        OPEN_G, CLOSE_G = 0.48, 0.21
        Z_T1, Z_T1_LIFT, Z_T1_PLACE_HIGH, Z_T2 = 0.120, 0.128, 0.140, 0.190
        with self.lock:
            cur = list(self._virtual_arm_joints)
            is_hold = bool(self.latest_status.get("holding_box", False))
        g_cur = CLOSE_G if is_hold else OPEN_G

        if act == "stop":
            self._set_virtual_arm_pose(cur, status_text="VIRTUAL_STOPPED")
            return True, "[Chế độ test ảo] Đã dừng thao tác tay SCARA."
        if act in ("enable", "disable"):
            return True, f"[Chế độ test ảo] Đã {'bật' if act == 'enable' else 'tắt'} stepper ảo."
        if act == "gripper_open":
            ok = self._animate_virtual_arm([cur[0], cur[1], cur[2], OPEN_G, -OPEN_G], 0.35, cancel_event, holding_box=False, status_text="VIRTUAL_OPEN")
            return (ok, "[Chế độ test ảo] Đã mở kẹp (70°)." if ok else "Đã hủy.")
        if act == "gripper_close":
            ok = self._animate_virtual_arm([cur[0], cur[1], cur[2], CLOSE_G, -CLOSE_G], 0.35, cancel_event, holding_box=True, status_text="VIRTUAL_CLOSE")
            return (ok, "[Chế độ test ảo] Đã đóng kẹp (160°)." if ok else "Đã hủy.")
        if act in ("home", "home_x", "home_y", "home_z"):
            ok = self._animate_virtual_arm([0.000, HOME_SH, HOME_EL, OPEN_G, -OPEN_G], 0.85, cancel_event, holding_box=False, status_text="HOME (Hình 2)")
            return (ok, "[Chế độ test ảo] Đã đưa tay về HOME chuẩn Hình 2 (sh=-108.4°, el=+112.6°)." if ok else "Đã hủy.")
        if act == "retract_home":
            ok = self._animate_virtual_arm([0.000, HOME_SH, HOME_EL, g_cur, -g_cur], 0.85, cancel_event, holding_box=is_hold, status_text="HOME (Giữ hàng)" if is_hold else "HOME (Hình 2)")
            return (ok, "[Chế độ test ảo] Đã thu tay về HOME chuẩn Hình 2." if ok else "Đã hủy.")
        if act in ("extend_pick_t1", "extend_pick_t2"):
            z_tgt = Z_T2 if act.endswith("t2") else Z_T1
            ok = self._animate_virtual_arm([z_tgt, 0.0, 0.0, OPEN_G, -OPEN_G], 0.85, cancel_event, holding_box=False, status_text=f"DUỖI T{2 if act.endswith('t2') else 1}")
            return (ok, f"[Chế độ test ảo] Đã duỗi tay thẳng +X tại T{2 if act.endswith('t2') else 1} (mở kẹp)." if ok else "Đã hủy.")
        if act in ("grip_t1", "grip_t2"):
            z_tgt = Z_T2 if act.endswith("t2") else Z_T1_LIFT
            ok = self._animate_virtual_arm([z_tgt, 0.0, 0.0, CLOSE_G, -CLOSE_G], 0.45, cancel_event, holding_box=True, status_text=f"GẮP T{2 if act.endswith('t2') else 1}")
            return (ok, f"[Chế độ test ảo] Đã đóng kẹp gắp hàng T{2 if act.endswith('t2') else 1}." if ok else "Đã hủy.")
        if act in ("extend_place_t1", "extend_place_t2"):
            z_tgt = Z_T2 if act.endswith("t2") else Z_T1_PLACE_HIGH
            ok = self._animate_virtual_arm([z_tgt, 0.0, 0.0, CLOSE_G, -CLOSE_G], 0.85, cancel_event, holding_box=True, status_text=f"DUỖI ĐẶT T{2 if act.endswith('t2') else 1}")
            return (ok, f"[Chế độ test ảo] Đã duỗi tay mang hàng ra T{2 if act.endswith('t2') else 1}." if ok else "Đã hủy.")
        if act in ("release_t1", "release_t2"):
            z_tgt = Z_T2 if act.endswith("t2") else Z_T1
            ok = self._animate_virtual_arm([z_tgt, 0.0, 0.0, OPEN_G, -OPEN_G], 0.45, cancel_event, holding_box=False, status_text=f"NHẢ T{2 if act.endswith('t2') else 1}")
            return (ok, f"[Chế độ test ảo] Đã mở kẹp thả hàng T{2 if act.endswith('t2') else 1}." if ok else "Đã hủy.")
        if act in ("pick_t1", "pick_t2"):
            tier = 2 if act.endswith("t2") else 1
            for sub in (f"extend_pick_t{tier}", f"grip_t{tier}", "retract_home"):
                ok, msg = self.run_virtual_scara_action(sub, cancel_event)
                if not ok:
                    return False, msg
            return True, f"[Chế độ test ảo] Hoàn tất chu trình Gắp T{tier} → Thu HOME (Hình 2)."
        if act in ("place_t1", "place_t2"):
            tier = 2 if act.endswith("t2") else 1
            for sub in (f"extend_place_t{tier}", f"release_t{tier}", "retract_home"):
                ok, msg = self.run_virtual_scara_action(sub, cancel_event)
                if not ok:
                    return False, msg
            return True, f"[Chế độ test ảo] Hoàn tất chu trình Đặt T{tier} → Thu HOME (Hình 2)."
        return False, f"Hành động SCARA không hợp lệ: '{action}'"

    def call_scara_service(
        self,
        action: str,
        timeout_s: float = 125.0,
        cancel_event: Optional[threading.Event] = None,
    ) -> Tuple[bool, str]:
        """Gọi đồng bộ service /scara/<action> (std_srvs/Trigger) với hỗ trợ hủy giữa chừng."""
        act = str(action or "").strip().lower()
        if act == "stop":
            return self.stop_scara()

        cli = self.scara_clients.get(act)
        if cli is None:
            return False, f"Hành động SCARA không hợp lệ: '{action}'"

        if not cli.wait_for_service(timeout_sec=2.5):
            return (
                False,
                f"Chưa thấy service /scara/{act} — Hãy bật scara_arm_node.py (hoặc real_pick_system.launch.py) cùng ROS_DOMAIN_ID!",
            )

        fut = cli.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done():
            if self.is_estopped or (cancel_event is not None and cancel_event.is_set()):
                self.stop_scara()
                return False, "Đã hủy thao tác cánh tay SCARA theo yêu cầu dừng."
            if time.time() - t0 > timeout_s:
                self.stop_scara()
                return False, f"Quá thời gian chờ ({timeout_s:.0f}s) cho /scara/{act}."
            time.sleep(0.1)

        try:
            res = fut.result()
            if res is None:
                return False, f"Service /scara/{act} không trả về kết quả."
            return bool(res.success), str(res.message)
        except Exception as e:
            return False, f"Lỗi khi gọi /scara/{act}: {e}"

    def get_real_shelf_directory(self) -> Dict[int, Dict[str, Any]]:
        """Đọc riêng tọa độ kệ theo đúng bản đồ đang chọn trên Web (Lab / Phòng Riêng / Mô phỏng)."""
        cfg_paths = []
        active_tag = getattr(self, "active_tag_yaml_path", "").strip()
        if active_tag:
            cfg_paths.append(active_tag)
        env_map = os.environ.get("MAP_YAML_PATH", "").strip()
        if env_map:
            base = os.path.basename(env_map)
            if base and base not in ("map_kho_that.yaml", "warehouse_map.yaml"):
                stem = os.path.splitext(base)[0]
                cfg_paths.append(
                    f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations_{stem}.yaml"
                )
        cfg_paths.extend([
            f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
            f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/tag_locations.yaml",
        ])
        for p in cfg_paths:
            if os.path.exists(p):
                try:
                    mtime = os.path.getmtime(p)
                    cache = getattr(self, "_real_shelf_dir_cache", None)
                    if cache and cache[0] == p and cache[1] == mtime:
                        return cache[2]
                    with open(p, "r", encoding="utf-8") as f:
                        raw = (yaml.safe_load(f) or {}).get("tags", {}) or {}
                    parsed: Dict[int, Dict[str, Any]] = {}
                    for k, v in raw.items():
                        try:
                            parsed[int(k)] = v
                        except Exception:
                            pass
                    self._real_shelf_dir_cache = (p, mtime, parsed)
                    return parsed
                except Exception:
                    pass
        return {}

    def cb_scara_joint_states(self, msg: JointState):
        """Nhận góc khớp thực tế từ scara_arm_node.py để cập nhật hình tay 2D trên Web."""
        if not msg.name or not msg.position:
            return
        jmap = dict(zip(msg.name, msg.position))
        target_names = [
            "elevator_joint",
            "shoulder_joint",
            "elbow_joint",
            "gripper_left_joint",
            "gripper_right_joint",
        ]
        if any(k in jmap for k in target_names):
            with self.lock:
                cur = list(self.latest_status.get("arm_joints", [0.000, -1.8918, 1.9647, 0.48, -0.48]))
                joints = [
                    round(float(jmap[k]), 4) if (k in jmap and math.isfinite(float(jmap[k]))) else cur[idx]
                    for idx, k in enumerate(target_names)
                ]
                self.latest_status["arm_joints"] = joints
                if not self._virtual_arm_override:
                    self._last_real_scara_js_time = time.time()

    def cb_joint_states(self, msg: JointState):
        if not msg.name or not msg.position:
            return
        jmap = dict(zip(msg.name, msg.position))
        target_names = [
            "elevator_joint",
            "shoulder_joint",
            "elbow_joint",
            "gripper_left_joint",
            "gripper_right_joint",
        ]
        if any(k in jmap for k in target_names):
            raw = [float(jmap.get(k, 0.0)) for k in target_names]
            if not all(math.isfinite(v) for v in raw):
                return
            joints = [round(v, 4) for v in raw]
            with self.lock:
                # Nếu đang chạy mô phỏng tay ảo trên Web (chưa cắm Mega 2560), không để giá trị tĩnh từ Pi 4 ghi đè
                if self._virtual_arm_override and (time.time() - self._last_real_scara_js_time) > 2.0:
                    return
                # Tự động quy đổi góc HOME cũ (1.52, 1.62) từ bản esp32_driver_node cũ trên Pi 4 sang đúng tư thế Hình 2
                if abs(joints[1] - 1.52) < 0.03 and abs(joints[2] - 1.62) < 0.03:
                    joints = [0.000, -1.8918, 1.9647, 0.48, -0.48]
                self.latest_status["arm_joints"] = joints

    def cb_model_states(self, msg):
        now = time.time()
        if now - getattr(self, "_last_model_states_t", 0.0) < 0.08:
            return
        self._last_model_states_t = now
        poses = {}
        names_set = set(msg.name)
        detected_world = None
        for name, p in zip(msg.name, msg.pose):
            if name == "ke_in":
                detected_world = "room" if float(p.position.x) < 1.8 else "lab"
            elif name.startswith("box_id"):
                q = p.orientation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                poses[name] = (
                    round(float(p.position.x), 4),
                    round(float(p.position.y), 4),
                    round(float(p.position.z), 4),
                    round(float(yaw), 4),
                )
        with self.lock:
            self._last_gazebo_seen_t = now
            self._gazebo_model_names = names_set
            if detected_world is not None:
                self._detected_gazebo_world = detected_world
            self.live_box_poses = poses

    def send_arm_command(self, cmd_text: str, silent: bool = False) -> Tuple[bool, str]:
        """Gửi lệnh điều khiển trực tiếp tới ArmPickNode qua topic /arm/command."""
        cmd = str(cmd_text or "").strip()
        if not cmd:
            return False, "Lệnh cánh tay rỗng"
        msg = String()
        msg.data = cmd
        self.pub_arm_cmd.publish(msg)
        if not silent:
            self.get_logger().info(f"[WEB->ARM] Đã gửi lệnh /arm/command: {cmd}")
        return True, f"Đã gửi lệnh tay máy: {cmd}"

    def wait_for_arm_status(
        self,
        expected_prefixes: Tuple[str, ...],
        timeout_s: float = 28.0,
        cancel_event: Optional[threading.Event] = None,
        after_seq: int = 0,
    ) -> Tuple[bool, str]:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            if self.is_estopped or (cancel_event and cancel_event.is_set()):
                return False, "ABORTED"
            with self.lock:
                seq = self.arm_status_seq
                st = self.arm_status_text
            if seq > after_seq and st.startswith(expected_prefixes):
                return True, st
            time.sleep(0.1)
        return False, "TIMEOUT"

    def push(self, msg_type: str, data: Any):
        """Đẩy thông điệp WebSocket dạng {'type': ..., 'data': ...}."""
        if self.push_callback:
            try:
                self.push_callback({"type": msg_type, "data": data})
            except Exception as e:
                self.get_logger().error(f"Lỗi khi push thông điệp WebSocket: {e}")

    # ── Callbacks ────────────────────────────────────────────────────────────
    def cb_cmd_vel(self, msg: Twist):
        with self.lock:
            self.latest_status["linear_speed"] = float(msg.linear.x)
            self.latest_status["angular_speed"] = float(msg.angular.z)

    def cb_mode(self, msg: String):
        val = msg.data.strip().lower()
        if val in ("navigation", "mapping") and val != self.current_mode:
            self.current_mode = val
            self.get_logger().info(f"Chế độ vận hành cập nhật: '{self.current_mode.upper()}'")
            self.push("mode", {"mode": self.current_mode})

    def cb_map(self, msg: OccupancyGrid):
        now = time.time()
        # Nếu người dùng đã chọn rõ bản đồ trên Web (vd map_phong_rieng 127x125) mà map_server cũ chưa đổi kích thước -> bỏ qua gói cũ
        exp_wh = getattr(self, "_expected_map_wh", None)
        if exp_wh and self.current_mode != "mapping":
            if (int(msg.info.width), int(msg.info.height)) != exp_wh:
                return
        # Giới hạn tần suất tối đa 1 lần/giây (Bài 8b.2)
        if now - self.last_map_time < 1.0 and self.map_version > 0:
            return
        self.last_map_time = now

        try:
            png_bytes = grid_to_png(msg)
            if not png_bytes:
                return

            with self.lock:
                self.map_version = max(self.map_version + 1, int(time.time() * 1000))
                self.live_map_png = png_bytes
                self.live_map_meta = {
                    "version": self.map_version,
                    "width": int(msg.info.width),
                    "height": int(msg.info.height),
                    "resolution": float(msg.info.resolution),
                    "origin_x": float(msg.info.origin.position.x),
                    "origin_y": float(msg.info.origin.position.y),
                }
                meta_copy = dict(self.live_map_meta)

            self.push("map_update", meta_copy)
        except Exception as e:
            self.get_logger().warn(f"Lỗi chuyển đổi bản đồ: {e}")

    def cb_global_costmap(self, msg: OccupancyGrid):
        now = time.time()
        exp_wh = getattr(self, "_expected_map_wh", None)
        if exp_wh and (int(msg.info.width), int(msg.info.height)) != exp_wh:
            return
        if now - self.last_costmap_time < 2.0:
            return
        self.last_costmap_time = now
        try:
            png_bytes = costmap_to_rgba_png(msg)
            if not png_bytes:
                return
            with self.lock:
                prev_cm_ver = self.costmap_meta.get("version", 0)
                ver = (prev_cm_ver + 1) if prev_cm_ver > 0 else (self._version_seed + 1)
                self.costmap_png = png_bytes
                self.costmap_meta = {
                    "version": ver,
                    "width": int(msg.info.width),
                    "height": int(msg.info.height),
                    "resolution": float(msg.info.resolution),
                    "origin_x": float(msg.info.origin.position.x),
                    "origin_y": float(msg.info.origin.position.y),
                }
                meta_copy = dict(self.costmap_meta)
            self.push("costmap_update", meta_copy)
        except Exception:
            pass

    def cb_scan(self, msg: LaserScan):
        now = time.time()
        # Cập nhật khoảng hở bề mặt 4 hướng tính TỪ MÉP NGOÀI thân xe + tay kẹp gập HOME (+0.262m bên phải) trong hệ base_footprint
        sectors = {"front": 9.9, "back": 9.9, "left": 9.9, "right": 9.9}
        g_xmax = 0.272 if self.attached_box_name else 0.262
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not (max(0.12, msg.range_min) < r < msg.range_max):
                continue
            ang = math.atan2(
                math.sin(msg.angle_min + i * msg.angle_increment),
                math.cos(msg.angle_min + i * msg.angle_increment),
            )
            # Chuyển từ lidar_link (x = -0.11072, y = +0.00048) sang base_footprint
            xb = float(r) * math.cos(ang) - 0.11072
            yb = float(r) * math.sin(ang) + 0.00048
            if -0.160 <= xb <= 0.125 and -0.125 <= yb <= 0.125:
                continue
            if -0.145 <= yb <= 0.145:
                if xb > 0.125:
                    front_edge = g_xmax if yb <= -0.040 else 0.125
                    sectors["front"] = min(sectors["front"], max(0.0, xb - front_edge))
                elif xb < -0.161:
                    sectors["back"] = min(sectors["back"], max(0.0, -0.161 - xb))
            if -0.165 <= xb <= 0.135 and yb > 0.133:
                sectors["left"] = min(sectors["left"], max(0.0, yb - 0.133))
            if -0.165 <= xb <= (g_xmax + 0.010) and yb < -0.133:
                sectors["right"] = min(sectors["right"], max(0.0, -0.133 - yb))
        with self.lock:
            self.scan_sectors = sectors
            self.last_scan_sector_time = now

        # Giới hạn tần số gửi 5 Hz (cứ >= 0.2s một lần)
        if now - self.last_scan_time < 0.2:
            return
        self.last_scan_time = now

        try:
            frame_id = msg.header.frame_id or "lidar_link"
            t = self.tf_buffer.lookup_transform("map", frame_id, rclpy.time.Time())
            tx = t.transform.translation.x
            ty = t.transform.translation.y
            q = t.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            pts = []
            n_rays = len(msg.ranges)
            step = max(1, n_rays // 280)  # Rải đều toàn bộ 360° kể cả LiDAR 8kHz (>900 tia)
            for i in range(0, n_rays, step):
                r = msg.ranges[i]
                if not math.isfinite(r) or not (msg.range_min < r < msg.range_max):
                    continue
                a = msg.angle_min + i * msg.angle_increment + yaw
                pts.append([round(tx + r * math.cos(a), 3), round(ty + r * math.sin(a), 3)])
                if len(pts) >= 360:
                    break

            self.last_robot_seen = time.time()
            if pts:
                self.push("scan", {"points": pts})
        except Exception:
            # Bỏ qua khi TF map->lidar_link chưa sẵn sàng, không spam warning
            pass

    def cb_plan(self, msg: Path):
        self.last_robot_seen = time.time()
        pts = self._downsample_path(msg, max_pts=120)
        with self.lock:
            self.path_points = pts
        self.push("path", {"points": pts})

    def cb_astar_path(self, msg: Path):
        self.last_robot_seen = time.time()
        pts = self._downsample_path(msg, max_pts=140)
        with self.lock:
            self.astar_points = pts
        self.push("astar_path", {"points": pts})

    def cb_local_plan(self, msg: Path):
        now = time.time()
        self.last_robot_seen = now
        pts = self._downsample_path(msg, max_pts=60)
        with self.lock:
            self.local_plan_points = pts
        if now - getattr(self, "_last_lplan_t", 0.0) >= 0.16:
            self._last_lplan_t = now
            self.push("local_plan", {"points": pts})

    @staticmethod
    def _downsample_path(msg: Path, max_pts: int = 100) -> List[List[float]]:
        n = len(msg.poses)
        if n == 0:
            return []
        pts = []
        step = max(1, n // max_pts)
        for i in range(0, n, step):
            p = msg.poses[i].pose.position
            pts.append([round(float(p.x), 3), round(float(p.y), 3)])
        p_last = msg.poses[-1].pose.position
        last_xy = [round(float(p_last.x), 3), round(float(p_last.y), 3)]
        if not pts or pts[-1] != last_xy:
            pts.append(last_xy)
        return pts

    def _pose_loop(self):
        period = 0.02
        nxt = time.time()
        while self._pose_thread_run and rclpy.ok():
            try:
                self.update_tf_pose()
            except Exception:
                pass
            nxt += period
            d = nxt - time.time()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.time()

    def update_tf_pose(self):
        """Lấy pose map -> base_footprint từ TF2 tại thời điểm mới nhất (chuẩn hóa theo Bài 10.5.1)."""
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            x = float(t.transform.translation.x)
            y = float(t.transform.translation.y)
            q = t.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            now = time.time()
            should_push_pose = False
            with self.lock:
                self.latest_status["x"] = round(x, 4)
                self.latest_status["y"] = round(y, 4)
                self.latest_status["yaw"] = round(yaw, 4)
                self.has_tf_pose = True
                self.last_robot_seen = now
                if now - self.last_robot_push_time >= 0.06:
                    self.last_robot_push_time = now
                    should_push_pose = True

            if should_push_pose:
                st = self.get_robot_status()
                st["ts"] = now
                self.push("robot_status", st)

            if getattr(self, "_is_navigating_active", False) or getattr(self, "is_navigating_home", False):
                dist_moved = math.hypot(x - self.last_trail_x, y - self.last_trail_y)
                if dist_moved >= 0.05:
                    self.last_trail_x = x
                    self.last_trail_y = y
                    self.trail.append([round(x, 3), round(y, 3)])
                    if len(self.trail) > 400:
                        self.trail.pop(0)
                    self._trail_seq = getattr(self, "_trail_seq", 0) + 1
                    if self._trail_seq % 40 == 1:
                        self.push("trail", {"points": list(self.trail)})
                    else:
                        self.push("trail_add", {"point": [round(x, 3), round(y, 3)]})
        except Exception:
            pass

    def cb_odom(self, msg: Odometry):
        now = time.time()
        self.last_robot_seen = now
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        oyaw = math.atan2(siny_cosp, cosy_cosp)
        should_push = False
        with self.lock:
            self.odom_pose = (float(p.x), float(p.y), float(oyaw))
            self.last_odom_time = now
            self.latest_status["linear_speed"] = round(vx, 3)
            self.latest_status["angular_speed"] = round(wz, 3)
            if not self.has_tf_pose:
                self.latest_status["x"] = round(float(p.x), 3)
                self.latest_status["y"] = round(float(p.y), 3)
                self.latest_status["yaw"] = round(float(oyaw), 3)
                if now - self.last_robot_push_time >= 0.1:
                    self.last_robot_push_time = now
                    should_push = True
        if should_push:
            self.push("robot_status", self.get_robot_status())

    def cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        now = time.time()
        self.last_robot_seen = now
        cov = msg.pose.covariance
        localized = (float(cov[0]) + float(cov[7]) <= 0.35) and (float(cov[35]) <= 0.25)
        should_push = False
        with self.lock:
            self.latest_status["localized"] = localized
            self.is_localized = localized
            # Chỉ cập nhật x, y, yaw từ AMCL nếu chưa có luồng TF (20 Hz) mượt mà
            if not self.has_tf_pose:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                self.latest_status["x"] = round(float(p.x), 3)
                self.latest_status["y"] = round(float(p.y), 3)
                self.latest_status["yaw"] = round(float(yaw), 3)
                self.last_robot_push_time = now
                should_push = True
        if should_push:
            self.push("robot_status", self.get_robot_status())

    def relocalize_home(self, x: Optional[float] = None, y: Optional[float] = None, yaw: float = 0.0) -> Tuple[bool, str]:
        """Phát /initialpose cho AMCL để chốt lại vị trí và hướng đầu (+X) tại HOME (0.0, 0.0)."""
        if x is None:
            x = 0.0
        if y is None:
            y = 0.0
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        cov = [0.0] * 36
        cov[0] = 0.04 * 0.04
        cov[7] = 0.04 * 0.04
        cov[35] = 0.03 * 0.03
        msg.pose.covariance = cov
        self.pub_initial_pose.publish(msg)
        with self.lock:
            self.latest_status["x"] = round(float(x), 3)
            self.latest_status["y"] = round(float(y), 3)
            self.latest_status["yaw"] = round(float(yaw), 3)
            self.is_localized = True
            self.latest_status["localized"] = True
        note = f"📍 Đã chốt vị trí & hướng đầu AMCL tại ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.0f}°)."
        self.push("notification", {"level": "success", "text": note})
        return True, note

    def _wait_future(self, fut, timeout_s: float = 2.5):
        t0 = time.time()
        while not fut.done() and (time.time() - t0) < timeout_s:
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    def sync_gazebo_world(
        self,
        target_map_key: str,
        home_x: float = 0.0,
        home_y: float = 0.0,
        home_yaw: float = 0.0,
        reset_pose: bool = True,
    ) -> Dict[str, Any]:
        """Tự động tráo đổi nóng toàn bộ tường 3D, 4 kệ, mã ArUco & hộp hàng trong Gazebo khi đổi Map trên Web."""
        res_info = {"gazebo_running": False, "gazebo_swapped": False, "robot_teleported": False, "world": target_map_key}
        if not HAS_GAZEBO_MSGS or self.cli_spawn_entity is None or self.cli_delete_entity is None:
            return res_info

        with self.lock:
            gz_recent = (time.time() - self._last_gazebo_seen_t) < 4.0
            cur_world = self._detected_gazebo_world
            existing_models = set(self._gazebo_model_names)

        if not gz_recent and not self.cli_spawn_entity.service_is_ready():
            return res_info

        if not self.cli_spawn_entity.wait_for_service(timeout_sec=0.5) or not self.cli_delete_entity.wait_for_service(timeout_sec=0.5):
            return res_info

        res_info["gazebo_running"] = True
        want_key = "room" if str(target_map_key).strip().lower() in ("room", "phong_rieng", "map_phong_rieng") else "lab"
        world_fname = "warehouse_phong_rieng.world" if want_key == "room" else "warehouse.world"
        world_candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/worlds/{world_fname}",
            f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/worlds/{world_fname}",
        ]
        world_path = next((p for p in world_candidates if os.path.isfile(p)), None)
        if not world_path:
            self.get_logger().warn(f"[GazeboSwap] Không tìm thấy file thế giới 3D: {world_fname}")
            return res_info

        with self._gazebo_swap_lock:
            need_swap = (cur_world != want_key)
            if need_swap:
                self.get_logger().info(f"[GazeboSwap] Đang chuyển môi trường 3D Gazebo: {cur_world} -> {want_key} ({world_fname})...")
                try:
                    self.pub_teleop.publish(Twist())
                except Exception:
                    pass
                # Nhấc nhẹ robot về HOME trước khi xóa/nạp tường để tránh kẹt va chạm ODE
                self._set_gazebo_entity_pose("reald_robot", home_x, home_y, 0.015, home_yaw)

                keep_names = {"ground_plane", "reald_robot"}
                fallback_names = {
                    "warehouse_walls", "floor_home", "tag_home_id45",
                    "ke_in", "tag_ke_in_col1_id0", "tag_ke_in_col2_id1",
                    "ke_1", "tag_ke_1_col1_id3", "tag_ke_1_col2_id4",
                    "ke_out_1", "tag_ke_out_1_id12",
                    "ke_out_2", "tag_ke_out_2_id15",
                    *(f"box_id{i}" for i in range(22, 30)),
                }
                del_targets = sorted((existing_models if existing_models else fallback_names) - keep_names)
                del_futs = []
                for mname in del_targets:
                    dreq = DeleteEntity.Request()
                    dreq.name = mname
                    del_futs.append(self.cli_delete_entity.call_async(dreq))
                t_del = time.time()
                while any(not f.done() for f in del_futs) and (time.time() - t_del) < 3.5:
                    time.sleep(0.03)

                # Đọc các model trong file .world đích và spawn đồng bộ vào Gazebo
                tree = ET.parse(world_path)
                static_reqs = []
                box_reqs = []
                for m_elem in tree.getroot().findall(".//world/model"):
                    mname = m_elem.attrib.get("name", "").strip()
                    if not mname or mname in keep_names:
                        continue
                    pose_vals = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
                    pose_el = m_elem.find("pose")
                    if pose_el is not None and pose_el.text:
                        parts = [float(v) for v in pose_el.text.strip().split()]
                        for idx_p in range(min(6, len(parts))):
                            pose_vals[idx_p] = parts[idx_p]
                        m_elem.remove(pose_el)

                    px, py, pz, rr, pp, yy = pose_vals
                    cr, sr = math.cos(rr * 0.5), math.sin(rr * 0.5)
                    cp, sp = math.cos(pp * 0.5), math.sin(pp * 0.5)
                    cy, sy = math.cos(yy * 0.5), math.sin(yy * 0.5)
                    ipose = Pose()
                    ipose.position.x = px
                    ipose.position.y = py
                    ipose.position.z = pz
                    ipose.orientation.w = cr * cp * cy + sr * sp * sy
                    ipose.orientation.x = sr * cp * cy - cr * sp * sy
                    ipose.orientation.y = cr * sp * cy + sr * cp * sy
                    ipose.orientation.z = cr * cp * sy - sr * sp * cy

                    sreq = SpawnEntity.Request()
                    sreq.name = mname
                    sreq.xml = f'<sdf version="1.6">{ET.tostring(m_elem, encoding="unicode")}</sdf>'
                    sreq.robot_namespace = ""
                    sreq.initial_pose = ipose
                    sreq.reference_frame = "world"
                    if mname.startswith("box_id"):
                        box_reqs.append(sreq)
                    else:
                        static_reqs.append(sreq)

                for batch in (static_reqs, box_reqs):
                    if not batch:
                        continue
                    sp_futs = [self.cli_spawn_entity.call_async(sr) for sr in batch]
                    t_sp = time.time()
                    while any(not f.done() for f in sp_futs) and (time.time() - t_sp) < 5.0:
                        time.sleep(0.03)

                with self.lock:
                    self._detected_gazebo_world = want_key
                    self.live_box_poses = {}
                    self._box_manifest_cache = None
                res_info["gazebo_swapped"] = True
                self.get_logger().info(
                    f"[GazeboSwap] Hoàn tất nạp {len(static_reqs)} mô hình tĩnh + {len(box_reqs)} hộp hàng của {world_fname}!"
                )

            if reset_pose or need_swap:
                res_info["robot_teleported"] = self._set_gazebo_entity_pose(
                    "reald_robot", home_x, home_y, 0.002, home_yaw
                )
            if need_swap:
                time.sleep(0.25)
        return res_info

    def reset_map(
        self,
        map_yaml_path: str,
        home_x: float = 0.0,
        home_y: float = 0.0,
        home_yaw: float = 0.0,
        reset_pose: bool = True,
        clear_costmap: bool = True,
    ) -> Dict[str, Any]:
        """Reset toàn bộ trạng thái bản đồ, đồng bộ Gazebo 3D, xóa vết/costmap, nạp lại map_server và chốt AMCL HOME."""
        result = {
            "map_loaded": False,
            "gazebo_swapped": False,
            "global_costmap_cleared": False,
            "local_costmap_cleared": False,
            "relocalized": False,
        }

        try:
            self.cancel_navigation()
        except Exception:
            pass

        with self.lock:
            self.trail = []
            self.last_trail_x = -999.0
            self.last_trail_y = -999.0
            self.path_points = []
            self.astar_points = []
            self.local_plan_points = []
            self.live_map_png = None
            self.last_map_time = 0.0
            self.live_map_meta["version"] = 0
            self.live_map_meta["width"] = 0
            self.live_map_meta["height"] = 0
            self.costmap_png = None
            self.last_costmap_time = 0.0
            self.costmap_meta["version"] = 0
            self._real_shelf_dir_cache = None
            self._tag_dir_cache = None
            self._box_manifest_cache = None

        # Nạp trực tiếp ảnh PGM của map_yaml_path bằng OpenCV làm live_map_png để Web đổi bản đồ tức thì 100%
        if map_yaml_path and os.path.exists(map_yaml_path):
            try:
                with open(map_yaml_path, "r", encoding="utf-8") as yf:
                    ym = yaml.safe_load(yf) or {}
                img_rel = str(ym.get("image", "")).strip()
                pgm_p = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(map_yaml_path), img_rel)
                if not os.path.exists(pgm_p):
                    pgm_p = os.path.splitext(map_yaml_path)[0] + ".pgm"
                if os.path.exists(pgm_p):
                    im_gray = cv2.imread(pgm_p, cv2.IMREAD_GRAYSCALE)
                    if im_gray is not None:
                        h_im, w_im = im_gray.shape[:2]
                        ok_png, enc_png = cv2.imencode(".png", im_gray)
                        if ok_png:
                            res_m = float(ym.get("resolution", 0.03))
                            orig = ym.get("origin", [0.0, 0.0, 0.0])
                            with self.lock:
                                self._expected_map_wh = (int(w_im), int(h_im))
                                self.map_version = max(self.map_version + 1, int(time.time() * 1000))
                                self.live_map_png = enc_png.tobytes()
                                self.live_map_meta = {
                                    "version": self.map_version,
                                    "width": int(w_im),
                                    "height": int(h_im),
                                    "resolution": res_m,
                                    "origin_x": float(orig[0]),
                                    "origin_y": float(orig[1]),
                                }
            except Exception as e:
                self.get_logger().warn(f"[ResetMap] Lỗi đọc trực tiếp {map_yaml_path}: {e}")

        # Nếu Gazebo đang chạy -> tráo đổi nóng môi trường 3D (warehouse.world <-> warehouse_phong_rieng.world)
        target_gz_key = "room" if "phong_rieng" in str(map_yaml_path or "") else "lab"
        try:
            gz_res = self.sync_gazebo_world(target_gz_key, home_x, home_y, home_yaw, reset_pose=reset_pose)
            result["gazebo_swapped"] = bool(gz_res.get("gazebo_swapped"))
        except Exception as e:
            self.get_logger().warn(f"[ResetMap] Lỗi đồng bộ Gazebo 3D: {e}")

        if map_yaml_path and os.path.exists(map_yaml_path) and self.cli_load_map is not None:
            try:
                if self.cli_load_map.wait_for_service(timeout_sec=1.2):
                    req = LoadMap.Request()
                    req.map_url = str(map_yaml_path)
                    resp = self._wait_future(self.cli_load_map.call_async(req), timeout_s=3.0)
                    if resp is not None and int(getattr(resp, "result", 1)) == 0:
                        result["map_loaded"] = True
                        self.get_logger().info(f"[ResetMap] Đã nạp lại map_server: {map_yaml_path}")
            except Exception as e:
                self.get_logger().warn(f"[ResetMap] Không gọi được /map_server/load_map: {e}")

        if clear_costmap and ClearEntireCostmap is not None:
            for cli, key, label in (
                (self.cli_clear_global_costmap, "global_costmap_cleared", "global_costmap"),
                (self.cli_clear_local_costmap, "local_costmap_cleared", "local_costmap"),
            ):
                if cli is None:
                    continue
                try:
                    if cli.wait_for_service(timeout_sec=0.6):
                        req = ClearEntireCostmap.Request()
                        resp = self._wait_future(cli.call_async(req), timeout_s=2.0)
                        if resp is not None:
                            result[key] = True
                            self.get_logger().info(f"[ResetMap] Đã xóa sạch {label}")
                except Exception as e:
                    self.get_logger().warn(f"[ResetMap] Không xóa được {label}: {e}")

        if self.current_mode == "mapping" and self.cli_clear_slam is not None:
            try:
                if self.cli_clear_slam.wait_for_service(timeout_sec=0.5):
                    self._wait_future(self.cli_clear_slam.call_async(Clear.Request()), timeout_s=1.5)
            except Exception:
                pass

        if reset_pose:
            ok_reloc, _ = self.relocalize_home(home_x, home_y, home_yaw)
            result["relocalized"] = bool(ok_reloc)

        self.push("trail", {"points": []})
        self.push("path", {"points": []})
        self.push("astar_path", {"points": []})
        self.push("local_plan", {"points": []})
        self.push("boxes", {"boxes": self.get_boxes_state()})
        return result

    def is_connected(self) -> bool:
        return (time.time() - self.last_robot_seen) < 3.5 or self.has_tf_pose

    def cb_obstacle_pose(self, msg: PoseStamped):
        """Đẩy vị trí vật cản động thời gian thực tới Web UI."""
        self.push("dynamic_obstacle", {
            "x": round(float(msg.pose.position.x), 3),
            "y": round(float(msg.pose.position.y), 3),
            "size": 0.20
        })

    def cb_robot_status(self, msg: RobotStatus):
        now = time.time()
        curr_state = msg.state
        curr_task_id = msg.task_id
        curr_slot_id = msg.slot_id or ""
        curr_error = msg.last_error or ""

        with self.lock:
            effective_state = "ESTOP" if self.is_estopped else curr_state
            status_update = {
                "state": effective_state,
                "task_id": int(curr_task_id),
                "slot_id": curr_slot_id,
                "battery_pct": float(msg.battery_pct),
                "holding_box": bool(msg.holding_box),
                "held_box_tag": int(msg.held_box_tag),
                "last_error": curr_error,
                "is_estopped": self.is_estopped,
            }
            # Chỉ ghi đè x, y, yaw từ topic nếu TF map->base_footprint chưa sẵn sàng
            if not self.has_tf_pose:
                status_update.update({
                    "x": float(msg.x),
                    "y": float(msg.y),
                    "yaw": float(msg.yaw),
                })
            self.latest_status.update(status_update)
            if curr_state == "ESTOP":
                self.is_estopped = True

        # Nếu chưa có TF, chỉ cập nhật trail khi đang di chuyển nhiệm vụ
        if (not self.has_tf_pose) and (getattr(self, "_is_navigating_active", False) or getattr(self, "is_navigating_home", False)):
            rx = float(msg.x)
            ry = float(msg.y)
            dist_moved = math.hypot(rx - self.last_trail_x, ry - self.last_trail_y)
            if dist_moved >= 0.05:
                self.last_trail_x = rx
                self.last_trail_y = ry
                self.trail.append([round(rx, 3), round(ry, 3)])
                if len(self.trail) > 400:
                    self.trail.pop(0)
                self._trail_seq = getattr(self, "_trail_seq", 0) + 1
                if self._trail_seq % 40 == 1:
                    self.push("trail", {"points": list(self.trail)})
                else:
                    self.push("trail_add", {"point": [round(rx, 3), round(ry, 3)]})

        # Theo dõi task_id đang chạy thực tế
        if curr_task_id > 0:
            self.active_task_id = curr_task_id

        # 1. Phát hiện sự kiện chuyển trạng thái nhiệm vụ (FSM Step)
        if curr_state != self.prev_state:
            self.get_logger().info(f"FSM State thay đổi: {self.prev_state} -> {curr_state}")
            self.push("task", {
                "task_id": curr_task_id or self.active_task_id,
                "state": curr_state,
                "slot_id": curr_slot_id,
                "last_error": curr_error,
            })

            # Khi hoàn tất thao tác đặt/lấy hàng hoặc kết thúc nhiệm vụ
            if curr_state in ("IN_COMMIT", "IN_NAV_HOME", "OUT_COMMIT", "OUT_NAV_HOME", "DONE", "IDLE"):
                self.push("inventory", self.db.get_inventory())

            # Khi kết thúc nhiệm vụ (chuyển sang DONE hoặc IDLE)
            if curr_state in ("DONE", "IDLE") and self.prev_state not in ("DONE", "IDLE"):
                target_tid = self.active_task_id if self.active_task_id > 0 else curr_task_id
                if target_tid <= 0:
                    recent = self.db.get_tasks(limit=1)
                    if recent:
                        target_tid = recent[0]["task_id"]

                if target_tid > 0:
                    task_info = self.db.get_task(target_tid)
                    if task_info:
                        st = task_info.get("status")
                        t_type = "Nhập kho" if task_info.get("type") == "INBOUND" else "Xuất kho"
                        p_name = task_info.get("item_name") or task_info.get("item_code") or ""
                        p_desc = f" ({p_name})" if p_name else ""

                        if st == "SUCCEEDED":
                            self.push("notification", {
                                "level": "info",
                                "text": f"Đã hoàn thành đơn hàng #{target_tid}: {t_type}{p_desc}!",
                            })
                        elif st == "CANCELLED":
                            self.push("notification", {
                                "level": "warn",
                                "text": f"Đơn hàng #{target_tid} đã bị hủy bỏ.",
                            })
                        elif st == "FAILED":
                            self.push("notification", {
                                "level": "error",
                                "text": f"Đơn hàng #{target_tid} không thành công: {task_info.get('error') or 'Lỗi thực thi'}",
                            })
                self.active_task_id = 0

            elif curr_state == "ESTOP":
                self.push("notification", {
                    "level": "error",
                    "text": "CẢNH BÁO: Robot đang ở trạng thái DỪNG KHẨN CẤP (E-STOP)!",
                })

            self.prev_state = curr_state

        # Cập nhật mã lỗi trước đó
        self.prev_last_error = curr_error

        # 3. Tần số phát dữ liệu robot giới hạn ở ~10 Hz (cứ >= 0.1s gửi 1 lần)
        if now - self.last_push_time >= 0.1:
            self.last_push_time = now
            self.push("robot", self.get_robot_status())

    def _check_inventory_update(self):
        """Kiểm tra giao dịch kho mới từ CSDL và tự động broadcast 'inventory' lên giao diện Web."""
        try:
            cur = self.db.conn.cursor()
            cur.execute("SELECT max(id) FROM transactions;")
            row = cur.fetchone()
            latest_tx = row[0] if (row and row[0] is not None) else 0
            if latest_tx != self.last_tx_id:
                self.last_tx_id = latest_tx
                inv = self.db.get_inventory()
                self.push("inventory", inv)
                self.get_logger().info(f"[WebBridge] Tự động cập nhật tồn kho lên Web (giao dịch mới tx_id={latest_tx}).")
        except Exception as e:
            pass

    def _check_low_stock(self):
        """Kiểm tra và bắn thông báo nếu mặt hàng chạm ngưỡng tồn thấp."""
        try:
            inv = self.db.get_inventory()
            for item in inv.get("items", []):
                if item.get("is_low_stock"):
                    self.push("notification", {
                        "level": "warn",
                        "text": f"Sắp hết hàng: '{item['name']}' ({item['item_code']}) hiện chỉ còn {item['in_stock']} hộp (ngưỡng: {item['low_stock_threshold']})!",
                    })
        except Exception as e:
            self.get_logger().warn(f"Lỗi kiểm tra low stock: {e}")

    # ── Điều khiển E-Stop & Tự Động Về HOME (Bài 8b/Yêu Cầu) ──────────────────
    def is_robot_running(self) -> Tuple[bool, str]:
        """Kiểm tra xem robot có đang chuyển động hoặc đang thực thi nhiệm vụ hay không."""
        with self.lock:
            if getattr(self, "is_navigating_home", False):
                return True, "Robot đang di chuyển về trạm HOME sau E-Stop"
            st = str(self.latest_status.get("state", "IDLE")).upper()
            lin = abs(float(self.latest_status.get("linear_speed", 0.0)))
            ang = abs(float(self.latest_status.get("angular_speed", 0.0)))
            teleop = getattr(self, "is_teleop_active", False)

        if lin > 0.01 or ang > 0.01 or teleop:
            return True, f"Robot đang chuyển động (v={lin:.2f} m/s, w={ang:.2f} rad/s)"

        if st not in ("IDLE", "DONE", "OFFLINE"):
            return True, f"Robot đang hoạt động ở trạng thái '{st}'"

        try:
            tasks = self.db.get_tasks(limit=10)
            for t in tasks:
                if t.get("status") in ("IN_PROGRESS", "EXECUTING"):
                    return True, f"Nhiệm vụ #{t.get('task_id')} đang được xử lý"
        except Exception:
            pass

        return False, ""

    def trigger_estop(self):
        """Kích hoạt E-Stop dừng khẩn cấp."""
        self.set_aruco_align_enabled(False)
        self._is_navigating_active = False
        self.clear_paths()
        msg = Bool(data=True)
        self.pub_estop.publish(msg)
        with self.lock:
            self.is_estopped = True
            self.is_navigating_home = False
            self.is_teleop_active = False
            self.latest_status["state"] = "ESTOP"
            self.latest_status["linear_speed"] = 0.0
            self.latest_status["angular_speed"] = 0.0

        self.cancel_navigation()
        self.stop_scara()
        # Phát dừng ngay lập tức
        stop_cmd = Twist()
        for _ in range(3):
            self.pub_teleop.publish(stop_cmd)

        self.push("notification", {
            "level": "error",
            "text": "Lệnh DỪNG KHẨN CẤP (E-STOP) đã được kích hoạt! Robot đóng băng tại chỗ.",
        })
        self.push("robot", self.get_robot_status())

    def reset_estop(self):
        """Giải phóng E-Stop sau khi xác nhận an toàn, sau đó tự động điều hướng robot về trạm HOME."""
        msg = Empty()
        self.pub_estop_reset.publish(msg)
        with self.lock:
            self.is_estopped = False
            self.is_navigating_home = True
            self.latest_status["state"] = "NAV_HOME"
            self.latest_status["is_estopped"] = False

        self.push("notification", {
            "level": "info",
            "text": "Đã giải phóng E-Stop! Robot đang tự động di chuyển về trạm HOME để sẵn sàng hoạt động tiếp.",
        })
        self.push("robot", self.get_robot_status())

        # Khởi chạy luồng đưa robot về HOME an toàn
        threading.Thread(target=self._navigate_home_after_estop, daemon=True).start()

    def _navigate_home_after_estop(self):
        """Tiến trình điều khiển đưa robot trở về trạm HOME (0.0, 0.0) sau khi E-Stop kết thúc."""
        HOME_X, HOME_Y, HOME_YAW = (0.0, 0.0, 0.0)
        try:
            self.get_logger().info("Bắt đầu điều hướng đưa robot về trạm HOME (0.00, 0.00) sau khi giải tỏa E-Stop...")
            if not self.attached_box_name:
                self.send_arm_command("home", silent=True)

            if self.nav_action_client.server_is_ready():
                ok, reason = self.navigate_and_wait(HOME_X, HOME_Y, HOME_YAW, timeout_s=50.0)
                if not ok and self.is_estopped:
                    return
            else:
                goal_msg = self._make_goal_pose(HOME_X, HOME_Y, HOME_YAW)
                self.pub_goal_pose.publish(goal_msg)
                t0 = time.time()
                dt = 0.05
                while time.time() - t0 < 35.0:
                    if not rclpy.ok() or self.is_estopped or not self.is_navigating_home:
                        break
                    with self.lock:
                        curr_x = float(self.latest_status.get("x", HOME_X))
                        curr_y = float(self.latest_status.get("y", HOME_Y))
                        curr_yaw = float(self.latest_status.get("yaw", HOME_YAW))

                    dx = HOME_X - curr_x
                    dy = HOME_Y - curr_y
                    dist_to_home = math.hypot(dx, dy)
                    yaw_diff = (HOME_YAW - curr_yaw + math.pi) % (2 * math.pi) - math.pi
                    if dist_to_home <= 0.10 and abs(yaw_diff) <= 0.12:
                        break

                    cmd = Twist()
                    if dist_to_home > 0.08:
                        vx = max(-0.20, min(0.20, dx * 1.2))
                        vy = max(-0.20, min(0.20, dy * 1.2))
                        # Chuyển về hệ robot local khi chạy fallback holonomic
                        c, s = math.cos(curr_yaw), math.sin(curr_yaw)
                        cmd.linear.x = c * vx + s * vy
                        cmd.linear.y = -s * vx + c * vy
                    else:
                        cmd.angular.z = max(-0.60, min(0.60, yaw_diff * 2.0))
                    self.pub_teleop.publish(cmd)

                    with self.lock:
                        if not self.has_tf_pose:
                            c, s = math.cos(curr_yaw), math.sin(curr_yaw)
                            self.latest_status["x"] = round(curr_x + (c * cmd.linear.x - s * cmd.linear.y) * dt, 3)
                            self.latest_status["y"] = round(curr_y + (s * cmd.linear.x + c * cmd.linear.y) * dt, 3)
                            self.latest_status["yaw"] = round(curr_yaw + cmd.angular.z * dt, 3)
                        self.latest_status["linear_speed"] = round(math.hypot(cmd.linear.x, cmd.linear.y), 2)
                        self.latest_status["angular_speed"] = round(abs(cmd.angular.z), 2)
                    self.push("robot", self.get_robot_status())
                    time.sleep(dt)

            # Dừng hoàn toàn
            if rclpy.ok():
                stop_twist = Twist()
                for _ in range(3):
                    self.pub_teleop.publish(stop_twist)
                    time.sleep(0.02)

            with self.lock:
                self.is_navigating_home = False
                self.latest_status["linear_speed"] = 0.0
                self.latest_status["angular_speed"] = 0.0
                if not self.is_estopped:
                    if not self.has_tf_pose:
                        self.latest_status["x"] = HOME_X
                        self.latest_status["y"] = HOME_Y
                        self.latest_status["yaw"] = HOME_YAW
                    self.latest_status["state"] = "IDLE"

            if not self.is_estopped:
                self.db.add_event("INFO", "Robot đã về trạm HOME an toàn sau khi giải tỏa E-Stop. Sẵn sàng tiếp tục hoạt động.")
                self.push("notification", {
                    "level": "success",
                    "text": "✅ Robot đã về trạm HOME an toàn! Sẵn sàng tiếp tục hoạt động.",
                })
                self.push("robot", self.get_robot_status())

        except Exception as e:
            self.get_logger().error(f"Lỗi khi đưa robot về HOME sau E-stop: {e}")
            with self.lock:
                self.is_navigating_home = False
                if not self.is_estopped:
                    self.latest_status["state"] = "IDLE"
            self.push("robot", self.get_robot_status())

    # ── Công Tắc Kích Hoạt Di Chuyển Robot (Robot Motion Enable) ───────────────
    def set_robot_enabled(self, enabled: bool) -> bool:
        """Bật/tắt công tắc cho phép robot di chuyển (Enable switch). Không cho phép tắt khi đang chạy."""
        if not enabled and self.is_robot_enabled:
            is_running, reason = self.is_robot_running()
            if is_running:
                raise RuntimeError(f"Không thể tắt Enable khi robot đang chạy! ({reason})")

        with self.lock:
            self.is_robot_enabled = bool(enabled)
            self.latest_status["is_enabled"] = self.is_robot_enabled
            if not self.is_robot_enabled:
                stop_cmd = Twist()
                self.pub_teleop.publish(stop_cmd)
                self.is_teleop_active = False

        status_text = "ĐÃ BẬT (ENABLED)" if self.is_robot_enabled else "ĐÃ TẮT (DISABLED)"
        self.push("notification", {
            "level": "success" if self.is_robot_enabled else "warn",
            "text": f"Công tắc kích hoạt di chuyển robot: {status_text}.",
        })
        self.push("robot", self.get_robot_status())
        return self.is_robot_enabled

    # ── Teleop & Watchdog An Toàn (Bài 8b.5) ──────────────────────────────────
    def send_teleop(self, vx: float, vy: float, wz: float) -> bool:
        """Phát lệnh vận tốc thủ công 4 hướng + xoay tại chỗ (Mecanum), tự lùi nếu gặp vật cản."""
        if self.is_estopped:
            return False
        if not self.is_robot_enabled:
            return False

        vx_c = max(-0.35, min(0.35, float(vx)))
        vy_c = max(-0.35, min(0.35, float(vy)))
        wz_c = max(-1.10, min(1.10, float(wz)))

        # Khi người dùng bấm xoay tại chỗ, ưu tiên xoay sạch không trôi tịnh tiến
        if abs(wz_c) > 0.02 and abs(vx_c) < 0.05 and abs(vy_c) < 0.05:
            vx_c = 0.0
            vy_c = 0.0
        else:
            wz_c = 0.0 if abs(wz_c) <= 0.02 else wz_c
            if abs(vx_c) >= abs(vy_c):
                vy_c = 0.0
            else:
                vx_c = 0.0

        # Kiểm tra vật cản theo hướng đang bấm lái
        now = time.time()
        move_dir = None
        opp_dir = None
        if vx_c > 0.01:
            move_dir, opp_dir = "front", "back"
        elif vx_c < -0.01:
            move_dir, opp_dir = "back", "front"
        elif vy_c > 0.01:
            move_dir, opp_dir = "left", "right"
        elif vy_c < -0.01:
            move_dir, opp_dir = "right", "left"

        if move_dir:
            with self.lock:
                scan_fresh = (now - self.last_scan_sector_time) < 1.5
                front_d = self.scan_sectors.get(move_dir, 9.9)
                opp_d = self.scan_sectors.get(opp_dir, 9.9)
            if scan_fresh and front_d < 0.07:
                if opp_d > 0.09:
                    vx_c = -0.14 if move_dir == "front" else (0.14 if move_dir == "back" else 0.0)
                    vy_c = -0.14 if move_dir == "left" else (0.14 if move_dir == "right" else 0.0)
                else:
                    vx_c, vy_c = 0.0, 0.0
                if now - self.last_teleop_warn_time > 1.5:
                    self.last_teleop_warn_time = now
                    self.push("notification", {
                        "level": "warn",
                        "text": f"⚠️ Gặp vật cản cách mép thân/tay kẹp {front_d:.2f}m! Robot tự lùi an toàn.",
                    })

        # Khi người dùng chủ động lái tay (WASD/Q/E), ưu tiên hủy mục tiêu điều hướng Nav2 đang chạy để không bị giành /cmd_vel
        if (abs(vx_c) > 0.005 or abs(vy_c) > 0.005 or abs(wz_c) > 0.005) and (
            self._active_nav_gh is not None or self._is_navigating_active
        ):
            self.cancel_navigation()

        cmd = Twist()
        cmd.linear.x = vx_c
        cmd.linear.y = vy_c
        cmd.angular.z = wz_c
        self.pub_teleop.publish(cmd)

        with self.lock:
            self.last_teleop_time = time.time()
            self.is_teleop_active = (
                abs(cmd.linear.x) > 0.001 or abs(cmd.linear.y) > 0.001 or abs(cmd.angular.z) > 0.001
            )
            arm_j = list(self.latest_status.get("arm_joints", []))
            if not self.has_tf_pose and self.is_teleop_active:
                dt = 0.08
                curr_yaw = self.latest_status.get("yaw", 0.0)
                dx = (math.cos(curr_yaw) * cmd.linear.x - math.sin(curr_yaw) * cmd.linear.y) * dt
                dy = (math.sin(curr_yaw) * cmd.linear.x + math.cos(curr_yaw) * cmd.linear.y) * dt
                self.latest_status["x"] = round(self.latest_status.get("x", 0.0) + dx, 3)
                self.latest_status["y"] = round(self.latest_status.get("y", 0.0) + dy, 3)
                self.latest_status["yaw"] = round(curr_yaw + cmd.angular.z * dt, 3)
                self.latest_status["linear_speed"] = round(math.hypot(cmd.linear.x, cmd.linear.y), 2)
                self.latest_status["angular_speed"] = round(abs(cmd.angular.z), 2)

        # An toàn: Khi robot di chuyển, tay máy bắt buộc phải khép về HOME (chấp nhận cả GAP_X 93.39°=-1.63rad & 108.39°=-1.89rad)
        if self.is_teleop_active and not self.attached_box_name and arm_j and len(arm_j) >= 5:
            if (
                abs(arm_j[0] - 0.000) > 0.04
                or not (-2.05 <= arm_j[1] <= -1.45)
                or abs(arm_j[2] - 1.9647) > 0.14
            ):
                if time.time() - self._last_teleop_home_cmd_time > 0.8:
                    self._last_teleop_home_cmd_time = time.time()
                    self.send_arm_command("home", silent=True)
        return True

    def teleop_watchdog(self):
        """Watchdog: mất lệnh quá 0.3s thì tự động publish vận tốc 0 dừng robot."""
        with self.lock:
            if self.is_teleop_active and (time.time() - self.last_teleop_time > 0.3):
                stop_cmd = Twist()
                self.pub_teleop.publish(stop_cmd)
                self.is_teleop_active = False

    # ── Điều Khiển Dựng Bản Đồ SLAM (Bài 8b.5) ───────────────────────────────
    def save_slam_map(self, map_name: str) -> Tuple[bool, str, str]:
        """Gọi service slam_toolbox/save_map hoặc xuất ảnh PGM/YAML."""
        if not map_name:
            map_name = "map_kho_that"

        maps_dir = (
            f"{_WS_ROOT}/src/reald_robotics_real/maps"
            if not self.use_sim_time
            else f"{_WS_ROOT}/src/reald_robotics_sim/maps"
        )
        os.makedirs(maps_dir, exist_ok=True)
        target_path_base = os.path.join(maps_dir, map_name)

        # 1. Gọi service của slam_toolbox nếu có
        if self.cli_save_map.wait_for_service(timeout_sec=1.0):
            req = SaveMap.Request()
            req.name.data = target_path_base
            future = self.cli_save_map.call_async(req)
            t0 = time.time()
            while not future.done() and (time.time() - t0 < 4.0):
                time.sleep(0.05)
            if future.done() and future.result():
                res = future.result()
                if res.result == 0:
                    return True, f"Đã lưu bản đồ thành công: {target_path_base}.pgm", target_path_base
                return False, f"Lỗi lưu map từ slam_toolbox: mã {res.result}", ""

        # 2. Fallback ghi trực tiếp từ ảnh live_map_png hiện hành hoặc cached_map_png
        target_png = self.live_map_png
        if not target_png:
            import wh_web.app as app_mod
            target_png = getattr(app_mod, "cached_map_png", None)

        if target_png:
            pgm_path = target_path_base + ".pgm"
            yaml_path = target_path_base + ".yaml"
            nparr = np.frombuffer(target_png, np.uint8)
            img = cv2.imdecode(nparr, cv2.IMREAD_GRAYSCALE)
            img_ros = np.flipud(img)  # Chuyển về hệ tọa độ ROS
            cv2.imwrite(pgm_path, img_ros)

            meta = self.live_map_meta
            res_val = meta.get("resolution", 0.025)
            ox_val = meta.get("origin_x", -4.3)
            oy_val = meta.get("origin_y", -2.5)
            with open(yaml_path, "w", encoding="utf-8") as f:
                f.write(f"image: {map_name}.pgm\n")
                f.write(f"resolution: {res_val}\n")
                f.write(f"origin: [{ox_val}, {oy_val}, 0.0]\n")
                f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.19\n")
            return True, f"Đã lưu bản đồ trực tiếp: {pgm_path}", target_path_base

        return False, "Chưa nhận được dữ liệu bản đồ để lưu", ""

    def serialize_slam_map(self, filename: str) -> Tuple[bool, str]:
        """Lưu pose graph SLAM để mở lại lần sau."""
        if not filename:
            filename = "slam_pose_graph"
        maps_dir = os.path.expanduser("~/warehouse_ws/src/wh_navigation/maps")
        os.makedirs(maps_dir, exist_ok=True)
        full_path = os.path.join(maps_dir, filename)

        if self.cli_serialize_map.wait_for_service(timeout_sec=1.0):
            req = SerializePoseGraph.Request()
            req.filename = full_path
            future = self.cli_serialize_map.call_async(req)
            t0 = time.time()
            while not future.done() and (time.time() - t0 < 4.0):
                time.sleep(0.05)
            if future.done() and future.result():
                res = future.result()
                if res.result == 0:
                    return True, f"Đã lưu pose graph vào {full_path}"
                return False, f"Lỗi serialize pose graph: mã {res.result}"

        return False, "Service serialize_map của slam_toolbox không khả dụng"

    def clear_slam(self) -> Tuple[bool, str]:
        """Xóa phiên SLAM hiện tại."""
        if self.cli_clear_slam.wait_for_service(timeout_sec=1.0):
            req = Clear.Request()
            future = self.cli_clear_slam.call_async(req)
            t0 = time.time()
            while not future.done() and (time.time() - t0 < 3.0):
                time.sleep(0.05)
            if future.done():
                with self.lock:
                    self.trail.clear()
                return True, "Đã đặt lại phiên SLAM thành công"
        return False, "Service clear SLAM không khả dụng"

    # ── Giao tiếp Task Manager ───────────────────────────────────────────────
    def submit_task(
        self,
        task_type: str,
        item_code: str,
        quantity: int = 1,
        priority: int = 1,
        slot_id: Optional[str] = None,
    ) -> Tuple[bool, int, str]:
        """Gửi lệnh nhập/xuất tới Task Manager qua ROS service (hoặc CSDL trực tiếp nếu có ô chỉ định)."""
        if task_type.upper() == "INBOUND":
            current_stock = self.db.get_item_stock(item_code)
            if current_stock > 0:
                return False, 0, f"Mặt hàng '{item_code}' đã có {current_stock} hộp trong kho! Chỉ mặt hàng chưa có hàng mới được nhập."

        # Nếu có ô chỉ định cụ thể, ghi trực tiếp vào CSDL để truyền kèm slot_id
        if slot_id or not self.cli_submit.wait_for_service(timeout_sec=0.5):
            first_id = 0
            for i in range(quantity):
                tid = self.db.create_task(task_type.upper(), item_code, priority=priority, slot_id=slot_id)
                if i == 0:
                    first_id = tid
            slot_str = f" lên Kệ {slot_id[-1]}" if (slot_id and slot_id.startswith("RACK_")) else (f" vào ô {slot_id}" if slot_id else "")
            return True, first_id, f"Tiếp nhận {quantity} đơn {task_type} cho '{item_code}'{slot_str} (Đơn #{first_id})"

        req = SubmitTask.Request()
        req.task_type = task_type.upper()
        req.item_code = item_code
        req.quantity = int(quantity)
        req.priority = int(priority)

        future = self.cli_submit.call_async(req)
        t0 = time.time()
        while not future.done() and (time.time() - t0 < 3.0):
            time.sleep(0.02)

        if future.done() and future.result():
            res = future.result()
            return res.success, res.task_id, res.message
        return False, 0, "Quá thời gian chờ phản hồi từ Task Manager"

    def cancel_task(self, task_id: int) -> Tuple[bool, str]:
        if self.cli_cancel.wait_for_service(timeout_sec=0.5):
            req = CancelTask.Request()
            req.task_id = int(task_id)

            future = self.cli_cancel.call_async(req)
            t0 = time.time()
            while not future.done() and (time.time() - t0 < 3.0):
                time.sleep(0.02)

            if future.done() and future.result():
                res = future.result()
                return res.success, res.message
            return False, "Quá thời gian chờ hủy nhiệm vụ từ Task Manager"

        ok = self.db.cancel_task(task_id)
        return ok, f"Đã hủy nhiệm vụ #{task_id}" if ok else f"Không thể hủy #{task_id}"

    def get_robot_status(self) -> Dict[str, Any]:
        with self.lock:
            st = dict(self.latest_status)
            if self.is_estopped:
                st["state"] = "ESTOP"
            elif getattr(self, "is_navigating_home", False):
                st["state"] = "NAV_HOME"
            st["is_estopped"] = self.is_estopped
            st["is_enabled"] = self.is_robot_enabled
            st["is_navigating_home"] = getattr(self, "is_navigating_home", False)
            return st

    def get_live_map_meta(self) -> Dict[str, Any]:
        with self.lock:
            return dict(self.live_map_meta)

    def get_live_map_png(self) -> Optional[bytes]:
        with self.lock:
            return self.live_map_png

    def get_costmap_meta(self) -> Dict[str, Any]:
        with self.lock:
            return dict(self.costmap_meta)

    def get_costmap_png(self) -> Optional[bytes]:
        with self.lock:
            return self.costmap_png

    # ── Camera & Vision Handlers ─────────────────────────────────────────────
    def cb_detected_tags_json(self, msg: String):
        try:
            items = json.loads(msg.data)
            tag_list = []
            for item in items:
                tag_list.append({
                    "id": int(item.get("id", -1)),
                    "dist": round(float(item.get("distance_m", 0.0)), 3),
                    "x": round(float(item.get("x", 0.0)), 3),
                    "y": round(float(item.get("y", 0.0)), 3),
                    "z": round(float(item.get("z", 0.0)), 3),
                })
            with self.lock:
                self.dock_tags_detected = tag_list
            now = time.time()
            if now - getattr(self, "_last_vtags_t", 0.0) >= 0.20:
                self._last_vtags_t = now
                self.push("vision_tags", {"tags": tag_list})
        except Exception:
            pass

    def _get_active_box_manifest_paths(self) -> List[str]:
        is_room = "phong_rieng" in str(getattr(self, "active_map_file", "") or "")
        is_real = (getattr(self, "active_run_mode", "") == "real") or (not self.use_sim_time and getattr(self, "active_run_mode", "") != "sim")
        if is_real:
            fname = "box_locations_real_room.yaml" if is_room else "box_locations_real_lab.yaml"
            return [
                f"{_WS_ROOT}/src/reald_robotics_real/config/{fname}",
                f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/{fname}",
            ]
        fname = "box_locations_map_phong_rieng.yaml" if is_room else "box_locations.yaml"
        paths = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/{fname}",
            f"{_WS_ROOT}/src/reald_robotics_real/config/{fname}",
            f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/{fname}",
        ]
        if not is_room:
            paths.append(os.path.expanduser("~/RB_warehouse_ws/src/reald_robotics/config/box_locations.yaml"))
        return paths

    def find_box_at_slot(self, shelf_tag_id: int, tier: int = 1) -> Optional[str]:
        """Tìm tên hộp (box_id*) đang nằm tại (shelf_tag_id, tier) trong tồn kho hiện hành."""
        want_tid = int(shelf_tag_id)
        want_t = 2 if (want_tid < 12 and int(tier or 1) == 2) else 1
        for b in self.get_boxes_state():
            if b.get("held"):
                continue
            if b.get("shelf_tag_id") is not None and int(b["shelf_tag_id"]) == want_tid:
                if int(b.get("tier_num", 1) or 1) == want_t:
                    return str(b.get("model_name") or f"box_id{b['aruco_id']}")
        return None

    def _load_box_manifest(self) -> Dict[int, Any]:
        manifest_paths = self._get_active_box_manifest_paths()
        for p in manifest_paths:
            if os.path.exists(p):
                try:
                    mtime = os.path.getmtime(p)
                    cache = getattr(self, "_box_manifest_cache", None)
                    if cache and cache[0] == p and cache[1] == mtime:
                        return cache[2]
                    with open(p, "r", encoding="utf-8") as f:
                        raw = yaml.safe_load(f) or {}
                    boxes = raw.get("boxes", {})
                    data = {int(k): v for k, v in boxes.items()}
                    self._box_manifest_cache = (p, mtime, data)
                    return data
                except Exception:
                    pass
        return {}

    @staticmethod
    def _normalize_box_name_and_id(box_name: Optional[str]) -> Tuple[str, Optional[int]]:
        raw = str(box_name or "").strip()
        if not raw or raw.upper() == "MANUAL":
            return "", None
        if raw.isdigit():
            bid = int(raw)
            return f"box_id{bid}", bid
        if raw.startswith("box_id"):
            try:
                return raw, int(raw.replace("box_id", ""))
            except ValueError:
                return raw, None
        return raw, None

    def _compute_slot_world_pose(
        self, dst_tag: int, dst_tier: int = 1
    ) -> Optional[Tuple[float, float, float, float]]:
        tags_db = self.get_tag_directory()
        tid_i = int(dst_tag)
        tier_i = 2 if (int(dst_tier or 1) == 2 and tid_i < 12) else 1
        tinfo = tags_db.get(tid_i) or tags_db.get(str(tid_i))
        if not tinfo:
            return None
        tp = tinfo.get("tag_pose", {})
        t_nav = tinfo.get("target_pose", {})
        if "x" not in tp or "y" not in tp:
            return None
        slot_yaw = float(t_nav.get("yaw", 0.0))
        depth_in = 0.070 if tid_i < 12 else 0.057
        slot_x = round(float(tp["x"]) + depth_in * math.cos(slot_yaw), 4)
        slot_y = round(float(tp["y"]) + depth_in * math.sin(slot_yaw), 4)
        rest_z = 0.190 if tid_i >= 12 else (0.225 if tier_i == 2 else 0.125)
        return (slot_x, slot_y, rest_z, round(slot_yaw, 4))

    def record_box_picked(self, box_name: Optional[str]):
        """Ghi nhận hộp vừa được gắp khỏi kệ: xóa shelf_tag_id trong cache để kệ nguồn trống ngay."""
        bname, bid = self._normalize_box_name_and_id(box_name)
        if not bname:
            return
        manifest = self._load_box_manifest()
        with self.lock:
            self.attached_box_name = bname
            self.latest_status["attached_box"] = bname
            self.latest_status["holding_box"] = True
            if bid is not None:
                self.latest_status["held_box_tag"] = bid
                entry = manifest.get(bid)
                if isinstance(entry, dict):
                    entry["shelf_tag_id"] = None
                    entry["rack"] = "Đang di chuyển"
                    entry["col_name"] = "Trên tay gắp"

    def record_box_placed(self, box_name: Optional[str], dst_tag: Optional[int], dst_tier: int = 1):
        """Cập nhật tức thì tọa độ live, cache và box_locations.yaml khi hộp vừa đặt lên kệ đích."""
        bname, bid = self._normalize_box_name_and_id(box_name)
        tier_i = 2 if (dst_tag is not None and int(dst_tag) < 12 and int(dst_tier or 1) == 2) else 1
        tier_code = "tray" if (dst_tag is not None and int(dst_tag) >= 12) else ("t2" if tier_i == 2 else "t1")
        pos = self._compute_slot_world_pose(int(dst_tag), dst_tier=tier_i) if dst_tag is not None else None
        manifest = self._load_box_manifest()
        tags_db = self.get_tag_directory()
        rack_label = ""
        col_label = ""
        if dst_tag is not None:
            tid_i = int(dst_tag)
            tinfo = tags_db.get(tid_i) or tags_db.get(str(tid_i)) or {}
            rack_label = str(tinfo.get("group", "") or "")
            raw_name = str(tinfo.get("name", "") or "")
            col_label = raw_name.split(" - ")[-1].strip() if " - " in raw_name else raw_name

        with self.lock:
            self.attached_box_name = ""
            self.latest_status["attached_box"] = ""
            self.latest_status["holding_box"] = False
            self.latest_status["held_box_tag"] = 0
            if bname and pos is not None:
                self.live_box_poses[bname] = pos
            if bid is not None and dst_tag is not None:
                entry = manifest.get(bid)
                if not isinstance(entry, dict):
                    entry = {"model_name": bname, "aruco_id": bid}
                entry["shelf_tag_id"] = int(dst_tag)
                entry["tier"] = tier_code
                if rack_label:
                    entry["rack"] = rack_label
                if col_label:
                    entry["col_name"] = col_label
                if pos is not None:
                    entry["pose"] = {
                        "x": pos[0],
                        "y": pos[1],
                        "z": pos[2],
                        "yaw": pos[3],
                    }
                manifest[bid] = entry

        if bid is not None and dst_tag is not None:
            manifest_paths = self._get_active_box_manifest_paths()
            seen_real = set()
            latest_cache = None
            for p in manifest_paths:
                if not os.path.isdir(os.path.dirname(p)):
                    continue
                rp = os.path.realpath(p)
                if rp in seen_real:
                    continue
                seen_real.add(rp)
                try:
                    data = {}
                    if os.path.isfile(rp):
                        with open(rp, "r", encoding="utf-8") as f:
                            data = yaml.safe_load(f) or {}
                    boxes = data.get("boxes")
                    if not isinstance(boxes, dict):
                        boxes = {}
                    f_entry = boxes.get(bid)
                    if not isinstance(f_entry, dict):
                        f_entry = {"model_name": bname, "aruco_id": bid}
                    f_entry["shelf_tag_id"] = int(dst_tag)
                    f_entry["tier"] = tier_code
                    if rack_label:
                        f_entry["rack"] = rack_label
                    if col_label:
                        f_entry["col_name"] = col_label
                    if pos is not None:
                        f_entry["pose"] = {
                            "x": pos[0],
                            "y": pos[1],
                            "z": pos[2],
                            "yaw": pos[3],
                        }
                    boxes[bid] = f_entry
                    data["boxes"] = boxes
                    with open(rp, "w", encoding="utf-8") as f:
                        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
                    if latest_cache is None:
                        latest_cache = (p, os.path.getmtime(rp), {int(k): v for k, v in boxes.items()})
                except Exception as exc:
                    self.get_logger().warn(f"[MANIFEST] Không thể lưu {rp}: {exc}")
            if latest_cache is not None:
                with self.lock:
                    self._box_manifest_cache = latest_cache

    def _build_box_manifest_entry(
        self, bid: int, tid: int, tier_num: int, tags_db: Optional[Dict[Any, Any]] = None
    ) -> Tuple[Dict[str, Any], Tuple[float, float, float, float]]:
        if tags_db is None:
            tags_db = self.get_tag_directory()
        bname = f"box_id{int(bid)}"
        tid_i = int(tid)
        tier_i = 2 if (tid_i < 12 and int(tier_num or 1) == 2) else 1
        tier_code = "tray" if tid_i >= 12 else ("t2" if tier_i == 2 else "t1")
        tinfo = tags_db.get(tid_i) or tags_db.get(str(tid_i)) or {}
        rack_label = str(
            tinfo.get("group", "")
            or (
                "Kệ IN (ke_in)"
                if tid_i in (0, 1)
                else ("Kệ Lưu Kho (Storage)" if tid_i in (3, 4) else f"Kệ OUT ({tid_i})")
            )
        )
        raw_name = str(tinfo.get("name", "") or "")
        col_label = (
            raw_name.split(" - ")[-1].strip()
            if " - " in raw_name
            else (raw_name or f"Cột {1 if tid_i in (0, 3, 12, 15) else 2}")
        )
        pos = self._compute_slot_world_pose(tid_i, dst_tier=tier_i)
        if pos is None:
            pos = (0.0, 0.0, 0.190 if tid_i >= 12 else (0.225 if tier_i == 2 else 0.125), 0.0)
        entry = {
            "model_name": bname,
            "aruco_id": int(bid),
            "shelf_tag_id": tid_i,
            "rack": rack_label,
            "col_name": col_label,
            "tier": tier_code,
            "pose": {
                "x": round(float(pos[0]), 4),
                "y": round(float(pos[1]), 4),
                "z": round(float(pos[2]), 4),
                "yaw": round(float(pos[3]), 4),
            },
        }
        return entry, pos

    def _persist_boxes_manifest(
        self, new_boxes: Dict[int, Dict[str, Any]]
    ) -> Tuple[bool, List[Dict[str, Any]]]:
        """Ghi đè manifest YAML hiện hành, đồng bộ hộp 3D Gazebo (nếu mô phỏng) và đẩy WebSocket."""
        ordered_boxes = {int(k): new_boxes[k] for k in sorted(new_boxes.keys())}
        new_live_poses: Dict[str, Tuple[float, float, float, float]] = {}
        for bid, entry in ordered_boxes.items():
            bp = entry.get("pose", {})
            new_live_poses[f"box_id{bid}"] = (
                float(bp.get("x", 0.0)),
                float(bp.get("y", 0.0)),
                float(bp.get("z", 0.125)),
                float(bp.get("yaw", 0.0)),
            )

        # 1) Ghi đè tất cả file manifest YAML của chế độ & map hiện hành
        manifest_paths = self._get_active_box_manifest_paths()
        seen_real = set()
        latest_cache = None
        for p in manifest_paths:
            if not os.path.isdir(os.path.dirname(p)):
                continue
            rp = os.path.realpath(p)
            if rp in seen_real:
                continue
            seen_real.add(rp)
            try:
                with open(rp, "w", encoding="utf-8") as f:
                    yaml.safe_dump({"boxes": ordered_boxes}, f, allow_unicode=True, sort_keys=False)
                if latest_cache is None:
                    latest_cache = (p, os.path.getmtime(rp), {int(k): dict(v) for k, v in ordered_boxes.items()})
            except Exception as exc:
                self.get_logger().warn(f"[MANIFEST] Không thể ghi {rp}: {exc}")

        is_real_mode = (getattr(self, "active_run_mode", "") == "real") or (
            not self.use_sim_time and getattr(self, "active_run_mode", "") != "sim"
        )

        # 2) Nếu đang chạy Gazebo mô phỏng -> dịch chuyển tức thì hộp 3D về đúng ô (hoặc cất hộp thừa ra ngoài biên)
        gz_synced = False
        if (not is_real_mode) and HAS_GAZEBO_MSGS and self.cli_set_entity_state is not None:
            with self.lock:
                gz_recent = (time.time() - self._last_gazebo_seen_t) < 4.0
                existing_models = set(self._gazebo_model_names)
            if gz_recent or self.cli_set_entity_state.service_is_ready():
                park_idx = 0
                for bid_chk in range(22, 36):
                    mname = f"box_id{bid_chk}"
                    if mname in existing_models and bid_chk not in ordered_boxes:
                        self._set_gazebo_entity_pose(mname, 99.0 + park_idx * 0.5, 99.0, 0.05, 0.0)
                        park_idx += 1
                        gz_synced = True
                for bid, entry in ordered_boxes.items():
                    mname = f"box_id{bid}"
                    bp = entry["pose"]
                    if mname in existing_models:
                        self._set_gazebo_entity_pose(mname, bp["x"], bp["y"], bp["z"] + 0.005, bp["yaw"])
                        gz_synced = True
                    elif self.cli_spawn_entity is not None and self.cli_spawn_entity.service_is_ready():
                        try:
                            is_room = "phong_rieng" in str(getattr(self, "active_map_file", "") or "")
                            wfname = "warehouse_phong_rieng.world" if is_room else "warehouse.world"
                            wpath = next(
                                (
                                    c for c in (
                                        f"{_WS_ROOT}/src/reald_robotics_sim/worlds/{wfname}",
                                        f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/worlds/{wfname}",
                                    )
                                    if os.path.isfile(c)
                                ),
                                None,
                            )
                            if wpath:
                                tree = ET.parse(wpath)
                                tpl = None
                                for m_el in tree.getroot().findall(".//world/model"):
                                    if m_el.attrib.get("name", "") == "box_id22":
                                        tpl = m_el
                                        break
                                if tpl is not None:
                                    tpl.attrib["name"] = mname
                                    p_el = tpl.find("pose")
                                    if p_el is not None:
                                        tpl.remove(p_el)
                                    ipose = Pose()
                                    ipose.position.x = float(bp["x"])
                                    ipose.position.y = float(bp["y"])
                                    ipose.position.z = float(bp["z"]) + 0.005
                                    ipose.orientation.z = math.sin(float(bp["yaw"]) * 0.5)
                                    ipose.orientation.w = math.cos(float(bp["yaw"]) * 0.5)
                                    sreq = SpawnEntity.Request()
                                    sreq.name = mname
                                    sreq.xml = f'<sdf version="1.6">{ET.tostring(tpl, encoding="unicode")}</sdf>'
                                    sreq.robot_namespace = ""
                                    sreq.initial_pose = ipose
                                    sreq.reference_frame = "world"
                                    fut = self.cli_spawn_entity.call_async(sreq)
                                    self._wait_future(fut, timeout_s=2.5)
                                    gz_synced = True
                        except Exception as exc:
                            self.get_logger().warn(f"[MANIFEST] Spawn {mname} trong Gazebo thất bại: {exc}")

        # 3) Cập nhật RAM cache & đẩy WebSocket ngay
        with self.lock:
            self.attached_box_name = ""
            self.latest_status["attached_box"] = ""
            self.latest_status["holding_box"] = False
            self.latest_status["held_box_tag"] = 0
            self.live_box_poses = {} if is_real_mode else dict(new_live_poses)
            self._box_manifest_cache = latest_cache

        boxes_now = self.get_boxes_state()
        self.push("boxes", {"boxes": boxes_now})
        self.push("robot_status", self.get_robot_status())
        return gz_synced, boxes_now

    def reset_boxes(self, preset: str = "default") -> Tuple[bool, str, List[Dict[str, Any]]]:
        """Reset tồn kho hộp hàng về cấu hình mẫu (đồng bộ cả YAML, cache, và Gazebo nếu đang mô phỏng)."""
        p_key = str(preset or "default").strip().lower()
        presets: Dict[str, Tuple[str, List[Tuple[int, int, int]]]] = {
            "default": (
                "Mặc định (Kệ IN: Full T1 #0,#1 + T2 #0 = 3 kiện; Kệ Lưu Kho & OUT trống)",
                [(22, 0, 1), (23, 1, 1), (24, 0, 2)],
            ),
            "full_in": (
                "Full Kệ IN (T1 #0,#1 + T2 #0,#1 = 4 kiện; Kệ Lưu Kho & OUT trống)",
                [(22, 0, 1), (23, 1, 1), (24, 0, 2), (25, 1, 2)],
            ),
            "storage_3": (
                "Sẵn Kệ Lưu Kho (T1 #3,#4 + T2 #3 = 3 kiện để test Xuất kho; IN & OUT trống)",
                [(22, 3, 1), (23, 4, 1), (24, 3, 2)],
            ),
            "empty": (
                "Trống toàn bộ kệ (0 kiện)",
                [],
            ),
        }
        if p_key not in presets:
            p_key = "default"
        label, specs = presets[p_key]

        tags_db = self.get_tag_directory()
        new_boxes: Dict[int, Dict[str, Any]] = {}
        for bid, tid, tier_num in specs:
            entry, _ = self._build_box_manifest_entry(bid, tid, tier_num, tags_db=tags_db)
            new_boxes[bid] = entry

        gz_synced, boxes_now = self._persist_boxes_manifest(new_boxes)
        gz_note = " + đã xếp lại hộp trong Gazebo 3D" if gz_synced else ""
        msg = f"🔄 Đã reset hàng về chế độ: {label}{gz_note}."
        self.get_logger().info(f"[RESET_BOXES] {msg}")
        return True, msg, boxes_now

    def manual_edit_slot(
        self,
        action: str,
        shelf_tag_id: int,
        tier: int = 1,
        dst_tag_id: Optional[int] = None,
        dst_tier: int = 1,
        box_id: Optional[int] = None,
    ) -> Tuple[bool, str, List[Dict[str, Any]]]:
        """Sắp xếp hàng thủ công (Thêm / Gỡ / Chuyển giữa 2 ô bất kỳ) không chạy robot."""
        act = str(action or "toggle").strip().lower()
        src_tid = int(shelf_tag_id)
        src_t = 2 if (src_tid < 12 and int(tier or 1) == 2) else 1

        # Đọc tồn kho hiện hành vào dict độc lập để chỉnh sửa an toàn
        cur_manifest = self._load_box_manifest()
        boxes_dict: Dict[int, Dict[str, Any]] = {}
        for k, v in cur_manifest.items():
            if isinstance(v, dict):
                boxes_dict[int(k)] = dict(v)

        def _entry_tier(ent: Dict[str, Any], tid_v: int) -> int:
            if tid_v >= 12:
                return 1
            tc = str(ent.get("tier", "") or "").strip().lower()
            if tc in ("t2", "2"):
                return 2
            if tc in ("t1", "1"):
                return 1
            z_v = float((ent.get("pose") or {}).get("z", 0.125) or 0.125)
            return 2 if z_v >= 0.175 else 1

        def _find_bid_at(tid_v: int, t_v: int) -> Optional[int]:
            for bid_k in sorted(boxes_dict.keys()):
                ent = boxes_dict[bid_k]
                raw_st = ent.get("shelf_tag_id")
                if raw_st is None:
                    continue
                if int(raw_st) == tid_v and _entry_tier(ent, tid_v) == t_v:
                    return bid_k
            return None

        tags_db = self.get_tag_directory()

        def _slot_human(tid_v: int, t_v: int) -> str:
            tinfo = tags_db.get(tid_v) or tags_db.get(str(tid_v)) or {}
            nm = str(tinfo.get("name", f"Tag #{tid_v}"))
            return nm if tid_v >= 12 else f"{nm} · Tầng {t_v}"

        if act == "move":
            if dst_tag_id is None:
                return False, "Thiếu ô đích để chuyển hàng.", self.get_boxes_state()
            d_tid = int(dst_tag_id)
            d_t = 2 if (d_tid < 12 and int(dst_tier or 1) == 2) else 1
            if src_tid == d_tid and src_t == d_t:
                return False, "Ô nguồn và ô đích đang trùng nhau.", self.get_boxes_state()
            src_bid = _find_bid_at(src_tid, src_t)
            if src_bid is None:
                return False, f"Ô nguồn ({_slot_human(src_tid, src_t)}) đang trống!", self.get_boxes_state()
            dst_bid = _find_bid_at(d_tid, d_t)
            if dst_bid is not None:
                return False, f"Ô đích ({_slot_human(d_tid, d_t)}) đã có Kiện #{dst_bid}!", self.get_boxes_state()

            entry, _ = self._build_box_manifest_entry(src_bid, d_tid, d_t, tags_db=tags_db)
            boxes_dict[src_bid] = entry
            gz_synced, boxes_now = self._persist_boxes_manifest(boxes_dict)
            gz_note = " (đã đồng bộ Gazebo)" if gz_synced else ""
            msg = f"↔️ Đã chuyển thủ công Kiện #{src_bid}: {_slot_human(src_tid, src_t)} ➔ {_slot_human(d_tid, d_t)}{gz_note}."
            self.get_logger().info(f"[MANUAL_BOX] {msg}")
            return True, msg, boxes_now

        existing_bid = _find_bid_at(src_tid, src_t)
        if act == "remove" or (act == "toggle" and existing_bid is not None):
            if existing_bid is None:
                return False, f"Ô {_slot_human(src_tid, src_t)} vốn đã trống.", self.get_boxes_state()
            boxes_dict.pop(existing_bid, None)
            gz_synced, boxes_now = self._persist_boxes_manifest(boxes_dict)
            gz_note = " (đã đồng bộ Gazebo)" if gz_synced else ""
            msg = f"➖ Đã gỡ thủ công Kiện #{existing_bid} khỏi {_slot_human(src_tid, src_t)}{gz_note}."
            self.get_logger().info(f"[MANUAL_BOX] {msg}")
            return True, msg, boxes_now

        if act in ("add", "toggle"):
            if existing_bid is not None:
                return False, f"Ô {_slot_human(src_tid, src_t)} đã có Kiện #{existing_bid}.", self.get_boxes_state()
            # Cấp mã kiện trống nhỏ nhất bắt đầu từ 22 (22, 23, 24, 25, ...)
            if box_id is not None and int(box_id) not in boxes_dict:
                new_bid = int(box_id)
            else:
                new_bid = 22
                while new_bid in boxes_dict:
                    new_bid += 1
            entry, _ = self._build_box_manifest_entry(new_bid, src_tid, src_t, tags_db=tags_db)
            boxes_dict[new_bid] = entry
            gz_synced, boxes_now = self._persist_boxes_manifest(boxes_dict)
            gz_note = " (đã đồng bộ Gazebo)" if gz_synced else ""
            msg = f"➕ Đã đặt thủ công Kiện #{new_bid} vào {_slot_human(src_tid, src_t)}{gz_note}."
            self.get_logger().info(f"[MANUAL_BOX] {msg}")
            return True, msg, boxes_now

        return False, f"Thao tác không hợp lệ: {act}", self.get_boxes_state()

    def resolve_box_to_tag(self, box_id: int) -> Tuple[Optional[int], str]:
        """Tìm ID Tag kệ đang chứa hộp box_id<box_id> (ưu tiên pose Gazebo live, fallback box_locations.yaml)."""
        tags_db = self.get_tag_directory()
        manifest = self._load_box_manifest()
        cand_name = f"box_id{int(box_id)}"

        with self.lock:
            live_pose = self.live_box_poses.get(cand_name)

        if live_pose is not None:
            bx, by, bz, _ = live_pose
            best_tid, best_d = None, 999.0
            for tid_raw, info in tags_db.items():
                tid = int(tid_raw)
                if tid in (21, 45):
                    continue
                tp = info.get("tag_pose", {})
                d = math.hypot(bx - float(tp.get("x", 0.0)), by - float(tp.get("y", 0.0)))
                if d < best_d:
                    best_tid, best_d = tid, d
            if best_tid is not None:
                tname = tags_db.get(best_tid, tags_db.get(str(best_tid), {})).get("name", f"Tag {best_tid}")
                return best_tid, f"{tname} ({bx:.2f}, {by:.2f}, z={bz:.2f})"

        entry = manifest.get(int(box_id))
        if entry and entry.get("shelf_tag_id") is not None:
            p = entry.get("pose", {})
            desc = (
                f"{entry.get('rack', '')} {entry.get('col_name', '')} {entry.get('tier', '')} "
                f"@ ({p.get('x', 0):.2f}, {p.get('y', 0):.2f}, z={p.get('z', 0):.2f})"
            )
            return int(entry["shelf_tag_id"]), desc
        return None, ""

    def resolve_target_pose(self, target_id: int) -> Tuple[Optional[float], Optional[float], Optional[float], str, Optional[int]]:
        """Giải mã Tag kệ (0..20, 45) hoặc Hộp ArUco (22..44) sang tọa độ điều hướng (x, y, yaw)."""
        tid = int(target_id)
        tags_db = self.get_tag_directory()
        entry = tags_db.get(tid) or tags_db.get(str(tid))
        if entry and "target_pose" in entry:
            tp = entry["target_pose"]
            yaw = 0.0 if tid in (21, 45) else float(tp.get("yaw", 0.0))
            return float(tp["x"]), float(tp["y"]), yaw, str(entry.get("name", f"Tag {tid}")), tid

        if tid >= 22 and tid != 45:
            shelf_tid, desc = self.resolve_box_to_tag(tid)
            if shelf_tid is not None:
                s_entry = tags_db.get(shelf_tid) or tags_db.get(str(shelf_tid))
                if s_entry and "target_pose" in s_entry:
                    tp = s_entry["target_pose"]
                    return (
                        float(tp["x"]),
                        float(tp["y"]),
                        float(tp.get("yaw", 0.0)),
                        f"Hộp ArUco #{tid} → {desc}",
                        shelf_tid,
                    )
        return None, None, None, "", None

    def get_boxes_state(self) -> List[Dict[str, Any]]:
        """Trả danh sách các hộp hàng ArUco hiện có trong kho (kèm tọa độ live từ Gazebo nếu có)."""
        is_real_mode = (getattr(self, "active_run_mode", "") == "real") or (
            not self.use_sim_time and getattr(self, "active_run_mode", "") != "sim"
        )
        with self.lock:
            # Chế độ Chạy Thực: bỏ qua live_box_poses từ Gazebo để không bị trôi hộp mô phỏng sang bản đồ thật,
            # mà đọc tồn kho thực tế từ box_locations_real_*.yaml
            live_copy = {} if is_real_mode else dict(self.live_box_poses)
            attached_name = self.attached_box_name
            m_meta = dict(self.live_map_meta)
        manifest = self._load_box_manifest()
        tags_db = self.get_tag_directory()

        # Ràng buộc biên bản đồ hiện hành để không bao giờ vẽ nhầm hộp cũ từ map khác lơ lửng ngoài biên
        mw = int(m_meta.get("width", 0))
        mh = int(m_meta.get("height", 0))
        mres = float(m_meta.get("resolution", 0.03) or 0.03)
        if mw > 0 and mh > 0:
            min_bx = float(m_meta.get("origin_x", -2.0))
            max_bx = min_bx + mw * mres
            min_by = float(m_meta.get("origin_y", -3.0))
            max_by = min_by + mh * mres
        elif "phong_rieng" in str(getattr(self, "active_map_file", "") or ""):
            min_bx, max_bx, min_by, max_by = -1.65, 2.15, -2.50, 1.35
        else:
            min_bx, max_bx, min_by, max_by = -2.0, 7.5, -3.5, 3.5

        box_ids = set(manifest.keys())
        for mname, bpose in live_copy.items():
            if mname.startswith("box_id"):
                bx_l, by_l = bpose[0], bpose[1]
                if mname != attached_name and (bx_l < min_bx or bx_l > max_bx or by_l < min_by or by_l > max_by):
                    continue
                try:
                    box_ids.add(int(mname.replace("box_id", "")))
                except ValueError:
                    pass

        items: List[Dict[str, Any]] = []
        for bid in sorted(box_ids):
            mname = f"box_id{bid}"
            m_entry = manifest.get(bid, {})
            m_pose = m_entry.get("pose", {})
            if mname in live_copy:
                x, y, z, yaw = live_copy[mname]
                live = True
                if mname != attached_name and (x < min_bx or x > max_bx or y < min_by or y > max_by or z < 0.02):
                    continue
            else:
                x = round(float(m_pose.get("x", 0.0)), 4)
                y = round(float(m_pose.get("y", 0.0)), 4)
                z = round(float(m_pose.get("z", 0.125)), 4)
                yaw = round(float(m_pose.get("yaw", 0.0)), 4)
                live = False

            shelf_tid = m_entry.get("shelf_tag_id")
            resolved_from_live = False
            if mname == attached_name:
                shelf_tid = None
            elif live and tags_db:
                best_tid, best_d = None, 999.0
                for raw_t, tinfo in tags_db.items():
                    t_int = int(raw_t)
                    if t_int in (21, 45):
                        continue
                    tp = tinfo.get("tag_pose", {})
                    d = math.hypot(x - float(tp.get("x", 0.0)), y - float(tp.get("y", 0.0)))
                    if d < best_d:
                        best_tid, best_d = t_int, d
                if best_tid is not None and best_d < 0.38:
                    shelf_tid = best_tid
                    resolved_from_live = True
                else:
                    shelf_tid = None

            tinfo = tags_db.get(shelf_tid) or tags_db.get(str(shelf_tid)) or {}
            if resolved_from_live:
                rack = tinfo.get("group", "")
                col_name = tinfo.get("name", "")
            elif shelf_tid is not None:
                rack = m_entry.get("rack") or tinfo.get("group", "")
                col_name = m_entry.get("col_name") or tinfo.get("name", "")
            else:
                rack = "Hành lang"
                col_name = "Đang di chuyển"

            raw_m_tier = str(m_entry.get("tier") or "").strip().lower()
            if shelf_tid is not None and int(shelf_tid) >= 12:
                tier_num = 1
                tier_code = "tray"
                tier = "Khay xuất"
            elif (live and z >= 0.185) or (not live and (raw_m_tier in ("t2", "2", "tầng 2") or z >= 0.185)):
                tier_num = 2
                tier_code = "t2"
                tier = "Tầng 2"
            else:
                tier_num = 1
                tier_code = "t1"
                tier = "Tầng 1"
            items.append({
                "aruco_id": bid,
                "model_name": mname,
                "shelf_tag_id": int(shelf_tid) if shelf_tid is not None else None,
                "rack": rack,
                "col_name": col_name,
                "tier": tier,
                "tier_num": tier_num,
                "tier_code": tier_code,
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
                "held": (mname == attached_name),
                "live": live,
            })
        return items

    def _set_gazebo_entity_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> bool:
        if not HAS_GAZEBO_MSGS or EntityState is None or self.cli_set_entity is None:
            return False
        if not self.cli_set_entity.wait_for_service(timeout_sec=0.4):
            return False
        req = SetEntityState.Request()
        st = EntityState()
        st.name = name
        st.reference_frame = "world"
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = float(z)
        st.pose.orientation.z = math.sin(yaw * 0.5)
        st.pose.orientation.w = math.cos(yaw * 0.5)
        req.state = st
        fut = self.cli_set_entity.call_async(req)
        t0 = time.time()
        while not fut.done() and (time.time() - t0 < 1.0):
            time.sleep(0.02)
        return bool(fut.done() and fut.result() and fut.result().success)

    def randomize_boxes_live(
        self,
        count: int = 5,
        seed: Optional[int] = None,
        allowed_tiers: Optional[List[str]] = None,
    ) -> Tuple[bool, str, List[Dict[str, Any]]]:
        """Xếp ngẫu nhiên các hộp trơn trên kệ (mỗi cột tối đa 1 hộp, không chồng lấn) và cập nhật Gazebo."""
        script_candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/scripts/randomize_boxes.py",
            f"{_WS_ROOT}/install/reald_robotics_sim/lib/reald_robotics_sim/randomize_boxes.py",
        ]
        script_path = next((p for p in script_candidates if os.path.exists(p)), None)
        if not script_path:
            return False, "Không tìm thấy module randomize_boxes.py", []

        try:
            spec = importlib.util.spec_from_file_location("randomize_boxes", script_path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            eff_tiers = allowed_tiers or ["t1"]
            max_cnt = 12 if "t2" in eff_tiers else 7
            prof = "room" if "phong_rieng" in str(getattr(self, "active_map_file", "") or "") else "lab"
            layout = mod.randomize_world(
                count=max(1, min(max_cnt, int(count))),
                seed=seed,
                allowed_tiers=eff_tiers,
                map_profile=prof,
            )
        except Exception as e:
            return False, f"Lỗi tạo bố cục hộp ngẫu nhiên: {e}", []

        moved = 0
        if HAS_GAZEBO_MSGS and self.cli_set_entity is not None and self.cli_set_entity.wait_for_service(timeout_sec=1.5):
            # Đặt hộp lên lưới chờ cao 1.50m rồi hạ xuống vị trí mới chống va chạm chồng lấn
            held_name = self.attached_box_name
            used_ids = {int(item["aruco_id"]) for item in layout}
            for idx, item in enumerate(layout):
                if item["model_name"] == held_name:
                    continue
                self._set_gazebo_entity_pose(
                    item["model_name"],
                    0.50 + 0.35 * (idx % 8),
                    0.20 + 0.35 * (idx // 8),
                    1.50,
                    0.0,
                )
            # Cất các hộp thừa (không dùng trong bố cục mới) ra ngoài phạm vi nhà kho
            all_ids = getattr(mod, "ALL_BOX_IDS", list(range(22, 45)))
            unused_ids = [bid for bid in all_ids if bid not in used_ids]
            for idx, bid in enumerate(unused_ids):
                mname = f"box_id{bid}"
                if mname == held_name:
                    continue
                self._set_gazebo_entity_pose(mname, -10.0 - 0.3 * idx, -10.0, 0.025, 0.0)
            time.sleep(0.15)
            for item in layout:
                if item["model_name"] == held_name:
                    continue
                if self._set_gazebo_entity_pose(
                    item["model_name"],
                    item["x"],
                    item["y"],
                    item["z"],
                    item["yaw"],
                ):
                    moved += 1
            time.sleep(0.1)

        boxes = self.get_boxes_state()
        tier_label = "Tầng 1 & Tầng 2" if "t2" in (allowed_tiers or ["t1"]) else "Tầng 1"
        self.push("boxes_update", {"boxes": boxes})
        msg = (
            f"🎲 Đã xếp ngẫu nhiên {len(layout)} hộp trơn ({tier_label}, không chồng lấn — Gazebo live: {moved}/{len(layout)})."
            if moved > 0
            else f"🎲 Đã cập nhật bố cục {len(layout)} hộp trơn ({tier_label}) vào world & manifest."
        )
        self.push("notification", {"level": "success", "text": msg})
        return True, msg, boxes

    def send_target_tag_id(self, tag_id: int) -> Tuple[bool, str]:
        tid = int(tag_id)
        msg = Int32()
        msg.data = tid
        self.pub_target_tag_id.publish(msg)

        tx, ty, tyaw, desc, shelf_tid = self.resolve_target_pose(tid)
        if tx is not None:
            self.send_nav_goal(tx, ty, tyaw)
            note = f"🧭 Đang điều hướng tới Tag #{tid} ({desc}) @ ({tx:.2f}, {ty:.2f})"
            self.push("notification", {"level": "info", "text": note})
            self.get_logger().info(f"[WEB] {note}")
            return True, note

        self.get_logger().info(f"[WEB] Đã gửi ArUco Tag ID: {tid} (chỉ publish /target_tag_id)")
        return True, f"Đã gửi ArUco Tag ID {tid}"

    def get_tag_directory(self) -> Dict[str, Any]:
        cfg_paths = []
        active_tag = getattr(self, "active_tag_yaml_path", "").strip()
        if active_tag:
            cfg_paths.append(active_tag)
        if self.use_sim_time or getattr(self, "active_run_mode", "real") == "sim":
            cfg_paths.extend([
                f"{_WS_ROOT}/src/reald_robotics_sim/config/tag_locations.yaml",
                f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
                os.path.expanduser("~/RB_warehouse_ws/src/reald_robotics/config/tag_locations.yaml"),
                os.path.join(os.path.dirname(__file__), "..", "..", "reald_robotics_sim", "config", "tag_locations.yaml"),
            ])
        else:
            cfg_paths.extend([
                f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
                f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/tag_locations.yaml",
                f"{_WS_ROOT}/src/reald_robotics_sim/config/tag_locations.yaml",
            ])
        for p in cfg_paths:
            if os.path.exists(p):
                try:
                    mtime = os.path.getmtime(p)
                    cache = getattr(self, "_tag_dir_cache", None)
                    if cache and cache[0] == p and cache[1] == mtime:
                        return cache[2]
                    with open(p, "r", encoding="utf-8") as f:
                        data = (yaml.safe_load(f) or {}).get("tags", {})
                    self._tag_dir_cache = (p, mtime, data)
                    return data
                except Exception:
                    pass
        return {}

    def cb_vision_tags(self, msg: TagArray):
        cam = msg.camera
        tag_list = []
        for t in msg.tags:
            tag_list.append({
                "id": int(t.id),
                "type": "shelf" if t.id < 20 else ("station" if t.id in (30, 31, 34, 35, 36, 37) else "box"),
                "reproj_error": round(float(getattr(t, "reproj_error_px", getattr(t, "reproj_error", 0.0))), 2),
                "dist": round(math.sqrt(t.pose_base.pose.position.x**2 + t.pose_base.pose.position.y**2), 3),
            })
        with self.lock:
            if "dock" in cam:
                self.dock_tags_detected = tag_list
            elif "hand" in cam:
                self.hand_tags_detected = tag_list

    def cb_dock_debug_image(self, msg: Image):
        self.last_debug_img_time = time.time()
        self._process_image(msg, is_dock=True)

    def cb_dock_raw_image(self, msg: Image):
        now = time.time()
        # Ưu tiên /camera/aruco_debug nếu đang phát để tránh nhấp nháy & tốn CPU
        if now - self.last_debug_img_time < 0.8:
            return
        if now - self.last_dock_img_time > 0.08:
            self._process_image(msg, is_dock=True)

    def cb_dock_compressed_image(self, msg: CompressedImage):
        """Fallback trực tiếp luồng JPEG từ Pi 4 (/camera/image_raw/compressed) khi không có /camera/aruco_debug."""
        now = time.time()
        if now - self.last_debug_img_time < 0.8:
            return
        if now - self.last_dock_img_time < 0.08:
            return
        raw = bytes(msg.data)
        if not raw:
            return
        self.last_dock_img_time = now
        with self.lock:
            self.latest_dock_jpeg = raw
            self.dock_frame_seq += 1

    def cb_hand_debug_image(self, msg: Image):
        self._process_image(msg, is_dock=False)

    def cb_hand_raw_image(self, msg: Image):
        if time.time() - self.last_hand_img_time > 0.09:
            self._process_image(msg, is_dock=False)

    def _process_image(self, msg: Image, is_dock: bool):
        now = time.time()
        last_t = self.last_dock_img_time if is_dock else self.last_hand_img_time
        if now - last_t < 0.09:
            return
        if is_dock:
            self.last_dock_img_time = now
        else:
            self.last_hand_img_time = now

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            h, w = cv_img.shape[:2]
            if w > 640:
                new_h = max(1, int(round(h * (640.0 / w))))
                cv_img = cv2.resize(cv_img, (640, new_h), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", cv_img, [int(cv2.IMWRITE_JPEG_QUALITY), 68])
            if ok:
                data = buf.tobytes()
                with self.lock:
                    if is_dock:
                        self.latest_dock_jpeg = data
                        self.dock_frame_seq += 1
                    else:
                        self.latest_hand_jpeg = data
                        self.hand_frame_seq += 1
        except Exception:
            pass

    def get_dock_frame(self) -> bytes:
        with self.lock:
            if self.latest_dock_jpeg:
                return self.latest_dock_jpeg
        return make_placeholder_frame("DOCK CAMERA: Dang ket noi...")

    def get_dock_frame_with_seq(self) -> Tuple[int, bytes]:
        with self.lock:
            if self.latest_dock_jpeg:
                return self.dock_frame_seq, self.latest_dock_jpeg
        return 0, make_placeholder_frame("DOCK CAMERA: Dang ket noi...")

    def get_hand_frame(self) -> bytes:
        with self.lock:
            if self.latest_hand_jpeg:
                return self.latest_hand_jpeg
        return make_placeholder_frame("HAND CAMERA: Dang ket noi...")

    def get_vision_telemetry(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "dock_tags": list(self.dock_tags_detected),
                "hand_tags": list(self.hand_tags_detected),
                "has_dock_feed": bool(self.latest_dock_jpeg and time.time() - self.last_dock_img_time < 3.0),
                "has_hand_feed": bool(self.latest_hand_jpeg and time.time() - self.last_hand_img_time < 3.0),
            }

    # ── Điều khiển Tay Máy & Kẹp V3 Robot từ Web ──────────────────────────────
    def trigger_gripper(self, state: bool) -> Tuple[bool, str]:
        if self.cli_gripper.service_is_ready():
            req = SetBool.Request()
            req.data = bool(state)
            self.cli_gripper.call_async(req)
        cmd = "close" if state else "open"
        ok, _ = self.send_arm_command(cmd)
        msg = "Đã đóng ngón kẹp giữ hộp" if state else "Đã mở rộng ngón kẹp"
        self.push("notification", {"level": "info", "text": f"🦾 {msg}"})
        return ok, msg

    def trigger_arm_pose(self, pose_name: str) -> Tuple[bool, str]:
        ARM_CMD_MAP = {
            "HOME": "home",
            "STOW": "home",
            "CARRY": "carry",
            "PRE_SLOT_HOVER": "carry",
            "TRAY_HOVER": "carry",
            "PICK": "pick",
            "PLACE": "place",
            "OPEN": "open",
            "CLOSE": "close",
            "PRE_SLOT_1": "joints:0.045,0.28,-0.52,0.48,-0.48",
            "OBSERVE_1": "joints:0.045,0.28,-0.52,0.48,-0.48",
            "TOUCH_1": "joints:0.042,0.10,-0.20,0.48,-0.48",
            "PRE_SLOT_TIER_1": "joints:0.045,0.28,-0.52,0.48,-0.48",
            "OBSERVE_TIER_1": "joints:0.045,0.28,-0.52,0.48,-0.48",
            "TOUCH_TIER_1": "joints:0.042,0.10,-0.20,0.48,-0.48",
            "PRE_SLOT_2": "joints:0.145,0.28,-0.52,0.48,-0.48",
            "OBSERVE_2": "joints:0.145,0.28,-0.52,0.48,-0.48",
            "TOUCH_2": "joints:0.142,0.10,-0.20,0.48,-0.48",
            "PRE_SLOT_TIER_2": "joints:0.145,0.28,-0.52,0.48,-0.48",
            "OBSERVE_TIER_2": "joints:0.145,0.28,-0.52,0.48,-0.48",
            "TOUCH_TIER_2": "joints:0.142,0.10,-0.20,0.48,-0.48",
            "OBSERVE_TRAY": "joints:0.106,0.28,-0.52,0.48,-0.48",
            "TRAY_TOUCH": "joints:0.106,0.10,-0.20,0.48,-0.48",
            "STATION_IN_HOVER": "joints:0.045,0.28,-0.52,0.48,-0.48",
            "STATION_OUT_HOVER": "joints:0.106,0.28,-0.52,0.48,-0.48",
        }
        p_upper = pose_name.strip().upper()
        if p_upper not in ARM_CMD_MAP:
            return False, f"Tư thế '{pose_name}' không hợp lệ"

        cmd = ARM_CMD_MAP[p_upper]
        self.send_arm_command(cmd)
        return True, f"Đã gửi lệnh tay máy về tư thế {p_upper} ({cmd})"

    def clear_station_out(self) -> Tuple[bool, str]:
        """Gọi service /wh/clear_station_out để dọn sạch bàn xuất hàng."""
        if not self.cli_clear_out.wait_for_service(timeout_sec=1.5):
            return False, "Dịch vụ /wh/clear_station_out không sẵn sàng"
        req = Trigger.Request()
        fut = self.cli_clear_out.call_async(req)
        # Vì gọi từ async route FastAPI trong thread pool, ta có thể đợi một chút
        t0 = time.time()
        while not fut.done() and (time.time() - t0 < 3.0):
            time.sleep(0.05)
        if fut.done() and fut.result():
            return fut.result().success, fut.result().message
        return False, "Timeout khi chờ dịch vụ dọn bàn trạm OUT"

    def replenish_station_in(self) -> Tuple[bool, str]:
        """Gọi service /wh/replenish_station_in để tiếp thêm phôi vào trạm IN."""
        if not self.cli_replenish_in.wait_for_service(timeout_sec=1.5):
            return False, "Dịch vụ /wh/replenish_station_in không sẵn sàng"
        req = Trigger.Request()
        fut = self.cli_replenish_in.call_async(req)
        t0 = time.time()
        while not fut.done() and (time.time() - t0 < 3.0):
            time.sleep(0.05)
        if fut.done() and fut.result():
            return fut.result().success, fut.result().message
        return False, "Timeout khi chờ dịch vụ tiếp thêm phôi trạm IN"

