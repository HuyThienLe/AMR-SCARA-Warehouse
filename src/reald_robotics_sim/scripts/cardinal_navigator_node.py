#!/usr/bin/env python3
"""cardinal_navigator_node.py – Bộ điều hướng A* hướng đầu về phía trước (Head-First Mecanum) + Tự kiểm tra định vị AMCL.

Quy tắc chuyển động:
1. Kiểm tra AMCL đã khóa vị trí & hướng đầu trong bản đồ trước khi xuất phát (WAIT_LOCALIZE).
2. Xoay đầu robot (+X: Camera + Tay gắp) hướng theo tiếp tuyến lộ trình A* trước khi tiến (ALIGN_PATH).
3. Bám đường hướng đầu về phía trước (vx > 0, bù trượt ngang nhẹ vy, giữ hướng wz) và tự lùi tìm đường khi gặp vật cản.
4. Khi tới đích, xoay đầu chính xác theo hướng goal_yaw (kệ hàng hoặc HOME) trước khi hoàn tất (ALIGN_GOAL).
"""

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

import re
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)

import rclpy
from rclpy.clock import Clock, ClockType
from builtin_interfaces.msg import Duration as MsgDuration
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from astar import AStarPlanner

def _load_arm_home_joints() -> List[float]:
    """Đọc trực tiếp GAP_X, GAP_Y, THU_X, THU_Y từ datn.ino để luôn đồng bộ 1:1 với arm_pick_node.py."""
    gap_x_deg, gap_y_deg, thu_x_deg, thu_y_deg = 93.39, 61.36, 0.0, 0.0
    for p in (
        os.path.expanduser("~/RB_warehouse_ws/datn.ino"),
        f"{_WS_ROOT}/src/reald_robotics_real/config/datn.ino",
    ):
        if os.path.isfile(p):
            try:
                raw = open(p, "r", encoding="utf-8", errors="ignore").read()
                text = re.sub(r"/\*.*?\*/", "", raw, flags=re.S)
                text = re.sub(r"//[^\n]*", "", text)
                def _f(name: str, default: float) -> float:
                    m = re.search(rf"\b{name}\s*=\s*([+-]?\d+(?:\.\d+)?)", text)
                    return float(m.group(1)) if m else default
                gap_x_deg = _f("GAP_X", gap_x_deg)
                gap_y_deg = _f("GAP_Y", gap_y_deg)
                thu_x_deg = _f("THU_X", thu_x_deg)
                thu_y_deg = _f("THU_Y", thu_y_deg)
                break
            except Exception:
                pass
    belt_yx = 34.0 / 62.0
    sh_deg = -gap_x_deg + thu_x_deg
    el_deg = belt_yx * gap_x_deg + gap_y_deg - belt_yx * thu_x_deg - thu_y_deg
    return [0.000, round(math.radians(sh_deg), 4), round(math.radians(el_deg), 4), 0.48, -0.48]


# Tư thế HOME gập gọn đồng bộ động với datn.ino & arm_pick_node.py (THU_X=0°, THU_Y=0°, Z=0mm, GRIP_OPEN=70°)
ARM_HOME_JOINTS = _load_arm_home_joints()
ARM_JOINT_NAMES = [
    "elevator_joint",
    "shoulder_joint",
    "elbow_joint",
    "gripper_left_joint",
    "gripper_right_joint",
]

# Vị trí LiDAR trong hệ base_footprint (theo real_robot.urdf.xacro)
LIDAR_OFFSET_X = -0.11072
LIDAR_OFFSET_Y = 0.00048

# Bao hình 2D sát kích thước STL thực tế trong hệ base_footprint (m):
# - Thân xe + 4 bánh Mecanum: X ∈ [-0.161, +0.125], Y ∈ [-0.133, +0.133]
# - Tay kẹp gập HOME phía trước bên phải: X ∈ [+0.060, +0.262], Y ∈ [-0.128, -0.050]
#   (khi đang giữ hộp 5cm: đầu hộp tới +0.272m; bán kính quét xoay r = 0.283m / 0.291m)
CHASSIS_BOX = (-0.161, 0.125, -0.133, 0.133)
GRIPPER_BOX_IDLE = (0.060, 0.262, -0.128, -0.050)
GRIPPER_BOX_HOLD = (0.060, 0.272, -0.128, -0.050)
GRIPPER_SWEEP_RADIUS = 0.283  # Bán kính quét đầu kẹp thực tế khi xoay tại chỗ (m)


class CardinalNavigatorNode(Node):
    """Điều hướng A* 4 hướng trực giao kèm cơ chế lùi lại và tìm đường mới khi gặp vật cản."""

    def __init__(self):
        super().__init__("cardinal_navigator_node")

        # Tham số an toàn gọn sát thực tế (đồng bộ tốc độ robot thật v = 0.35 m/s, không phồng quá rộng làm nghẽn khe đi)
        self.declare_parameter("max_linear_speed", 0.35)
        self.declare_parameter("min_linear_speed", 0.09)
        self.declare_parameter("backup_speed", 0.12)
        self.declare_parameter("obstacle_stop_dist", 0.075)      # Khoảng hở dừng gọn 7.5cm từ mép ngoài thân xe / đầu tay kẹp (m)
        self.declare_parameter("backup_safety_dist", 0.06)       # Khoảng hở tối thiểu phía sau khi lùi (m)
        self.declare_parameter("backup_duration_sec", 0.80)
        self.declare_parameter("goal_tolerance", 0.035)
        self.declare_parameter("waypoint_tolerance", 0.08)
        self.declare_parameter("temp_obstacle_ttl", 12.0)
        self.declare_parameter("temp_obstacle_radius", 0.20)     # Gọn 20cm quanh điểm chạm để không bít kín khe hẹp đi lọt xe

        self.max_speed = float(self.get_parameter("max_linear_speed").value)
        self.min_speed = float(self.get_parameter("min_linear_speed").value)
        self.backup_speed = float(self.get_parameter("backup_speed").value)
        self.obs_stop_dist = float(self.get_parameter("obstacle_stop_dist").value)
        self.backup_safe_dist = float(self.get_parameter("backup_safety_dist").value)
        self.backup_dur = float(self.get_parameter("backup_duration_sec").value)
        self.goal_tol = float(self.get_parameter("goal_tolerance").value)
        self.wp_tol = float(self.get_parameter("waypoint_tolerance").value)
        self.temp_obs_ttl = float(self.get_parameter("temp_obstacle_ttl").value)
        self.temp_obs_radius = float(self.get_parameter("temp_obstacle_radius").value)

        # Trạng thái bản đồ, costmap & cảm biến
        self.static_map: Optional[OccupancyGrid] = None
        self.global_costmap: Optional[OccupancyGrid] = None
        self.scan_points: List[Tuple[float, float]] = []
        self.scan_sectors: Dict[str, float] = {
            "front": 9.9,
            "back": 9.9,
            "left": 9.9,
            "right": 9.9,
        }
        self.last_scan_stamp = 0.0

        # Trạng thái hành trình
        self.state = "IDLE"  # IDLE | FOLLOW | BACKUP | REPLAN_WAIT
        self.goal_xy: Optional[Tuple[float, float]] = None
        self.waypoints: List[Tuple[float, float]] = []
        self.corner_indices: set = set()
        self.wp_idx = 0
        self.is_estopped = False
        self._ctrl_lock = threading.RLock()
        self._goal_seq = 0

        # Biến phục hồi lùi & tìm đường mới
        self.backup_vx = 0.0
        self.backup_vy = 0.0
        self.backup_angle = math.pi
        self.backup_end_time = 0.0
        self.replan_wait_until = 0.0
        self.replan_attempts = 0
        self.temp_obstacles: List[Tuple[float, float, float]] = []  # (wx, wy, expire_ts)

        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Subscribers
        self.sub_map = self.create_subscription(
            OccupancyGrid, "/map", self.cb_map, qos_latched
        )
        self.sub_costmap = self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.cb_costmap, qos_latched
        )
        self.sub_scan = self.create_subscription(
            LaserScan, "/scan", self.cb_scan, 10
        )
        self.sub_goal = self.create_subscription(
            PoseStamped, "/goal_pose", self.cb_goal, 10
        )
        self.sub_estop = self.create_subscription(
            Bool, "/estop", self.cb_estop, 10
        )
        qos_vol = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.cb_amcl_pose, qos_vol
        )

        # Publishers
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_plan = self.create_publisher(Path, "/plan", 10)
        self.pub_astar = self.create_publisher(Path, "/astar_path", 10)
        self.pub_local_plan = self.create_publisher(Path, "/local_plan", 10)

        # Trạng thái Action Server /navigate_to_pose & Định vị đầu/vị trí AMCL
        self._cb_group = ReentrantCallbackGroup()
        self._active_goal_handle = None
        self._goal_succeeded = False
        self._goal_failed = False
        self.goal_yaw = 0.0
        self.align_path_deadline = 0.0
        self.goal_align_deadline = 0.0
        self.goal_settle_until = 0.0
        self.localize_deadline = 0.0
        self.has_amcl_pose = False
        self.amcl_cov_xy = 9.9
        self.amcl_cov_yaw = 9.9

        # Bộ lọc gia tốc mượt mà (smooth acceleration ramping) triệt tiêu hoàn toàn giật cục
        self.current_cmd_vx = 0.0
        self.current_cmd_vy = 0.0
        self.current_cmd_wz = 0.0
        self.last_cmd_pub_time = time.time()

        # Mô phỏng góc quay 4 bánh Mecanum + đồng bộ 5 khớp tay máy về HOME gập gọn trong Gazebo/RViz
        self.wheel_angles = [0.0, 0.0, 0.0, 0.0]
        self.arm_angles = list(ARM_HOME_JOINTS)
        self.real_arm_joints = list(ARM_HOME_JOINTS)
        self.has_arm_joint_states = False
        self.last_arm_js_time = 0.0
        self.arm_status_text = "IDLE"
        self.arm_holding_box = False
        self.arm_dirty = False
        self._received_arm_target = False
        self._last_startup_arm_sync = 0.0
        self.arm_home_deadline = 0.0
        self._arm_home_sent = False
        self._last_arm_home_repub = 0.0
        self._startup_arm_fallback_after = time.time() + 6.5
        self.last_cmd_vel = Twist()
        self.last_cmd_vel_time = 0.0
        self.last_wheel_update_time = time.time()
        self.sub_cmd_vel = self.create_subscription(
            Twist, "/cmd_vel", self.cb_cmd_vel, 10, callback_group=self._cb_group
        )
        self.sub_arm_targets = self.create_subscription(
            Float64MultiArray, "/arm/joint_targets", self.cb_arm_targets, 10, callback_group=self._cb_group
        )
        self.sub_arm_status = self.create_subscription(
            String, "/arm/status", self.cb_arm_status, 10, callback_group=self._cb_group
        )
        self.sub_joint_states = self.create_subscription(
            JointState, "/joint_states", self.cb_joint_states, 10, callback_group=self._cb_group
        )
        self.pub_arm_cmd = self.create_publisher(String, "/arm/command", 10)
        self.pub_wheel_traj = self.create_publisher(
            JointTrajectory, "/set_joint_trajectory", 10
        )

        # Phát tư thế HOME cho tay máy ngay khi khởi động
        jt_init = JointTrajectory()
        jt_init.header.frame_id = "base_footprint"
        jt_init.joint_names = [
            "joint_wheel_fl",
            "joint_wheel_fr",
            "joint_wheel_rl",
            "joint_wheel_rr",
            "elevator_joint",
            "shoulder_joint",
            "elbow_joint",
            "gripper_left_joint",
            "gripper_right_joint",
        ]
        pt_init = JointTrajectoryPoint()
        pt_init.positions = list(self.wheel_angles) + list(self.arm_angles)
        jt_init.points = [pt_init]
        self.pub_wheel_traj.publish(jt_init)

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self._execute_nav_action,
            goal_callback=self._on_nav_goal,
            cancel_callback=self._on_nav_cancel,
            callback_group=self._cb_group,
        )

        # Vòng lặp điều khiển 20 Hz
        self.timer = self.create_timer(
            0.05, self.control_loop, callback_group=self._cb_group,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            "CardinalNavigatorNode đã sẵn sàng: A* + Action /navigate_to_pose (kiểm tra AMCL, xoay đầu hướng lộ trình & đích)."
        )

    def cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        cov = msg.pose.covariance
        self.amcl_cov_xy = float(cov[0]) + float(cov[7])
        self.amcl_cov_yaw = float(cov[35])
        self.has_amcl_pose = True

    @staticmethod
    def _yaw_err(target_yaw: float, current_yaw: float) -> float:
        return math.atan2(math.sin(target_yaw - current_yaw), math.cos(target_yaw - current_yaw))

    def _is_localization_ready(self) -> Tuple[bool, str]:
        pose = self._get_robot_pose()
        if pose is None:
            return False, "Chưa có TF map -> base_footprint"
        rx, ry, _ = pose
        if self.static_map is not None:
            info = self.static_map.info
            ox = float(info.origin.position.x)
            oy = float(info.origin.position.y)
            mx = ox + float(info.width) * float(info.resolution)
            my = oy + float(info.height) * float(info.resolution)
            if not (ox <= rx <= mx and oy <= ry <= my):
                return False, f"Vị trí TF ({rx:.2f}, {ry:.2f}) nằm ngoài bản đồ"
        if self.count_publishers("/amcl_pose") > 0:
            if not self.has_amcl_pose:
                return False, "Đang chờ AMCL khóa vị trí & hướng đầu..."
            if self.amcl_cov_xy > 0.35 or self.amcl_cov_yaw > 0.25:
                return False, f"AMCL chưa hội tụ hướng đầu (cov_xy={self.amcl_cov_xy:.2f}, cov_yaw={self.amcl_cov_yaw:.2f})"
        return True, "OK"

    @staticmethod
    def _densify_path(
        pts: List[Tuple[float, float]], step_m: float = 0.06
    ) -> Tuple[List[Tuple[float, float]], set]:
        """Chia mịn các đoạn thẳng A* cách đều step_m và đánh dấu các đỉnh góc rẽ."""
        if len(pts) <= 1:
            return list(pts), set()

        # Lọc trùng điểm quá sát nhau trước khi chia mịn
        clean: List[Tuple[float, float]] = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
                clean.append(p)
        if len(clean) <= 1:
            return clean, set()

        dense: List[Tuple[float, float]] = [clean[0]]
        corners: set = set()
        n = len(clean)
        for i in range(n - 1):
            x0, y0 = clean[i]
            x1, y1 = clean[i + 1]
            # Kiểm tra góc đổi hướng tại đỉnh clean[i] (trừ điểm đầu)
            if 0 < i < n - 1:
                a_prev = math.atan2(y0 - clean[i - 1][1], x0 - clean[i - 1][0])
                a_next = math.atan2(y1 - y0, x1 - x0)
                if abs(math.atan2(math.sin(a_next - a_prev), math.cos(a_next - a_prev))) > 0.28:
                    corners.add(len(dense) - 1)

            seg_len = math.hypot(x1 - x0, y1 - y0)
            segs = max(1, int(math.ceil(seg_len / max(step_m, 0.01))))
            for s in range(1, segs + 1):
                t = s / float(segs)
                dense.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))

        return dense, corners

    def _lookahead_xy(self, rx: float, ry: float, min_dist: float = 0.24) -> Tuple[float, float]:
        if not self.waypoints:
            return (rx, ry)
        start_idx = min(self.wp_idx, len(self.waypoints) - 1)
        for idx in range(start_idx, len(self.waypoints)):
            wx, wy = self.waypoints[idx]
            d = math.hypot(wx - rx, wy - ry)
            # Giữ điểm bám ngay tại đỉnh góc rẽ cho tới khi robot vào sát góc (<= 0.09m) để không cắt góc
            if idx in self.corner_indices and d > 0.09:
                return (wx, wy)
            if d >= min_dist:
                return (wx, wy)
        return self.waypoints[-1]

    def cb_map(self, msg: OccupancyGrid):
        self.static_map = msg

    def cb_costmap(self, msg: OccupancyGrid):
        self.global_costmap = msg
        now = time.time()
        # Nếu đang đi mà costmap mới phát hiện vật cản nằm ngay trên quỹ đạo phía trước -> chủ động tìm đường lại
        if (
            self.state == "FOLLOW"
            and self.waypoints
            and self.wp_idx < len(self.waypoints)
            and (now - getattr(self, "_last_costmap_replan", 0.0)) >= 2.0
        ):
            if self._is_upcoming_path_blocked(msg):
                self._last_costmap_replan = now
                self.get_logger().warn("[COSTMAP] Đường đi phía trước bị chặn bởi vật cản mới, đang tính đường vòng A*...")
                with self._ctrl_lock:
                    if self.state == "FOLLOW":
                        self._replan_from_current()

    def cb_estop(self, msg: Bool):
        with self._ctrl_lock:
            self.is_estopped = bool(msg.data)
            if self.is_estopped:
                if self.state != "IDLE":
                    self._goal_failed = True
                self.state = "IDLE"
                self.goal_xy = None
                self.waypoints = []
                self._publish_stop()

    def _active_footprint_boxes(self, pad: float = 0.015) -> Tuple[Tuple[float, float, float, float], Tuple[float, float, float, float]]:
        gbox = GRIPPER_BOX_HOLD if self.arm_holding_box else GRIPPER_BOX_IDLE
        c_box = (CHASSIS_BOX[0] - pad, CHASSIS_BOX[1] + pad, CHASSIS_BOX[2] - pad, CHASSIS_BOX[3] + pad)
        g_box = (gbox[0] - pad, gbox[1] + pad, gbox[2] - pad, gbox[3] + pad)
        return c_box, g_box

    @staticmethod
    def _ray_aabb_hit_dist(
        px: float, py: float, dx: float, dy: float, box: Tuple[float, float, float, float]
    ) -> Optional[float]:
        """Khoảng cách di chuyển t >= 0 dọc hướng (-dx, -dy) để hình chữ nhật `box` chạm điểm (px, py)."""
        xmin, xmax, ymin, ymax = box
        t_min, t_max = 0.0, 1e9

        if abs(dx) < 1e-9:
            if px < xmin or px > xmax:
                return None
        else:
            t1 = (xmin - px) / dx
            t2 = (xmax - px) / dx
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min > t_max:
                return None

        if abs(dy) < 1e-9:
            if py < ymin or py > ymax:
                return None
        else:
            t1 = (ymin - py) / dy
            t2 = (ymax - py) / dy
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min > t_max:
                return None

        return t_min if t_max >= 0.0 else None

    def _check_swept_obstacle(
        self, vx: float, vy: float, max_dist: float, pad: float = 0.010
    ) -> Tuple[float, Optional[Tuple[float, float]]]:
        """Tính khoảng hở chính xác (m) từ bao hình (Thân xe + Tay kẹp) tới vật cản dọc vector (vx, vy)."""
        spd = math.hypot(vx, vy)
        if spd <= 1e-6 or not self.scan_points:
            return 9.9, None
        ux = vx / spd
        uy = vy / spd
        # Quét ngược tia từ điểm vật cản theo (-ux, -uy) gặp bao hình thân xe hoặc tay kẹp
        rdx, rdy = -ux, -uy
        boxes = self._active_footprint_boxes(pad=pad)
        best_t = 9.9
        best_pt: Optional[Tuple[float, float]] = None
        for xb, yb in self.scan_points:
            # Lọc nhanh theo khoảng cách hướng đi để tăng tốc
            proj = xb * ux + yb * uy
            if proj < -0.25 or proj > (max_dist + 0.35):
                continue
            for box in boxes:
                hit_t = self._ray_aabb_hit_dist(xb, yb, rdx, rdy, box)
                if hit_t is not None and hit_t < best_t:
                    best_t = hit_t
                    best_pt = (xb, yb)
        return best_t, best_pt

    def _check_rotation_sweep_obstacle(
        self, wz: float, margin: float = 0.012
    ) -> Optional[Tuple[float, float, float]]:
        """Kiểm tra vật cản nằm trong cung quét sát thực tế của đầu tay kẹp (r <= 0.295m) khi xoay tại chỗ."""
        if abs(wz) < 1e-4 or not self.scan_points:
            return None
        r_limit = (GRIPPER_SWEEP_RADIUS + (0.008 if self.arm_holding_box else 0.0)) + margin
        # Tay kẹp ở góc ~ -18° (mũi ở (0.262, -0.085)) và khớp khuỷu ở ~ -50° (0.08, -0.10):
        # - Quay CCW (wz > 0): đầu kẹp quét về phía trước-trái (góc -45° .. +95°)
        # - Quay CW  (wz < 0): đầu kẹp & khuỷu quét về phía phải-sau (góc -145° .. +15°)
        closest = None
        for xb, yb in self.scan_points:
            r = math.hypot(xb, yb)
            if r >= r_limit or r < 0.14:
                continue
            deg = math.degrees(math.atan2(yb, xb))
            in_sweep = (-45.0 <= deg <= 95.0) if wz > 0 else (-145.0 <= deg <= 15.0)
            if in_sweep and (closest is None or r < closest[2]):
                closest = (xb, yb, r)
        return closest

    def cb_scan(self, msg: LaserScan):
        # Khoảng hở tính từ MÉP NGOÀI bao hình (Thân xe + Tay kẹp) theo 4 hướng trong hệ base_footprint
        sectors = {"front": 9.9, "back": 9.9, "left": 9.9, "right": 9.9}
        base_points: List[Tuple[float, float]] = []
        r_min = max(0.12, float(msg.range_min))
        r_max = float(msg.range_max)
        g_xmax = GRIPPER_BOX_HOLD[1] if self.arm_holding_box else GRIPPER_BOX_IDLE[1]

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= r_min or r >= r_max:
                continue
            ang = math.atan2(
                math.sin(msg.angle_min + i * msg.angle_increment),
                math.cos(msg.angle_min + i * msg.angle_increment),
            )
            rf = float(r)

            # Chuyển trực tiếp tia LiDAR từ lidar_link -> base_footprint (LiDAR lệch sau x = -0.1107m)
            xb = rf * math.cos(ang) + LIDAR_OFFSET_X
            yb = rf * math.sin(ang) + LIDAR_OFFSET_Y

            # Chỉ lọc phản xạ trúng đúng khung tháp nâng / thân xe tại cao độ LiDAR (KHÔNG xóa vùng đầu tay kẹp xb > 0.125!)
            if -0.160 <= xb <= 0.125 and -0.125 <= yb <= 0.125:
                continue

            base_points.append((xb, yb))

            # Cập nhật khoảng hở bề mặt thực tế 4 hướng có tính phần đầu tay kẹp nhô ra (+0.262m bên phải)
            if -0.145 <= yb <= 0.145:
                if xb > 0.125:
                    front_edge = g_xmax if yb <= -0.040 else CHASSIS_BOX[1]
                    sectors["front"] = min(sectors["front"], max(0.0, xb - front_edge))
                elif xb < CHASSIS_BOX[0]:
                    sectors["back"] = min(sectors["back"], max(0.0, CHASSIS_BOX[0] - xb))
            if -0.165 <= xb <= 0.135 and yb > CHASSIS_BOX[3]:
                sectors["left"] = min(sectors["left"], max(0.0, yb - CHASSIS_BOX[3]))
            if -0.165 <= xb <= (g_xmax + 0.010) and yb < CHASSIS_BOX[2]:
                sectors["right"] = min(sectors["right"], max(0.0, CHASSIS_BOX[2] - yb))

        self.scan_points = base_points
        self.scan_sectors = sectors
        self.last_scan_stamp = time.time()

    def _min_scan_dist_in_cone(self, center_angle: float, half_cone: float = 0.56) -> float:
        """Khoảng cách vật cản nhỏ nhất trong hình nón ±half_cone (rad) tính trong hệ base_footprint."""
        min_d = 9.9
        for xb, yb in self.scan_points:
            ang = math.atan2(yb, xb)
            diff = abs(math.atan2(math.sin(ang - center_angle), math.cos(ang - center_angle)))
            if diff <= half_cone:
                r = math.hypot(xb, yb)
                if r < min_d:
                    min_d = r
        return min_d

    def _needs_arm_home_before_move(self) -> bool:
        cur = (
            self.real_arm_joints
            if (self.has_arm_joint_states and (time.time() - self.last_arm_js_time) < 1.5)
            else self.arm_angles
        )
        # Kiểm tra 3 trục SCARA (Z, X, Y) đã thu gọn về HOME (THU_X=0, THU_Y=0, Z=0) chưa; giữ nguyên trạng thái kẹp (mở/đóng)
        near_home = (
            abs(cur[0] - ARM_HOME_JOINTS[0]) <= 0.035
            and abs(cur[1] - ARM_HOME_JOINTS[1]) <= 0.16
            and abs(cur[2] - ARM_HOME_JOINTS[2]) <= 0.16
        )
        if near_home:
            return False
        # Dự phòng chống kẹt vĩnh viễn: nếu arm_pick_node đã xác nhận HOMED/PICKED và tay thực sự đã gập gọn về phải
        if (
            self.arm_status_text.startswith(("HOMED", "PICKED:"))
            and abs(cur[0]) <= 0.035
            and cur[1] <= -1.35
            and cur[2] >= 1.65
        ):
            return False
        return True

    def _begin_navigation(self, skip_arm_check: bool = False) -> bool:
        if not skip_arm_check and self._needs_arm_home_before_move():
            self._publish_stop()
            now = time.time()
            self.arm_home_deadline = now + 4.5
            self._last_arm_home_repub = now
            if not self._arm_home_sent:
                msg = String()
                msg.data = "home"
                self.pub_arm_cmd.publish(msg)
                self._arm_home_sent = True
            self.state = "WAIT_ARM_HOME"
            self.get_logger().info(
                "[AN TOÀN DI CHUYỂN] Thu tay robot về vị trí HOME gập gọn trước khi xuất phát..."
            )
            return True
        if not self._replan_from_current():
            self.get_logger().error("[GOAL] Không tìm được đường đi A* khả thi tới mục tiêu!")
            self.state = "IDLE"
            self._goal_failed = True
            self._publish_stop()
            return False
        pose = self._get_robot_pose()
        if pose is not None and self.waypoints:
            rx, ry, ryaw = pose
            gx, gy = self.waypoints[-1]
            if math.hypot(gx - rx, gy - ry) > 0.25:
                lx, ly = self._lookahead_xy(rx, ry, 0.24)
                path_yaw = math.atan2(ly - ry, lx - rx)
                if abs(self._yaw_err(path_yaw, ryaw)) > 0.08:
                    self.align_path_deadline = time.time() + 8.0
                    self.state = "ALIGN_PATH"
                    self.get_logger().info(
                        f"[ĐẦU ROBOT] Xoay đầu hướng theo lộ trình A* ({math.degrees(path_yaw):.1f}° từ {math.degrees(ryaw):.1f}°) trước khi chạy."
                    )
                    return True
        self.state = "FOLLOW"
        return True

    def cb_goal(self, msg: PoseStamped):
        with self._ctrl_lock:
            if self.is_estopped:
                self.get_logger().warn("Đang E-STOP, bỏ qua lệnh mục tiêu mới.")
                return

            gx = float(msg.pose.position.x)
            gy = float(msg.pose.position.y)
            q = msg.pose.orientation
            self._goal_seq += 1
            self.state = "IDLE"
            self.waypoints = []
            self.corner_indices = set()
            self.wp_idx = 0
            self.goal_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            self.align_path_deadline = 0.0
            self.goal_align_deadline = 0.0
            self.goal_settle_until = 0.0
            self._arm_home_sent = False
            self.goal_xy = (gx, gy)
            self.replan_attempts = 0
            self.temp_obstacles = []
            self._goal_succeeded = False
            self._goal_failed = False

            self.get_logger().info(
                f"[GOAL] Nhận mục tiêu mới: ({gx:.2f}, {gy:.2f}, yaw={math.degrees(self.goal_yaw):.1f}°)"
            )
            loc_ok, loc_reason = self._is_localization_ready()
            if not loc_ok:
                self.get_logger().warn(f"[ĐỊNH VỊ] {loc_reason} -> Tạm giữ tại chỗ chờ khóa vị trí & hướng đầu...")
                self.localize_deadline = time.time() + 5.0
                self.state = "WAIT_LOCALIZE"
                self._publish_stop()
                return
            self._begin_navigation()

    def _on_nav_goal(self, goal_request):
        if self.is_estopped:
            self.get_logger().warn("Đang E-STOP, từ chối NavigateToPose goal.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_nav_cancel(self, goal_handle):
        self.get_logger().info("[ACTION] Nhận yêu cầu hủy NavigateToPose.")
        return CancelResponse.ACCEPT

    def _execute_nav_action(self, goal_handle):
        target_pose = goal_handle.request.pose
        gx = float(target_pose.pose.position.x)
        gy = float(target_pose.pose.position.y)

        with self._ctrl_lock:
            self._active_goal_handle = goal_handle
            self.cb_goal(target_pose)
            my_seq = self._goal_seq
            init_failed = (self.state == "IDLE" or self._goal_failed)
            if init_failed and self._active_goal_handle is goal_handle:
                self._active_goal_handle = None

        if init_failed:
            goal_handle.abort()
            return NavigateToPose.Result()

        t_start = time.time()
        while rclpy.ok():
            with self._ctrl_lock:
                if self._active_goal_handle is not goal_handle or self._goal_seq != my_seq:
                    preempted = True
                else:
                    preempted = False

                if not preempted and goal_handle.is_cancel_requested:
                    self.state = "IDLE"
                    self.goal_xy = None
                    self.waypoints = []
                    self._publish_stop()
                    self._active_goal_handle = None
                    cancelled = True
                else:
                    cancelled = False

                succeeded = (not preempted and not cancelled and self._goal_succeeded)
                failed = (not preempted and not cancelled and not succeeded and (self._goal_failed or self.state == "IDLE"))
                if succeeded or failed:
                    self._active_goal_handle = None

            if preempted:
                goal_handle.abort()
                return NavigateToPose.Result()
            if cancelled:
                goal_handle.canceled()
                return NavigateToPose.Result()
            if succeeded:
                goal_handle.succeed()
                return NavigateToPose.Result()
            if failed:
                goal_handle.abort()
                return NavigateToPose.Result()

            fb = NavigateToPose.Feedback()
            elapsed = max(0.0, time.time() - t_start)
            fb.navigation_time = MsgDuration(
                sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9)
            )
            fb.number_of_recoveries = int(self.replan_attempts)
            pose = self._get_robot_pose()
            if pose is not None:
                rx, ry, ryaw = pose
                cur = PoseStamped()
                cur.header.stamp = self.get_clock().now().to_msg()
                cur.header.frame_id = "map"
                cur.pose.position.x = float(rx)
                cur.pose.position.y = float(ry)
                cur.pose.orientation.z = math.sin(ryaw * 0.5)
                cur.pose.orientation.w = math.cos(ryaw * 0.5)
                fb.current_pose = cur
                fb.distance_remaining = float(math.hypot(gx - rx, gy - ry))
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)

        if self._active_goal_handle is goal_handle:
            self._active_goal_handle = None
        goal_handle.abort()
        return NavigateToPose.Result()

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            t = self.tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=0.015)
            )
            rx = float(t.transform.translation.x)
            ry = float(t.transform.translation.y)
            q = t.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            ryaw = math.atan2(siny_cosp, cosy_cosp)
            return (rx, ry, ryaw)
        except Exception:
            return None

    def _is_upcoming_path_blocked(self, costmap: OccupancyGrid) -> bool:
        """Kiểm tra đoạn đường chuẩn bị đi (tối đa 1.2m tới) có bị vật cản trên costmap không."""
        pose = self._get_robot_pose()
        if not pose or not self.waypoints or self.wp_idx >= len(self.waypoints):
            return False
        w = costmap.info.width
        h = costmap.info.height
        res = costmap.info.resolution
        ox = costmap.info.origin.position.x
        oy = costmap.info.origin.position.y
        data = costmap.data
        if w == 0 or h == 0 or len(data) != w * h:
            return False

        p0 = (pose[0], pose[1])
        checked_len = 0.0
        for idx in range(self.wp_idx, len(self.waypoints)):
            p1 = self.waypoints[idx]
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            steps = max(1, int(math.ceil(seg_len / max(res, 0.02))))
            for s in range(1, steps + 1):
                t = s / float(steps)
                wx = p0[0] + (p1[0] - p0[0]) * t
                wy = p0[1] + (p1[1] - p0[1]) * t
                mx = int(math.floor((wx - ox) / res))
                my = int(math.floor((wy - oy) / res))
                checked_len += seg_len / steps
                if checked_len >= 0.15 and 0 <= mx < w and 0 <= my < h:
                    if data[my * w + mx] >= 86:
                        return True
                if checked_len > 1.4:
                    return False
            p0 = p1
        return False

    def _replan_from_current(self) -> bool:
        goal_xy = self.goal_xy
        if goal_xy is None:
            return False
        pose = self._get_robot_pose()
        if pose is None:
            return False

        grid_msg = self.global_costmap if self.global_costmap is not None else self.static_map
        if grid_msg is None:
            self.get_logger().warn("Chưa có /map hoặc /global_costmap/costmap để lập lộ trình.")
            return False

        is_costmap = self.global_costmap is not None
        w = grid_msg.info.width
        h = grid_msg.info.height
        res = float(grid_msg.info.resolution)
        ox = float(grid_msg.info.origin.position.x)
        oy = float(grid_msg.info.origin.position.y)
        data = list(grid_msg.data)

        # Gộp các vật cản động mới phát hiện (TTL còn hiệu lực) vào lưới tìm đường
        now = time.time()
        self.temp_obstacles = [obs for obs in self.temp_obstacles if obs[2] > now]
        rad_cells = max(1, int(math.ceil(self.temp_obs_radius / max(res, 0.01))))
        for (obs_x, obs_y, _) in self.temp_obstacles:
            cmx = int(math.floor((obs_x - ox) / res))
            cmy = int(math.floor((obs_y - oy) / res))
            for dx in range(-rad_cells, rad_cells + 1):
                for dy in range(-rad_cells, rad_cells + 1):
                    if dx * dx + dy * dy <= rad_cells * rad_cells:
                        nx, ny = cmx + dx, cmy + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            data[ny * w + nx] = 100

        # A* nhận thức chi phí (cost-aware): đi giữa lối thoáng (cost=0, vùng phồng gọn 0.20m) nhưng vẫn lọt mượt các khe hẹp >= 0.36m
        planner = AStarPlanner(
            map_data=data,
            width=w,
            height=h,
            resolution=res,
            origin_x=ox,
            origin_y=oy,
            obstacle_threshold=82 if is_costmap else 50,
            inflation_radius_cells=0 if is_costmap else max(1, int(round(0.20 / max(res, 0.01)))),
            allow_diagonal=True,
            turn_penalty=0.05,
            cost_weight=5.0 if is_costmap else 0.0,
        )

        pts = planner.plan((pose[0], pose[1]), goal_xy)
        if not pts or len(pts) < 2:
            # Fallback cho khe rất hẹp / sát kệ: vẫn tuyệt đối cấm vùng va chạm nội tiếp thân xe (>=99)
            planner_relaxed = AStarPlanner(
                map_data=data,
                width=w,
                height=h,
                resolution=res,
                origin_x=ox,
                origin_y=oy,
                obstacle_threshold=95 if is_costmap else 55,
                inflation_radius_cells=0 if is_costmap else max(1, int(round(0.16 / max(res, 0.01)))),
                allow_diagonal=True,
                turn_penalty=0.05,
                cost_weight=7.0 if is_costmap else 0.0,
            )
            pts = planner_relaxed.plan((pose[0], pose[1]), goal_xy)

        if not pts or len(pts) < 2:
            return False

        dense_pts, corners = self._densify_path(pts, step_m=0.06)
        self.waypoints = dense_pts
        self.corner_indices = corners
        self.wp_idx = 1 if len(dense_pts) > 1 else 0
        self._publish_paths(dense_pts)
        return True

    def _publish_paths(self, pts: List[Tuple[float, float]]):
        stamp = self.get_clock().now().to_msg()
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = stamp
        for (x, y) in pts:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = stamp
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_plan.publish(msg)
        self.pub_astar.publish(msg)

    def _publish_local_segment(self, rx: float, ry: float, tx: float, ty: float):
        stamp = self.get_clock().now().to_msg()
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = stamp
        for (x, y) in ((rx, ry), (tx, ty)):
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = stamp
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_local_plan.publish(msg)

    def _publish_stop(self):
        self.current_cmd_vx = 0.0
        self.current_cmd_vy = 0.0
        self.current_cmd_wz = 0.0
        self.last_cmd_pub_time = time.time()
        self.pub_cmd.publish(Twist())

    def _publish_cmd(self, vx: float, vy: float, wz: float = 0.0, direct: bool = False):
        """Phát lệnh vận tốc Mecanum (vx, vy, wz) với bộ lọc gia tốc mượt mà triệt tiêu giật cục."""
        now = time.time()
        dt = max(0.01, min(0.10, now - self.last_cmd_pub_time))
        self.last_cmd_pub_time = now

        if direct:
            self.current_cmd_vx = float(vx)
            self.current_cmd_vy = float(vy)
            self.current_cmd_wz = float(wz)
        else:
            # Giới hạn gia tốc chuyển động mượt mà (0.9 m/s^2 linear, 2.4 rad/s^2 angular) xoay dứt khoát không bị ì
            max_d_lin = 0.9 * dt
            max_d_ang = 2.4 * dt

            dvx = float(vx) - self.current_cmd_vx
            self.current_cmd_vx += max(-max_d_lin, min(max_d_lin, dvx))

            dvy = float(vy) - self.current_cmd_vy
            self.current_cmd_vy += max(-max_d_lin, min(max_d_lin, dvy))

            dwz = float(wz) - self.current_cmd_wz
            self.current_cmd_wz += max(-max_d_ang, min(max_d_ang, dwz))

        cmd = Twist()
        cmd.linear.x = float(self.current_cmd_vx)
        cmd.linear.y = float(self.current_cmd_vy)
        cmd.angular.z = float(self.current_cmd_wz)
        self.pub_cmd.publish(cmd)

    def _publish_holonomic(self, vx: float, vy: float):
        self._publish_cmd(vx, vy, 0.0)

    def _trigger_obstacle_backup(
        self,
        pose: Tuple[float, float, float],
        move_angle: float,
        obs_clearance: float,
        vx: float,
        vy: float,
        hit_pt_base: Optional[Tuple[float, float]] = None,
    ):
        """Ghi nhận đúng tọa độ thế giới của vật cản chạm vùng thân xe/tay kẹp và lùi ngược lại (-vx, -vy)."""
        rx, ry, ryaw = pose
        if hit_pt_base is not None:
            xb, yb = hit_pt_base
            c, s = math.cos(ryaw), math.sin(ryaw)
            obs_x = rx + c * xb - s * yb
            obs_y = ry + s * xb + c * yb
        else:
            dist = min(max(float(obs_clearance) + 0.275, 0.28), 0.65)
            world_angle = ryaw + move_angle
            obs_x = rx + dist * math.cos(world_angle)
            obs_y = ry + dist * math.sin(world_angle)
        self.temp_obstacles.append((obs_x, obs_y, time.time() + self.temp_obs_ttl))

        spd = math.hypot(vx, vy)
        if spd > 1e-6:
            ux = vx / spd
            uy = vy / spd
        else:
            ux = math.cos(move_angle)
            uy = math.sin(move_angle)

        self.backup_vx = -ux * self.backup_speed
        self.backup_vy = -uy * self.backup_speed
        self.backup_angle = math.atan2(self.backup_vy, self.backup_vx)
        self.backup_end_time = time.time() + self.backup_dur
        self.state = "BACKUP"
        self._publish_stop()
        deg = math.degrees(move_angle)
        self.get_logger().warn(
            f"[VẬT CẢN - TAY KẸP] Vật cản cách mép thân/đầu kẹp {obs_clearance:.2f}m tại ({obs_x:.2f}, {obs_y:.2f}) góc {deg:.0f}° -> Lùi lại & tìm đường A* né rộng!"
        )

    def cb_cmd_vel(self, msg: Twist):
        self.last_cmd_vel = msg
        self.last_cmd_vel_time = time.time()

    def cb_arm_status(self, msg: String):
        text = (msg.data or "").strip()
        self.arm_status_text = text
        if text.startswith(("PICKED:", "PICKING:", "PLACING:")):
            self.arm_holding_box = True
        elif text.startswith(("PLACED:", "EMPTY:")) or text == "IDLE":
            self.arm_holding_box = False

    def cb_joint_states(self, msg: JointState):
        if not msg.name or not msg.position:
            return
        jmap = dict(zip(msg.name, msg.position))
        if all(k in jmap for k in ARM_JOINT_NAMES[:3]):
            vals = [float(jmap.get(k, 0.0)) for k in ARM_JOINT_NAMES]
            if all(math.isfinite(v) for v in vals):
                self.real_arm_joints = vals
                self.has_arm_joint_states = True
                self.last_arm_js_time = time.time()

    def _publish_wheel_and_arm_traj(self):
        self.arm_dirty = False
        jt = JointTrajectory()
        jt.header.frame_id = "base_footprint"
        jt.joint_names = [
            "joint_wheel_fl",
            "joint_wheel_fr",
            "joint_wheel_rl",
            "joint_wheel_rr",
            "elevator_joint",
            "shoulder_joint",
            "elbow_joint",
            "gripper_left_joint",
            "gripper_right_joint",
        ]
        pt = JointTrajectoryPoint()
        pt.positions = list(self.wheel_angles) + list(self.arm_angles)
        jt.points = [pt]
        self.pub_wheel_traj.publish(jt)

    def cb_arm_targets(self, msg: Float64MultiArray):
        if len(msg.data) >= 5:
            self._received_arm_target = True
            self.arm_angles = [float(v) for v in msg.data[:5]]
            # Phát tức thời tới Gazebo để đồng bộ khớp không bị trễ nhịp 20 Hz
            self._publish_wheel_and_arm_traj()

    def _update_wheel_spin(self, now: float):
        """Tích phân vận tốc /cmd_vel sang góc quay 4 bánh + đồng bộ 5 khớp tay máy tới Gazebo."""
        dt = min(max(now - self.last_wheel_update_time, 0.001), 0.2)
        self.last_wheel_update_time = now
        # Nếu không có arm_pick_node chạy cùng (sau 6.5s khởi động), trượt mượt từng bước nhỏ
        if (
            now >= self._startup_arm_fallback_after
            and not self._received_arm_target
            and self.arm_status_text != "HOMING"
            and self.has_arm_joint_states
            and self.pub_arm_cmd.get_subscription_count() == 0
            and (now - self._last_startup_arm_sync) >= 0.05
        ):
            self._last_startup_arm_sync = now
            max_steps = [0.005, 0.08, 0.08, 0.05, 0.05]
            moved = False
            for i in range(5):
                diff = ARM_HOME_JOINTS[i] - self.arm_angles[i]
                if abs(diff) > 0.004:
                    step = max(-max_steps[i], min(max_steps[i], diff))
                    self.arm_angles[i] += step
                    moved = True
            if moved:
                self.arm_dirty = True

        wheels_moving = False
        if now - self.last_cmd_vel_time <= 0.35:
            vx = float(self.last_cmd_vel.linear.x)
            vy = float(self.last_cmd_vel.linear.y)
            wz = float(self.last_cmd_vel.angular.z)
            if abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4:
                r = 0.034
                L = 0.201  # 0.0865 + 0.1145
                wheels = [
                    (vx - vy - L * wz) / r,
                    (vx + vy + L * wz) / r,
                    (vx + vy - L * wz) / r,
                    (vx - vy + L * wz) / r,
                ]
                for i in range(4):
                    self.wheel_angles[i] += wheels[i] * dt
                wheels_moving = True

        if not wheels_moving and not self.arm_dirty:
            return

        self._publish_wheel_and_arm_traj()

    def control_loop(self):
        if not self._ctrl_lock.acquire(blocking=False):
            return
        try:
            self._control_loop_unlocked()
        finally:
            self._ctrl_lock.release()

    def _control_loop_unlocked(self):
        now = time.time()
        self._update_wheel_spin(now)
        if self.is_estopped or self.state == "IDLE":
            return

        # ── 0. Chờ AMCL khóa vị trí & hướng đầu hợp lệ trước khi cho xe chạy ────
        if self.state == "WAIT_LOCALIZE":
            self._publish_stop()
            loc_ok, loc_reason = self._is_localization_ready()
            if loc_ok:
                self.get_logger().info("[ĐỊNH VỊ] Đã xác định rõ vị trí & hướng đầu robot -> Bắt đầu dẫn đường!")
                self._begin_navigation()
                return
            if now >= self.localize_deadline:
                if self._get_robot_pose() is not None:
                    self.get_logger().warn(f"[ĐỊNH VỊ] Hết thời gian chờ ({loc_reason}), thử lập lộ trình từ TF hiện tại.")
                    self._begin_navigation()
                else:
                    self.get_logger().error(f"[ĐỊNH VỊ] Thất bại: {loc_reason}")
                    self.state = "IDLE"
                    self.goal_xy = None
                    self._goal_failed = True
            return

        # ── 0b. Chờ tay máy gập gọn về HOME trước khi lăn bánh ────────────────
        if self.state == "WAIT_ARM_HOME":
            self._publish_stop()
            if not self._needs_arm_home_before_move():
                self._arm_home_sent = False
                self._begin_navigation(skip_arm_check=True)
                return
            if now >= self.arm_home_deadline:
                msg = String()
                msg.data = "home"
                self.pub_arm_cmd.publish(msg)
                self.arm_home_deadline = now + 3.0
                self.get_logger().warn("[AN TOÀN DI CHUYỂN] Vẫn đang chờ tay máy gập về HOME trước khi di chuyển...")
                return
            if not self.arm_holding_box and self.pub_arm_cmd.get_subscription_count() == 0:
                max_steps = [0.005, 0.08, 0.08, 0.05, 0.05]
                for i in range(5):
                    diff = ARM_HOME_JOINTS[i] - self.arm_angles[i]
                    if abs(diff) > 0.004:
                        self.arm_angles[i] += max(-max_steps[i], min(max_steps[i], diff))
                self.arm_dirty = True
            elif self.pub_arm_cmd.get_subscription_count() == 0:
                hold_home = [ARM_HOME_JOINTS[0], ARM_HOME_JOINTS[1], ARM_HOME_JOINTS[2]]
                max_steps = [0.005, 0.08, 0.08]
                for i in range(3):
                    diff = hold_home[i] - self.arm_angles[i]
                    if abs(diff) > 0.004:
                        self.arm_angles[i] += max(-max_steps[i], min(max_steps[i], diff))
                self.arm_dirty = True
            elif (
                not self.arm_status_text.startswith(("HOMING", "PICKING", "PLACING"))
                and (now - self._last_arm_home_repub) >= 0.45
            ):
                msg = String()
                msg.data = "home"
                self.pub_arm_cmd.publish(msg)
                self._last_arm_home_repub = now
            return

        pose = self._get_robot_pose()
        if pose is None:
            self._publish_stop()
            return

        # ── 1. Trạng thái LÙI LẠI khi gặp vật cản (kiểm tra an toàn cả thân xe & tay kẹp) ──
        if self.state == "BACKUP":
            rear_clr, _ = self._check_swept_obstacle(self.backup_vx, self.backup_vy, max_dist=self.backup_safe_dist + 0.15)
            if now >= self.backup_end_time or rear_clr < self.backup_safe_dist:
                self._publish_stop()
                self.replan_wait_until = now + 0.25
                self.state = "REPLAN_WAIT"
                return
            self._publish_holonomic(self.backup_vx, self.backup_vy)
            return

        # ── 2. Chờ ổn định ngắn rồi TÌM ĐƯỜNG KHÁC ──────────────────────────
        if self.state == "REPLAN_WAIT":
            self._publish_stop()
            if now < self.replan_wait_until:
                return
            self.replan_attempts += 1
            if self._replan_from_current():
                self.get_logger().info("[TÌM ĐƯỜNG MỚI] Đã tìm được lộ trình A* tránh vật cản!")
                rx, ry, ryaw = pose
                lx, ly = self._lookahead_xy(rx, ry, 0.24)
                path_yaw = math.atan2(ly - ry, lx - rx)
                if math.hypot(self.waypoints[-1][0] - rx, self.waypoints[-1][1] - ry) > 0.25 and abs(self._yaw_err(path_yaw, ryaw)) > 0.08:
                    self.align_path_deadline = now + 8.0
                    self.state = "ALIGN_PATH"
                else:
                    self.state = "FOLLOW"
            else:
                if self.replan_attempts <= 3:
                    if len(self.temp_obstacles) > 1 or (self.replan_attempts >= 2 and self.temp_obstacles):
                        self.temp_obstacles.pop(0)
                    self.replan_wait_until = now + 0.5
                else:
                    self.get_logger().error("[BẾ TẮC] Không còn đường thay thế khả thi, robot dừng an toàn.")
                    self.state = "IDLE"
                    self.goal_xy = None
                    self._goal_failed = True
                    self._publish_stop()
            return

        # ── 2a. Xoay đầu (+X) hướng về phía lộ trình trước khi đi ──────────────
        if self.state == "ALIGN_PATH":
            if not self.waypoints:
                self.state = "FOLLOW"
                return
            rx, ry, ryaw = pose
            gx, gy = self.waypoints[-1]
            if math.hypot(gx - rx, gy - ry) <= 0.25 or now >= self.align_path_deadline:
                self.state = "FOLLOW"
                return
            lx, ly = self._lookahead_xy(rx, ry, 0.24)
            path_yaw = math.atan2(ly - ry, lx - rx)
            yaw_err = self._yaw_err(path_yaw, ryaw)
            if abs(yaw_err) <= 0.045:
                self.state = "FOLLOW"
                return
            wz = max(-0.95, min(0.95, yaw_err * 1.8))
            if abs(wz) < 0.18:
                wz = math.copysign(0.18, yaw_err)
            # Chống quẹt đầu tay kẹp (r = 0.283m) vào tường/kệ khi xoay đầu: chỉ tách nhẹ khi vật cản thực sự nằm sát cung quét
            vx_clr, vy_clr = 0.0, 0.0
            if (now - self.last_scan_stamp) < 1.5:
                sweep_hit = self._check_rotation_sweep_obstacle(wz, margin=0.010)
                if sweep_hit is not None:
                    hx, hy, hr = sweep_hit
                    push_vx = -(hx / max(hr, 0.05)) * 0.08
                    push_vy = -(hy / max(hr, 0.05)) * 0.08
                    opp_clr, _ = self._check_swept_obstacle(push_vx, push_vy, max_dist=0.12)
                    if opp_clr >= 0.05:
                        vx_clr, vy_clr = push_vx, push_vy
                        if hr < GRIPPER_SWEEP_RADIUS - 0.015:
                            wz = 0.0  # Tách đủ bán kính quét tay kẹp rồi mới xoay tiếp
            self._publish_cmd(vx_clr, vy_clr, wz)
            return

        # ── 2b. Xoay cân chỉnh thẳng hướng đích & khóa đúng tâm (gx, gy) (kệ hàng hoặc HOME) ──
        if self.state == "ALIGN_GOAL":
            rx, ry, ryaw = pose
            gx, gy = self.goal_xy if self.goal_xy is not None else (rx, ry)
            dist_goal = math.hypot(gx - rx, gy - ry)
            yaw_err = self._yaw_err(self.goal_yaw, ryaw)
            pos_ok = dist_goal <= max(self.goal_tol, 0.035)
            yaw_ok = abs(yaw_err) <= 0.035
            if (yaw_ok and pos_ok) or now >= self.goal_align_deadline:
                self._publish_stop()
                if now < self.goal_align_deadline and self.goal_settle_until == 0.0:
                    self.goal_settle_until = now + 0.22
                    return
                if now < self.goal_settle_until:
                    return
                if (abs(yaw_err) > 0.055 or dist_goal > 0.045) and now < self.goal_align_deadline:
                    self.goal_settle_until = 0.0
                else:
                    self._goal_succeeded = True
                    self.state = "IDLE"
                    self.goal_xy = None
                    self.get_logger().info(
                        f"[HOÀN TẤT] Robot đã tới đích ({rx:.2f}, {ry:.2f}) và cân chỉnh đầu (yaw={math.degrees(ryaw):.1f}°)!"
                    )
                    return
            self.goal_settle_until = 0.0
            wz = 0.0 if yaw_ok else max(-0.95, min(0.95, yaw_err * 1.8))
            if not yaw_ok and abs(wz) < 0.16:
                wz = math.copysign(0.16, yaw_err)
            vx_clr, vy_clr = 0.0, 0.0
            pushed_away = False
            if (now - self.last_scan_stamp) < 1.5 and abs(yaw_err) > 0.25 and abs(wz) > 0.05:
                sweep_hit = self._check_rotation_sweep_obstacle(wz, margin=0.008)
                if sweep_hit is not None and sweep_hit[2] < GRIPPER_SWEEP_RADIUS - 0.015:
                    hx, hy, hr = sweep_hit
                    push_vx = -(hx / max(hr, 0.05)) * 0.07
                    push_vy = -(hy / max(hr, 0.05)) * 0.07
                    opp_clr, _ = self._check_swept_obstacle(push_vx, push_vy, max_dist=0.12)
                    if opp_clr >= 0.05:
                        vx_clr, vy_clr = push_vx, push_vy
                        wz *= 0.45
                        pushed_away = True
            # Kéo nhẹ xe về đúng tọa độ tâm đích (gx, gy) khi đã gần đúng góc (tránh lệch tâm sau khi xoay ở HOME)
            if not pushed_away and abs(yaw_err) <= 0.60 and dist_goal > 0.020:
                dx_w = gx - rx
                dy_w = gy - ry
                c, s = math.cos(ryaw), math.sin(ryaw)
                dx_l = c * dx_w + s * dy_w
                dy_l = -s * dx_w + c * dy_w
                pull_spd = max(0.06, min(0.13, dist_goal * 1.6))
                cand_vx = (dx_l / dist_goal) * pull_spd
                cand_vy = (dy_l / dist_goal) * pull_spd
                obs_clr = 9.9
                if (now - self.last_scan_stamp) < 1.5:
                    obs_clr, _ = self._check_swept_obstacle(cand_vx, cand_vy, max_dist=0.10, pad=0.006)
                if obs_clr >= 0.035:
                    vx_clr, vy_clr = cand_vx, cand_vy
            self._publish_cmd(vx_clr, vy_clr, wz)
            return

        # ── 3. Trạng thái BÁM ĐƯỜNG A* HƯỚNG ĐẦU VỀ PHÍA TRƯỚC (vx, vy, wz) ────
        if self.state == "FOLLOW":
            if not self.waypoints or self.wp_idx >= len(self.waypoints):
                self._publish_stop()
                self.state = "IDLE"
                return

            rx, ry, ryaw = pose
            gx, gy = self.waypoints[-1]
            dist_goal = math.hypot(gx - rx, gy - ry)
            if dist_goal <= self.goal_tol:
                self._publish_stop()
                self.pub_local_plan.publish(Path())
                yaw_err = self._yaw_err(self.goal_yaw, ryaw)
                if abs(yaw_err) > 0.035 or dist_goal > 0.030:
                    self.goal_align_deadline = now + 12.0
                    self.goal_settle_until = 0.0
                    self.state = "ALIGN_GOAL"
                    return
                self._goal_succeeded = True
                self.state = "IDLE"
                self.goal_xy = None
                self.get_logger().info(f"[HOÀN TẤT] Robot đã tới đích ({gx:.2f}, {gy:.2f}, yaw={math.degrees(ryaw):.1f}°)!")
                return

            # Cập nhật chỉ số waypoint trong cửa sổ cục bộ (tối đa ~0.48m phía trước, không nhảy cóc qua góc rẽ)
            win_end = min(len(self.waypoints) - 1, self.wp_idx + 8)
            best_i = self.wp_idx
            best_d = math.hypot(self.waypoints[best_i][0] - rx, self.waypoints[best_i][1] - ry)
            for cand_i in range(self.wp_idx + 1, win_end + 1):
                cd = math.hypot(self.waypoints[cand_i][0] - rx, self.waypoints[cand_i][1] - ry)
                if cd < best_d:
                    best_d = cd
                    best_i = cand_i
                if cand_i in self.corner_indices and cd > 0.09:
                    break
            if best_i > self.wp_idx:
                self.wp_idx = best_i

            while self.wp_idx < len(self.waypoints) - 1:
                wx0, wy0 = self.waypoints[self.wp_idx]
                d0 = math.hypot(wx0 - rx, wy0 - ry)
                if self.wp_idx in self.corner_indices and d0 > 0.09:
                    break
                if d0 <= 0.09:
                    self.wp_idx += 1
                    continue
                if d0 < 0.16:
                    wx1, wy1 = self.waypoints[self.wp_idx + 1]
                    svx, svy = wx1 - wx0, wy1 - wy0
                    slen2 = svx * svx + svy * svy
                    if slen2 > 1e-8 and ((rx - wx0) * svx + (ry - wy0) * svy) > 0.0:
                        self.wp_idx += 1
                        continue
                break

            # Bám sát đường thẳng đã chia mịn với lookahead 0.20m
            lookahead_dist = 0.20 if dist_goal > 0.26 else max(0.08, dist_goal)
            tx, ty = self._lookahead_xy(rx, ry, min_dist=lookahead_dist)

            # Chuyển độ lệch sang hệ tọa độ cục bộ của robot (base_footprint)
            dx_w = tx - rx
            dy_w = ty - ry
            c = math.cos(ryaw)
            s = math.sin(ryaw)
            dx_l = c * dx_w + s * dy_w
            dy_l = -s * dx_w + c * dy_w

            dist_target = math.hypot(dx_l, dy_l)
            if dist_target <= 1e-6:
                self._publish_stop()
                return

            # Tốc độ tiến duy trì ổn định mượt mà theo khoảng cách ĐÍCH CUỐI
            if dist_goal > 0.26:
                speed = self.max_speed
            else:
                ratio = max(0.0, (dist_goal - self.goal_tol) / (0.26 - self.goal_tol))
                speed = self.min_speed + ratio * (self.max_speed - self.min_speed)

            # Xoay đầu robot bám sát hướng tiếp tuyến lộ trình & vector Mecanum hướng thẳng vào (tx, ty)
            target_yaw = math.atan2(dy_w, dx_w)
            yaw_err = self._yaw_err(target_yaw, ryaw)
            wz = 0.0
            if dist_goal > 0.12 and abs(yaw_err) >= 0.035:
                wz = max(-0.55, min(0.55, yaw_err * 1.4))

            if abs(yaw_err) > 0.45:
                speed = self.min_speed * 0.6
                if dist_goal > 0.12 and abs(wz) < 0.14:
                    wz = math.copysign(0.14, yaw_err)
            elif abs(yaw_err) > 0.12:
                speed = max(self.min_speed, speed * math.cos(yaw_err))

            vx = max(-0.05, (dx_l / dist_target) * speed)
            vy = max(-0.14, min(0.14, (dy_l / dist_target) * speed))

            move_angle = math.atan2(vy, vx)

            # Kiểm tra va chạm theo BAO HÌNH SÁT THỰC TẾ (Thân xe + Tay kẹp nhô trước +0.262m) dọc vector (vx, vy):
            # - Hành trình thường (dist_goal > 0.38m): dừng & né khi khoảng hở mép ngoài < obs_stop_dist (0.075m).
            # - Áp sát kệ đích (0.10m < dist_goal <= 0.38m): giảm ngưỡng xuống 0.035m để đậu gọn trước kệ nhưng vẫn chặn đâm trực diện.
            scan_fresh = (now - self.last_scan_stamp) < 1.5
            if scan_fresh and (abs(vx) > 0.01 or abs(vy) > 0.01):
                stop_margin = self.obs_stop_dist if dist_goal > 0.38 else (0.035 if dist_goal > 0.10 else 0.0)
                if stop_margin > 0.0:
                    obs_clr, hit_pt = self._check_swept_obstacle(vx, vy, max_dist=stop_margin + 0.08, pad=0.010)
                    if obs_clr < stop_margin:
                        self._trigger_obstacle_backup(pose, move_angle, obs_clr, vx, vy, hit_pt_base=hit_pt)
                        return

            # Khi vừa chạy vừa xoay cua, giảm tốc xoay nếu đầu tay kẹp sát vật cản
            if scan_fresh and abs(wz) > 0.08 and dist_goal > 0.35:
                sweep_hit = self._check_rotation_sweep_obstacle(wz, margin=0.010)
                if sweep_hit is not None and sweep_hit[2] < GRIPPER_SWEEP_RADIUS:
                    wz = 0.0

            self._publish_local_segment(rx, ry, tx, ty)
            self._publish_cmd(vx, vy, wz)


def main(args=None):
    rclpy.init(args=args)
    node = CardinalNavigatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node._publish_stop()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main()

