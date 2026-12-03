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
import time
from typing import Dict, List, Optional, Tuple

script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)

import rclpy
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


ARM_HOME_JOINTS = _load_arm_home_joints()
ARM_JOINT_NAMES = [
    "elevator_joint",
    "shoulder_joint",
    "elbow_joint",
    "gripper_left_joint",
    "gripper_right_joint",
]


class CardinalNavigatorNode(Node):
    """Điều hướng A* 4 hướng trực giao kèm cơ chế lùi lại và tìm đường mới khi gặp vật cản."""

    def __init__(self):
        super().__init__("cardinal_navigator_node")

        # Tham số an toàn & tốc độ
        self.declare_parameter("max_linear_speed", 0.26)
        self.declare_parameter("min_linear_speed", 0.09)
        self.declare_parameter("backup_speed", 0.18)
        self.declare_parameter("obstacle_stop_dist", 0.34)
        self.declare_parameter("backup_safety_dist", 0.25)
        self.declare_parameter("backup_duration_sec", 1.35)
        self.declare_parameter("goal_tolerance", 0.06)
        self.declare_parameter("waypoint_tolerance", 0.08)
        self.declare_parameter("temp_obstacle_ttl", 15.0)
        self.declare_parameter("temp_obstacle_radius", 0.26)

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
        self.wp_idx = 0
        self.is_estopped = False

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

        # Mô phỏng góc quay 4 bánh Mecanum + đồng bộ 5 khớp tay máy về HOME gập gọn trong Gazebo/RViz
        self.wheel_angles = [0.0, 0.0, 0.0, 0.0]
        self.arm_angles = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.real_arm_joints = [0.0, 0.0, 0.0, 0.0, 0.0]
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
        self.timer = self.create_timer(0.05, self.control_loop, callback_group=self._cb_group)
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

    def _lookahead_xy(self, rx: float, ry: float, min_dist: float = 0.38) -> Tuple[float, float]:
        if not self.waypoints:
            return (rx, ry)
        for idx in range(min(self.wp_idx, len(self.waypoints) - 1), len(self.waypoints)):
            wx, wy = self.waypoints[idx]
            if math.hypot(wx - rx, wy - ry) >= min_dist:
                return (wx, wy)
        return self.waypoints[-1]

    def cb_map(self, msg: OccupancyGrid):
        self.static_map = msg

    def cb_costmap(self, msg: OccupancyGrid):
        self.global_costmap = msg
        # Nếu đang đi mà costmap mới phát hiện vật cản nằm ngay trên quỹ đạo phía trước -> chủ động tìm đường lại
        if self.state == "FOLLOW" and self.waypoints and self.wp_idx < len(self.waypoints):
            if self._is_upcoming_path_blocked(msg):
                self.get_logger().warn("[COSTMAP] Đường đi phía trước bị chặn bởi vật cản mới, đang tính đường vòng A*...")
                self._replan_from_current()

    def cb_estop(self, msg: Bool):
        self.is_estopped = bool(msg.data)
        if self.is_estopped:
            if self.state != "IDLE":
                self._goal_failed = True
            self.state = "IDLE"
            self.goal_xy = None
            self.waypoints = []
            self._publish_stop()

    def cb_scan(self, msg: LaserScan):
        sectors = {"front": 9.9, "back": 9.9, "left": 9.9, "right": 9.9}
        points: List[Tuple[float, float]] = []
        r_min = max(0.12, float(msg.range_min))
        r_max = float(msg.range_max)
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= r_min or r >= r_max:
                continue
            ang = math.atan2(
                math.sin(msg.angle_min + i * msg.angle_increment),
                math.cos(msg.angle_min + i * msg.angle_increment),
            )
            rf = float(r)
            points.append((ang, rf))
            deg = math.degrees(ang)
            if -32.0 <= deg <= 32.0:
                sectors["front"] = min(sectors["front"], rf)
            elif 58.0 <= deg <= 122.0:
                sectors["left"] = min(sectors["left"], rf)
            elif -122.0 <= deg <= -58.0:
                sectors["right"] = min(sectors["right"], rf)
            elif deg >= 148.0 or deg <= -148.0:
                sectors["back"] = min(sectors["back"], rf)

        self.scan_points = points
        self.scan_sectors = sectors
        self.last_scan_stamp = time.time()

    def _min_scan_dist_in_cone(self, center_angle: float, half_cone: float = 0.56) -> float:
        """Khoảng cách vật cản nhỏ nhất trong hình nón ±half_cone (rad) quanh phương di chuyển."""
        min_d = 9.9
        for ang, r in self.scan_points:
            diff = abs(math.atan2(math.sin(ang - center_angle), math.cos(ang - center_angle)))
            if diff <= half_cone and r < min_d:
                min_d = r
        return min_d

    def _needs_arm_home_before_move(self) -> bool:
        if self.arm_holding_box:
            return False
        cur = (
            self.real_arm_joints
            if (self.has_arm_joint_states and (time.time() - self.last_arm_js_time) < 1.5)
            else self.arm_angles
        )
        return any(abs(cur[i] - ARM_HOME_JOINTS[i]) > 0.16 for i in range(5))

    def _begin_navigation(self, skip_arm_check: bool = False) -> bool:
        if not skip_arm_check and self._needs_arm_home_before_move():
            self._publish_stop()
            now = time.time()
            self.arm_home_deadline = now + 2.0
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
                lx, ly = self._lookahead_xy(rx, ry, 0.38)
                path_yaw = math.atan2(ly - ry, lx - rx)
                if abs(self._yaw_err(path_yaw, ryaw)) > 0.35:
                    self.align_path_deadline = time.time() + 5.0
                    self.state = "ALIGN_PATH"
                    self.get_logger().info(
                        f"[ĐẦU ROBOT] Xoay đầu hướng theo lộ trình A* ({math.degrees(path_yaw):.1f}° từ {math.degrees(ryaw):.1f}°) trước khi chạy."
                    )
                    return True
        self.state = "FOLLOW"
        return True

    def cb_goal(self, msg: PoseStamped):
        if self.is_estopped:
            self.get_logger().warn("Đang E-STOP, bỏ qua lệnh mục tiêu mới.")
            return

        gx = float(msg.pose.position.x)
        gy = float(msg.pose.position.y)
        q = msg.pose.orientation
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
        self._active_goal_handle = goal_handle
        target_pose = goal_handle.request.pose
        gx = float(target_pose.pose.position.x)
        gy = float(target_pose.pose.position.y)

        self.cb_goal(target_pose)
        if self.state == "IDLE" or self._goal_failed:
            if self._active_goal_handle is goal_handle:
                self._active_goal_handle = None
            goal_handle.abort()
            return NavigateToPose.Result()

        t_start = time.time()
        while rclpy.ok():
            if self._active_goal_handle is not goal_handle:
                goal_handle.abort()
                return NavigateToPose.Result()

            if goal_handle.is_cancel_requested:
                self.state = "IDLE"
                self.goal_xy = None
                self.waypoints = []
                self._publish_stop()
                self._active_goal_handle = None
                goal_handle.canceled()
                return NavigateToPose.Result()

            if self._goal_succeeded:
                self._active_goal_handle = None
                goal_handle.succeed()
                return NavigateToPose.Result()

            if self._goal_failed or self.state == "IDLE":
                self._active_goal_handle = None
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
                "map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=0.1)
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
                if 0 <= mx < w and 0 <= my < h:
                    if data[my * w + mx] >= 90:
                        return True
                checked_len += seg_len / steps
                if checked_len > 1.2:
                    return False
            p0 = p1
        return False

    def _replan_from_current(self) -> bool:
        if self.goal_xy is None:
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

        # Global costmap đã có inflation sẵn -> inflation_radius_cells=0; map tĩnh thì phồng 0.20m
        planner = AStarPlanner(
            map_data=data,
            width=w,
            height=h,
            resolution=res,
            origin_x=ox,
            origin_y=oy,
            obstacle_threshold=78 if is_costmap else 50,
            inflation_radius_cells=0 if is_costmap else max(1, int(round(0.20 / max(res, 0.01)))),
            allow_diagonal=True,
            turn_penalty=0.05,
        )

        pts = planner.plan((pose[0], pose[1]), self.goal_xy)
        if not pts or len(pts) < 2:
            # Nếu vẫn kẹt do vùng đệm hoặc vật cản tạm cũ, thử giảm vùng đệm nhẹ
            planner_relaxed = AStarPlanner(
                map_data=data,
                width=w,
                height=h,
                resolution=res,
                origin_x=ox,
                origin_y=oy,
                obstacle_threshold=92 if is_costmap else 55,
                inflation_radius_cells=0 if is_costmap else max(1, int(round(0.14 / max(res, 0.01)))),
                allow_diagonal=True,
                turn_penalty=0.05,
            )
            pts = planner_relaxed.plan((pose[0], pose[1]), self.goal_xy)

        if not pts or len(pts) < 2:
            return False

        self.waypoints = pts
        self.wp_idx = 1
        self._publish_paths(pts)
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
        self.pub_cmd.publish(Twist())

    def _publish_cmd(self, vx: float, vy: float, wz: float = 0.0):
        """Phát lệnh vận tốc Mecanum (vx, vy, wz)."""
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(wz)
        self.pub_cmd.publish(cmd)

    def _publish_holonomic(self, vx: float, vy: float):
        self._publish_cmd(vx, vy, 0.0)

    def _trigger_obstacle_backup(
        self,
        pose: Tuple[float, float, float],
        move_angle: float,
        obs_dist: float,
        vx: float,
        vy: float,
    ):
        """Ghi nhận điểm vật cản theo phương chuyển động và lùi ngược lại (-vx, -vy)."""
        rx, ry, ryaw = pose
        dist = min(max(float(obs_dist), 0.22), 0.55)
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
            f"[VẬT CẢN] Phát hiện vật cản theo góc {deg:.0f}° ({dist:.2f}m) -> Lùi ngược (-vx, -vy) tìm đường A* khác!"
        )

    def cb_cmd_vel(self, msg: Twist):
        self.last_cmd_vel = msg
        self.last_cmd_vel_time = time.time()

    def cb_arm_status(self, msg: String):
        text = (msg.data or "").strip()
        self.arm_status_text = text
        self.arm_holding_box = text.startswith(("PICKED:", "PICKING:", "PLACING:"))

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

    def cb_arm_targets(self, msg: Float64MultiArray):
        if len(msg.data) >= 5:
            self._received_arm_target = True
            self.arm_angles = [float(v) for v in msg.data[:5]]
            self.arm_dirty = True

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

    def control_loop(self):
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
            if not self._needs_arm_home_before_move() or now >= self.arm_home_deadline:
                self._arm_home_sent = False
                self._begin_navigation(skip_arm_check=True)
                return
            if not self.arm_holding_box and self.pub_arm_cmd.get_subscription_count() == 0:
                max_steps = [0.005, 0.08, 0.08, 0.05, 0.05]
                for i in range(5):
                    diff = ARM_HOME_JOINTS[i] - self.arm_angles[i]
                    if abs(diff) > 0.004:
                        self.arm_angles[i] += max(-max_steps[i], min(max_steps[i], diff))
                self.arm_dirty = True
            elif (
                not self.arm_holding_box
                and self.arm_status_text != "HOMING"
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

        # ── 1. Trạng thái LÙI LẠI khi gặp vật cản ────────────────────────────
        if self.state == "BACKUP":
            rear_dist = self._min_scan_dist_in_cone(self.backup_angle, half_cone=0.56)
            if now >= self.backup_end_time or rear_dist < self.backup_safe_dist:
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
                lx, ly = self._lookahead_xy(rx, ry, 0.38)
                path_yaw = math.atan2(ly - ry, lx - rx)
                if math.hypot(self.waypoints[-1][0] - rx, self.waypoints[-1][1] - ry) > 0.25 and abs(self._yaw_err(path_yaw, ryaw)) > 0.45:
                    self.align_path_deadline = now + 4.5
                    self.state = "ALIGN_PATH"
                else:
                    self.state = "FOLLOW"
            else:
                if self.replan_attempts <= 3:
                    if len(self.temp_obstacles) > 1:
                        self.temp_obstacles.pop(0)
                    self.replan_wait_until = now + 0.6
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
                self._publish_stop()
                self.state = "FOLLOW"
                return
            rx, ry, ryaw = pose
            gx, gy = self.waypoints[-1]
            if math.hypot(gx - rx, gy - ry) <= 0.25 or now >= self.align_path_deadline:
                self._publish_stop()
                self.state = "FOLLOW"
                return
            lx, ly = self._lookahead_xy(rx, ry, 0.38)
            path_yaw = math.atan2(ly - ry, lx - rx)
            yaw_err = self._yaw_err(path_yaw, ryaw)
            if abs(yaw_err) <= 0.14:
                self._publish_stop()
                self.state = "FOLLOW"
                return
            wz = max(-0.85, min(0.85, yaw_err * 2.0))
            if abs(wz) < 0.18:
                wz = math.copysign(0.18, yaw_err)
            # Nếu đầu robot đang quá sát tường/kệ (< 0.23m), lùi nhẹ để xoay an toàn
            vx_clr = 0.0
            if (now - self.last_scan_stamp) < 1.5 and self.scan_sectors.get("front", 9.9) < 0.23 and abs(yaw_err) > 0.70:
                vx_clr = -0.10
            self._publish_cmd(vx_clr, 0.0, wz)
            return

        # ── 2b. Xoay cân chỉnh thẳng hướng đích (kệ hàng hoặc HOME) ─────────────
        if self.state == "ALIGN_GOAL":
            _, _, ryaw = pose
            yaw_err = self._yaw_err(self.goal_yaw, ryaw)
            if abs(yaw_err) <= 0.045 or now >= self.goal_align_deadline:
                self._publish_stop()
                if now < self.goal_align_deadline and self.goal_settle_until == 0.0:
                    self.goal_settle_until = now + 0.30
                    return
                if now < self.goal_settle_until:
                    return
                if abs(yaw_err) > 0.065 and now < self.goal_align_deadline:
                    self.goal_settle_until = 0.0
                else:
                    self._goal_succeeded = True
                    self.state = "IDLE"
                    self.goal_xy = None
                    self.get_logger().info(f"[HOÀN TẤT] Robot đã tới đích và cân chỉnh đầu (yaw={math.degrees(ryaw):.1f}°)!")
                    return
            self.goal_settle_until = 0.0
            wz = max(-0.95, min(0.95, yaw_err * 2.0))
            if abs(wz) < 0.14:
                wz = math.copysign(0.14, yaw_err)
            self._publish_cmd(0.0, 0.0, wz)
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
                if abs(yaw_err) > 0.045:
                    self.goal_align_deadline = now + 8.5
                    self.goal_settle_until = 0.0
                    self.state = "ALIGN_GOAL"
                    return
                self._goal_succeeded = True
                self.state = "IDLE"
                self.goal_xy = None
                self.get_logger().info(f"[HOÀN TẤT] Robot đã tới đích ({gx:.2f}, {gy:.2f}, yaw={math.degrees(ryaw):.1f}°)!")
                return

            tx, ty = self.waypoints[self.wp_idx]
            is_final_wp = self.wp_idx == len(self.waypoints) - 1
            cur_tol = self.goal_tol if is_final_wp else self.wp_tol

            while not is_final_wp and math.hypot(tx - rx, ty - ry) <= cur_tol:
                self.wp_idx += 1
                tx, ty = self.waypoints[self.wp_idx]
                is_final_wp = self.wp_idx == len(self.waypoints) - 1
                cur_tol = self.goal_tol if is_final_wp else self.wp_tol

            # Chuyển độ lệch sang hệ tọa độ cục bộ của robot (base_footprint)
            dx_w = tx - rx
            dy_w = ty - ry
            c = math.cos(ryaw)
            s = math.sin(ryaw)
            dx_l = c * dx_w + s * dy_w
            dy_l = -s * dx_w + c * dy_w

            dist = math.hypot(dx_l, dy_l)
            if dist <= 1e-6:
                self._publish_stop()
                return

            speed = max(self.min_speed, min(self.max_speed, dist * 1.4))
            wz = 0.0
            if dist_goal > 0.25:
                lx, ly = self._lookahead_xy(rx, ry, 0.38)
                desired_yaw = math.atan2(ly - ry, lx - rx)
                yaw_err = self._yaw_err(desired_yaw, ryaw)
                if abs(yaw_err) >= 0.04:
                    wz = max(-0.75, min(0.75, yaw_err * 1.8))
                if abs(yaw_err) > 0.75:
                    speed = max(0.06, speed * 0.35)

            vx = (dx_l / dist) * speed
            vy = (dy_l / dist) * speed
            move_angle = math.atan2(vy, vx)

            # Kiểm tra vật cản trực tiếp trong hình nón dọc theo vector (vx, vy) đang đi
            scan_fresh = (now - self.last_scan_stamp) < 1.5
            if scan_fresh:
                obs_dist = self._min_scan_dist_in_cone(move_angle, half_cone=0.56)
                if obs_dist < self.obs_stop_dist:
                    self._trigger_obstacle_backup(pose, move_angle, obs_dist, vx, vy)
                    return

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
        node._publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

