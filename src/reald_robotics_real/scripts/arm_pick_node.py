#!/usr/bin/env python3
"""arm_pick_node.py - Điều khiển động học cánh tay nâng & gắp hộp (v3_robot).

Chức năng:
1. Động học thuận / nghịch (FK/IK) cho cụm nâng 5 khớp:
   - elevator_joint (prismatic Z: 0.00 -> 0.19 m)
   - shoulder_joint (revolute Z: -1.5708 -> +1.5708 rad)
   - elbow_joint (revolute Z: -2.20 -> +2.20 rad)
   - gripper_left_joint / gripper_right_joint (revolute Z: -0.50 -> +0.50 rad)
2. Giao tiếp Gazebo (/gazebo/model_states & /gazebo/set_entity_state) để phát hiện,
   tiến sát nhẹ nếu hộp ở ngoài tầm tay, kẹp, nâng cao quá mặt phẳng LiDAR (z~0.244m)
   và giữ hộp di chuyển cứng theo đầu kẹp khi xe chạy sang vị trí khác để thả.
3. Hỗ trợ lệnh qua:
   - Topic /arm/command (std_msgs/String):
       pick | pick:<id> | place | home | carry | open | close |
       elev:<delta> | sh:<delta> | el:<delta> | ik:<x>,<y>,<z>
   - Topic /pick_tag_id (std_msgs/Int32), /place_box (std_msgs/Bool)
   - CLI nhanh: ros2 run reald_robotics_sim arm_pick_node.py --pick 0 / --place / --home
"""

import argparse
import json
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

import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import yaml
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, Int32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# ── THÔNG SỐ HÌNH HỌC ĐỘNG HỌC CÁNH TAY V3 ROBOT (hệ base_footprint) ─────────
# Tại góc shoulder=0, elbow=0 cánh tay duỗi thẳng theo +X để gắp hàng;
# Khi ở HOME (khởi động & khi di chuyển), tay gập gọn sang trái (+90°) và gập khuỷu về sau (+93°)
# nằm hoàn toàn trong khung xe, không che camera/LiDAR và không vướng hộp.
X_SHOULDER = 0.09331      # Tâm khớp vai so với base_footprint (m)
L1 = 0.10000              # Chiều dài đốt arm_link_1 (shoulder -> elbow) (m)
L2 = 0.14500              # Khoảng cách từ elbow -> tâm kẹp giữa 2 ngón tay (m)
Z_BASE_OFFSET = 0.08381   # Chiều cao tâm kẹp tại elevator_joint = 0.0 (m)

ELEV_MIN, ELEV_MAX = 0.0, 0.19
SH_MIN, SH_MAX = -1.5708, 1.5708
EL_MIN, EL_MAX = -2.2000, 2.2000
GRIP_MIN, GRIP_MAX = -0.5000, 0.5000

# Góc đóng/mở kẹp phù hợp hộp hàng 5cm (khe hở tại góc 0 = 12.2mm)
GRIP_OPEN_ANGLE = 0.48    # Mở rộng (~6.7 cm)
GRIP_HOLD_ANGLE = 0.24    # Ôm sát hộp 5 cm (~4.1 cm lực ép nhẹ)
GRIP_STOW_ANGLE = 0.00    # Thu gọn khi không gắp

HOME_JOINTS = [0.000, -1.8918, 1.9647, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE]
CARRY_ELEV = 0.160        # Tâm hộp ở z ≈ 0.244m, cao hẳn trên mặt phẳng LiDAR (0.167m)
SHELF_BOX_Z = 0.128       # Độ cao tâm hộp đặt trên kệ kho tầng 1 (ván z=0.100 -> đáy >= 0.103)
TRAY_BOX_Z = 0.194        # Độ cao tâm hộp đặt trên khay xuất hàng 1..3 (khay z=0.165 -> đáy >= 0.169)
SHELF_TAG_IDS = set(range(0, 22)) | {45}  # Tag cố định gắn trên kệ (0..20) & trạm sạc (21, 45)

JOINT_NAMES = [
    "elevator_joint",
    "shoulder_joint",
    "elbow_joint",
    "gripper_left_joint",
    "gripper_right_joint",
]


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def forward_kinematics(elev: float, sh: float, el: float) -> Tuple[float, float, float, float]:
    """Tính tọa độ tâm kẹp (x, y, z, yaw_rel) trong hệ base_footprint."""
    x = X_SHOULDER + L1 * math.cos(sh) + L2 * math.cos(sh + el)
    y = L1 * math.sin(sh) + L2 * math.sin(sh + el)
    z = Z_BASE_OFFSET + elev
    yaw_rel = math.atan2(math.sin(sh + el), math.cos(sh + el))
    return (x, y, z, yaw_rel)


def inverse_kinematics(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Tính góc khớp (elev, sh, el) để đưa tâm kẹp tới (x, y, z) trong hệ base_footprint."""
    elev = clamp(z - Z_BASE_OFFSET, ELEV_MIN, ELEV_MAX)
    dx = float(x) - X_SHOULDER
    dy = float(y)
    r = math.hypot(dx, dy)
    r_min = abs(L1 - L2) + 0.005
    r_max = L1 + L2 - 0.001
    if r < 1e-6:
        return (elev, 0.0, 0.0)
    r_eff = clamp(r, r_min, r_max)

    cos_el = clamp((r_eff * r_eff - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -1.0, 1.0)
    ang_target = math.atan2(dy, dx)

    candidates = []
    for sign in (1.0, -1.0):
        el = sign * math.acos(cos_el)
        sh = ang_target - math.atan2(L2 * math.sin(el), L1 + L2 * math.cos(el))
        sh = math.atan2(math.sin(sh), math.cos(sh))
        if SH_MIN <= sh <= SH_MAX and EL_MIN <= el <= EL_MAX:
            candidates.append((abs(sh) + abs(el), sh, el))

    if candidates:
        candidates.sort(key=lambda c: c[0])
        _, sh_best, el_best = candidates[0]
        return (elev, sh_best, el_best)

    return (elev, clamp(ang_target, SH_MIN, SH_MAX), 0.0)


class ArmPickNode(Node):
    """Node điều khiển cánh tay nâng & kẹp gắp vật V3."""

    def __init__(self):
        super().__init__("arm_pick_node")
        self.cbg = ReentrantCallbackGroup()

        self.cur_joints: List[float] = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.real_joints: List[float] = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.last_joint_state_time: float = 0.0
        self.joint_lock = threading.Lock()
        self.busy_lock = threading.Lock()
        self.is_busy = False

        # Trạng thái Gazebo & thị giác ArUco
        self.robot_pose: Optional[Pose] = None
        self.box_poses: Dict[str, Pose] = {}
        self.detected_box_tags: List[Tuple[int, float, float]] = []
        self.attached_box: Optional[str] = None
        self.last_picked_box: Optional[str] = None
        self._min_hold_z: float = 0.030
        self._pose_in_flight: bool = False
        self._pose_req_ts: float = 0.0
        self.tags_db: Dict[int, Dict] = self._load_tags_db()

        # Publishers
        self.pub_arm_targets = self.create_publisher(
            Float64MultiArray, "/arm/joint_targets", 10
        )
        self.pub_traj = self.create_publisher(
            JointTrajectory, "/set_joint_trajectory", 10
        )
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/arm/status", 10)

        # Subscribers
        self.sub_cmd = self.create_subscription(
            String, "/arm/command", self.cb_command, 10, callback_group=self.cbg
        )
        self.sub_pick_id = self.create_subscription(
            Int32, "/pick_tag_id", self.cb_pick_id, 10, callback_group=self.cbg
        )
        self.sub_place = self.create_subscription(
            Bool, "/place_box", self.cb_place_bool, 10, callback_group=self.cbg
        )
        self.sub_models = self.create_subscription(
            ModelStates, "/gazebo/model_states", self.cb_model_states, 10, callback_group=self.cbg
        )
        self.sub_joints = self.create_subscription(
            JointState, "/joint_states", self.cb_joint_states, 10, callback_group=self.cbg
        )
        self.sub_tags = self.create_subscription(
            String, "/vision/detected_tags", self.cb_detected_tags, 10, callback_group=self.cbg
        )
        self._last_travel_check = 0.0
        self._has_manual_arm_cmd = False
        self._startup_home_until = time.time() + 10.0
        self.sub_plan = self.create_subscription(
            Path, "/plan", self._cb_nav_plan, 10, callback_group=self.cbg
        )
        self.sub_cmd_vel = self.create_subscription(
            Twist, "/cmd_vel", self.cb_cmd_vel, 10, callback_group=self.cbg
        )

        # Service Gazebo set_entity_state để di chuyển vật theo kẹp
        self.cli_set_entity = self.create_client(
            SetEntityState, "/gazebo/set_entity_state", callback_group=self.cbg
        )

        # Timer 18 Hz (tuần tự chống chồng chéo request) cập nhật vị trí hộp theo đầu kẹp thật
        self.attach_timer = self.create_timer(
            1.0 / 18.0, self._sync_attached_box, callback_group=self.cbg
        )

        # Đảm bảo Gazebo & tay máy gập mượt đúng tư thế HOME ngay khi khởi động
        self._startup_done = False
        self.startup_home_timer = self.create_timer(
            0.5, self._startup_home_tick, callback_group=self.cbg
        )
        self._publish_status("IDLE")
        self.get_logger().info(
            "ArmPickNode (v3_robot) đã sẵn sàng: HOME gập gọn [0.015, 1.52, 1.62, 0.0, 0.0], lắng nghe /arm/command, /pick_tag_id, /place_box."
        )

    @staticmethod
    def _load_tags_db() -> Dict[int, Dict]:
        candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/tag_locations.yaml",
            f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
            os.path.expanduser("~/RB_warehouse_ws/src/reald_robotics/config/tag_locations.yaml"),
        ]
        for path in candidates:
            if os.path.isfile(path):
                try:
                    with open(path, "r", encoding="utf-8") as f:
                        raw = yaml.safe_load(f) or {}
                    return {int(k): v for k, v in raw.get("tags", {}).items()}
                except Exception:
                    pass
        return {}

    def cb_joint_states(self, msg: JointState):
        if not msg.name or not msg.position:
            return
        jmap = dict(zip(msg.name, msg.position))
        if all(k in jmap for k in JOINT_NAMES[:3]):
            vals = [float(jmap.get(k, 0.0)) for k in JOINT_NAMES]
            if all(math.isfinite(v) for v in vals):
                with self.joint_lock:
                    self.real_joints = vals
                    self.last_joint_state_time = time.time()

    def _startup_home_tick(self):
        if (
            self._startup_done
            or self._has_manual_arm_cmd
            or self.attached_box is not None
            or time.time() > self._startup_home_until
        ):
            self.startup_home_timer.cancel()
            return
        if self.is_busy or self.busy_lock.locked():
            return
        with self.joint_lock:
            has_real = self.last_joint_state_time > 0.0
            real = list(self.real_joints)
        # Chờ /joint_states từ Gazebo sẵn sàng rồi mới gập mượt (tránh nhảy góc đột ngột gây NaN ODE)
        if not has_real:
            return
        if all(abs(real[i] - HOME_JOINTS[i]) <= 0.06 for i in range(5)):
            with self.joint_lock:
                self.cur_joints = list(HOME_JOINTS)
            self._publish_joints(list(HOME_JOINTS))
            self._startup_done = True
            self.startup_home_timer.cancel()
            return
        with self.joint_lock:
            self.cur_joints = list(real)
        self._startup_done = True
        self.startup_home_timer.cancel()
        self._run_async(self.do_home)

    def _publish_status(self, text: str):
        msg = String()
        msg.data = text
        self.pub_status.publish(msg)

    def _publish_joints(self, joints: List[float]):
        clamped = [
            clamp(joints[0], ELEV_MIN, ELEV_MAX),
            clamp(joints[1], SH_MIN, SH_MAX),
            clamp(joints[2], EL_MIN, EL_MAX),
            clamp(joints[3], GRIP_MIN, GRIP_MAX),
            clamp(joints[4], GRIP_MIN, GRIP_MAX),
        ]
        with self.joint_lock:
            self.cur_joints = list(clamped)

        arr = Float64MultiArray()
        arr.data = list(clamped)
        self.pub_arm_targets.publish(arr)

        # Nếu cardinal_navigator_node không chạy cùng, gửi thẳng tới Gazebo
        if self.pub_arm_targets.get_subscription_count() == 0:
            jt = JointTrajectory()
            jt.header.frame_id = "base_footprint"
            jt.joint_names = list(JOINT_NAMES)
            pt = JointTrajectoryPoint()
            pt.positions = list(clamped)
            jt.points = [pt]
            self.pub_traj.publish(jt)

    def move_to(self, target: List[float], duration: float = 0.8):
        with self.joint_lock:
            start = list(self.cur_joints)
        steps = max(1, int(duration * 30.0))
        for step in range(1, steps + 1):
            t = step / float(steps)
            # Làm mượt cosine (ease-in-out)
            alpha = 0.5 * (1.0 - math.cos(math.pi * t))
            interp = [start[i] + (target[i] - start[i]) * alpha for i in range(5)]
            self._publish_joints(interp)
            time.sleep(1.0 / 30.0)

    def cb_model_states(self, msg: ModelStates):
        boxes: Dict[str, Pose] = {}
        robot_p: Optional[Pose] = None
        for name, pose in zip(msg.name, msg.pose):
            if name in ("reald_robot", "v3_robot"):
                robot_p = pose
            elif name.startswith("box_id"):
                boxes[name] = pose
        if robot_p is not None:
            self.robot_pose = robot_p
        self.box_poses = boxes

    def _world_to_robot(self, wx: float, wy: float) -> Optional[Tuple[float, float]]:
        if self.robot_pose is None:
            return None
        rx = self.robot_pose.position.x
        ry = self.robot_pose.position.y
        yaw = quat_to_yaw(self.robot_pose.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        dx = c * (wx - rx) + s * (wy - ry)
        dy = -s * (wx - rx) + c * (wy - ry)
        return (dx, dy)

    def _get_world_grasp_pose(self) -> Optional[Tuple[float, float, float, float]]:
        if self.robot_pose is None:
            return None
        with self.joint_lock:
            use_real = (time.time() - self.last_joint_state_time) < 0.4
            src = self.real_joints if use_real else self.cur_joints
            elev, sh, el = src[0], src[1], src[2]
        gx_l, gy_l, gz_l, yaw_rel = forward_kinematics(elev, sh, el)
        rx = self.robot_pose.position.x
        ry = self.robot_pose.position.y
        rz = self.robot_pose.position.z
        ryaw = quat_to_yaw(self.robot_pose.orientation)
        c, s = math.cos(ryaw), math.sin(ryaw)
        wx = rx + c * gx_l - s * gy_l
        wy = ry + s * gx_l + c * gy_l
        wz = max(self._min_hold_z, rz + gz_l)
        wyaw = ryaw + yaw_rel
        if not all(math.isfinite(v) for v in (wx, wy, wz, wyaw)):
            return None
        return (wx, wy, wz, wyaw)

    def _send_box_pose(self, box_name: str, wx: float, wy: float, wz: float, wyaw: float):
        if not self.cli_set_entity.service_is_ready():
            return
        now = time.time()
        if self._pose_in_flight and (now - self._pose_req_ts) < 0.25:
            return
        req = SetEntityState.Request()
        st = EntityState()
        st.name = box_name
        st.reference_frame = "world"
        st.pose.position.x = float(wx)
        st.pose.position.y = float(wy)
        st.pose.position.z = float(wz)
        st.pose.orientation.z = math.sin(wyaw * 0.5)
        st.pose.orientation.w = math.cos(wyaw * 0.5)
        req.state = st
        self._pose_in_flight = True
        self._pose_req_ts = now
        fut = self.cli_set_entity.call_async(req)

        def _done(_f):
            self._pose_in_flight = False

        fut.add_done_callback(_done)

    def _sync_attached_box(self):
        box_name = self.attached_box
        if not box_name:
            return
        gp = self._get_world_grasp_pose()
        if gp is None:
            return
        self._send_box_pose(box_name, gp[0], gp[1], gp[2], gp[3])

    def cb_detected_tags(self, msg: String):
        try:
            items = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(items, list):
            return
        now = time.time()
        found: List[Tuple[int, float, float]] = []
        for it in items:
            if not isinstance(it, dict) or "id" not in it:
                continue
            tid = int(it["id"])
            if tid in SHELF_TAG_IDS:
                continue
            dist = float(it.get("distance_m", 9.9))
            found.append((tid, dist, now))
        if found:
            found.sort(key=lambda x: x[1])
            self.detected_box_tags = found

    def _find_best_nearby_box(self) -> Optional[str]:
        if not self.box_poses or self.robot_pose is None:
            return None
        max_reach_z = Z_BASE_OFFSET + ELEV_MAX + 0.015
        now = time.time()
        # 1. Ưu tiên hộp ArUco mà camera vừa nhìn thấy ở phía trước trong tầm với (<= 0.95m)
        for tid, _, ts in self.detected_box_tags:
            if (now - ts) > 2.5:
                break
            cand = f"box_id{tid}"
            pose = self.box_poses.get(cand)
            if pose is None or pose.position.z > max_reach_z:
                continue
            d = math.hypot(
                pose.position.x - self.robot_pose.position.x,
                pose.position.y - self.robot_pose.position.y,
            )
            if d <= 0.95:
                return cand

        # 2. Tìm hộp gần nhất quanh xe (ưu tiên hộp phía trước, tầng dưới dễ với trước)
        best_front = (None, 999.0)
        best_any = (None, 999.0)
        for name, pose in self.box_poses.items():
            if pose.position.z > max_reach_z:
                continue
            rel = self._world_to_robot(pose.position.x, pose.position.y)
            if rel is None:
                continue
            dx, dy = rel
            d_all = math.hypot(dx, dy)
            if d_all > 0.85:
                continue
            tier_pen = 0.08 * abs(pose.position.z - SHELF_BOX_Z)
            if -0.05 <= dx <= 0.85 and abs(dy) <= 0.35:
                score = math.hypot(dx - 0.32, dy) + tier_pen
                if score < best_front[1]:
                    best_front = (name, score)
            score_any = d_all + tier_pen
            if score_any < best_any[1]:
                best_any = (name, score_any)
        return best_front[0] or best_any[0]

    def _find_target_box(self, box_id: Optional[int]) -> Optional[str]:
        if not self.box_poses:
            return None
        if box_id is not None:
            cand = f"box_id{box_id}"
            if cand in self.box_poses:
                if self.robot_pose is None:
                    return cand
                d = math.hypot(
                    self.box_poses[cand].position.x - self.robot_pose.position.x,
                    self.box_poses[cand].position.y - self.robot_pose.position.y,
                )
                if d <= 1.25:
                    return cand
                self.get_logger().warn(
                    f"[PICK] Hộp {cand} đang cách xe {d:.2f}m (> 1.25m). Hãy di chuyển xe tới gần kệ chứa hộp trước!"
                )
                return None
            # Nếu truyền ID của Tag kệ (0..20, 45) khi hộp được xếp ngẫu nhiên -> tự chọn hộp ArUco ngay tại ô kệ đó
            if box_id in SHELF_TAG_IDS:
                return self._find_best_nearby_box()
            return None
        return self._find_best_nearby_box()

    def _turn_to_xy(self, get_target_xy, timeout: float = 4.5) -> bool:
        """Xoay tại chỗ ở lối đi để đầu xe (+X) hướng thẳng về tọa độ mục tiêu."""
        t_start = time.time()
        while (time.time() - t_start) < timeout and rclpy.ok():
            if self.robot_pose is None:
                break
            tx, ty = get_target_xy()
            if tx is None or ty is None:
                break
            ryaw = quat_to_yaw(self.robot_pose.orientation)
            target_yaw = math.atan2(
                ty - self.robot_pose.position.y,
                tx - self.robot_pose.position.x,
            )
            yaw_err = math.atan2(math.sin(target_yaw - ryaw), math.cos(target_yaw - ryaw))
            if abs(yaw_err) <= 0.04:
                self.pub_cmd_vel.publish(Twist())
                return True
            cmd = Twist()
            cmd.angular.z = clamp(yaw_err * 2.0, -0.9, 0.9)
            if abs(cmd.angular.z) < 0.25:
                cmd.angular.z = math.copysign(0.25, yaw_err)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)
        self.pub_cmd_vel.publish(Twist())
        return False

    def _turn_to_box(self, box_name: str, timeout: float = 4.5) -> bool:
        """Xoay tại chỗ ở lối đi để đầu xe (+X) hướng thẳng về hộp trước khi tiến vào."""
        return self._turn_to_xy(
            lambda: (
                (self.box_poses[box_name].position.x, self.box_poses[box_name].position.y)
                if box_name in self.box_poses
                else (None, None)
            ),
            timeout=timeout,
        )

    def _approach_box(self, box_name: str, desired_dx: float = 0.332) -> bool:
        """Xoay hướng về hộp rồi tiến sát theo trục X/Y để hộp lọt chính giữa 2 ngón tay kẹp."""
        self._turn_to_box(box_name)
        t_start = time.time()
        while (time.time() - t_start) < 4.5 and rclpy.ok():
            pose = self.box_poses.get(box_name)
            if pose is None or self.robot_pose is None:
                break
            rel = self._world_to_robot(pose.position.x, pose.position.y)
            if rel is None:
                break
            dx, dy = rel
            if dx < 0.08 or abs(math.atan2(dy, max(dx, 0.05))) > 0.35:
                self.pub_cmd_vel.publish(Twist())
                self._turn_to_box(box_name, timeout=2.5)
                continue
            err_x = dx - desired_dx
            err_y = dy
            if abs(err_x) <= 0.015 and abs(err_y) <= 0.015:
                self.pub_cmd_vel.publish(Twist())
                return True
            cmd = Twist()
            cmd.linear.x = clamp(err_x * 1.4, -0.14, 0.14)
            cmd.linear.y = clamp(err_y * 1.4, -0.14, 0.14)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.05)
        self.pub_cmd_vel.publish(Twist())
        return False

    def _retract_robot(self, distance: float = 0.22):
        """Lùi thẳng xe theo -X_robot để kéo hộp ra khỏi hốc kệ trước khi nâng cao."""
        if self.robot_pose is None:
            return
        sx, sy = self.robot_pose.position.x, self.robot_pose.position.y
        t_start = time.time()
        while (time.time() - t_start) < 3.5 and rclpy.ok():
            if self.robot_pose is None:
                break
            moved = math.hypot(self.robot_pose.position.x - sx, self.robot_pose.position.y - sy)
            if moved >= distance:
                break
            cmd = Twist()
            cmd.linear.x = -0.15
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)
        self.pub_cmd_vel.publish(Twist())

    def _run_async(self, fn, *args):
        def wrapper():
            with self.busy_lock:
                self.is_busy = True
                try:
                    fn(*args)
                finally:
                    self.is_busy = False
        threading.Thread(target=wrapper, daemon=True).start()

    def do_pick(self, box_id: Optional[int] = None):
        if self.attached_box:
            self.get_logger().warn(f"Tay đang giữ hộp {self.attached_box}, hãy thả trước khi gắp hộp mới.")
            return

        box_name = self._find_target_box(box_id)
        if box_name:
            self.get_logger().info(f"[PICK] Bắt đầu gắp {box_name}...")
            self._publish_status(f"PICKING:{box_name}")
            # 1. Nâng nhẹ & mở rộng kẹp trước khi tiến sát, tránh va quẹt hộp (và dưới tầng kệ trên)
            pose = self.box_poses.get(box_name)
            box_z = pose.position.z if pose else SHELF_BOX_Z
            pre_elev = clamp(box_z - Z_BASE_OFFSET + 0.025, ELEV_MIN, ELEV_MAX)
            with self.joint_lock:
                cur_sh, cur_el = self.cur_joints[1], self.cur_joints[2]
            if abs(cur_sh) > 0.35 or abs(cur_el) > 0.35:
                self.move_to([pre_elev, cur_sh, cur_el, GRIP_STOW_ANGLE, -GRIP_STOW_ANGLE], duration=0.25)
            self.move_to([pre_elev, 0.0, 0.0, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE], duration=0.45)

            rel = self._world_to_robot(pose.position.x, pose.position.y) if pose else None
            need_align = rel is not None and (
                rel[0] < 0.10
                or abs(rel[0] - 0.332) > 0.018
                or abs(rel[1]) > 0.025
                or abs(math.atan2(rel[1], max(rel[0], 1e-4))) > 0.08
            )
            if need_align:
                self._approach_box(box_name, desired_dx=0.332)
                pose = self.box_poses.get(box_name)
                rel = self._world_to_robot(pose.position.x, pose.position.y) if pose else None

            tx, ty = (rel[0], rel[1]) if rel else (0.332, 0.0)
            elev, sh, el = inverse_kinematics(tx, ty, box_z)

            self.move_to([elev, sh, el, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE], duration=0.6)
            time.sleep(0.15)
            # 2. Kẹp chặt hộp 5 cm
            self.move_to([elev, sh, el, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.45)
            self._min_hold_z = max(0.030, box_z + 0.003)
            self.attached_box = box_name
            self.last_picked_box = box_name
            # 3. Nhấc +2.2cm rõ khỏi mặt ván trước khi lùi ra khỏi hốc kệ
            elev_clear = clamp(elev + 0.022, ELEV_MIN, ELEV_MAX)
            self.move_to([elev_clear, sh, el, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.45)
            time.sleep(0.20)
            self._sync_attached_box()
            self._retract_robot(distance=0.22)
            self._min_hold_z = 0.030
            # 4. Nâng lên tư thế mang hàng CARRY (cao hẳn trên tia LiDAR) khi đã ra ngoài kệ
            self.move_to([CARRY_ELEV, 0.0, 0.0, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.8)
            self._publish_status(f"PICKED:{box_name}")
            self.get_logger().info(f"[PICK] Đã gắp & nâng {box_name} lên độ cao an toàn (elev={CARRY_ELEV:.2f}m)!")
        elif self.box_poses:
            self.get_logger().warn("[PICK] Không tìm thấy hộp ArUco nào trong tầm gắp gần xe!")
            self._publish_status(f"EMPTY:{box_id if box_id is not None else 'NONE'}")
        else:
            # Chế độ phần cứng thật: chạy chuỗi động học gắp vật trực tiếp
            self.get_logger().info("[PICK] Chạy chuỗi động học gắp vật (không thấy box_id* mô phỏng gần phía trước)...")
            self._publish_status("PICKING:MANUAL")
            elev, sh, el = inverse_kinematics(0.320, 0.0, SHELF_BOX_Z)
            with self.joint_lock:
                cur_sh, cur_el = self.cur_joints[1], self.cur_joints[2]
            if abs(cur_sh) > 0.35 or abs(cur_el) > 0.35:
                self.move_to([elev, cur_sh, cur_el, GRIP_STOW_ANGLE, -GRIP_STOW_ANGLE], duration=0.25)
            self.move_to([elev, sh, el, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE], duration=0.8)
            self.move_to([elev, sh, el, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.45)
            self.move_to([CARRY_ELEV, 0.0, 0.0, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.9)
            self._publish_status("PICKED:MANUAL")

    def _resolve_place_target(self, dest_tag: Optional[int]) -> Tuple[Optional[int], Optional[float], Optional[float]]:
        if dest_tag is not None and int(dest_tag) in self.tags_db and int(dest_tag) not in (21, 45):
            tp = self.tags_db[int(dest_tag)].get("tag_pose", {})
            if "x" in tp and "y" in tp:
                return int(dest_tag), float(tp["x"]), float(tp["y"])
        if self.robot_pose is None or not self.tags_db:
            return None, None, None
        best = (None, None, None, 0.95)
        for tid, info in self.tags_db.items():
            if tid in (21, 45):
                continue
            tp = info.get("tag_pose", {})
            if "x" not in tp or "y" not in tp:
                continue
            tx, ty = float(tp["x"]), float(tp["y"])
            d = math.hypot(tx - self.robot_pose.position.x, ty - self.robot_pose.position.y)
            if d < best[3]:
                best = (tid, tx, ty, d)
        return best[0], best[1], best[2]

    def do_place(self, dest_tag: Optional[int] = None):
        box_name = self.attached_box
        self.get_logger().info(f"[PLACE] Đang hạ tay thả vật ({box_name or 'MANUAL'}, tag={dest_tag})...")
        self._publish_status(f"PLACING:{box_name or 'MANUAL'}")

        tid, tx, ty = self._resolve_place_target(dest_tag)
        place_z = TRAY_BOX_Z if (tid is not None and tid >= 12) else SHELF_BOX_Z

        if tx is not None and ty is not None and self.robot_pose is not None:
            # Xoay đầu xe hướng thẳng vào khay/kệ trước khi hạ tay đặt hộp
            self._turn_to_xy(lambda: (tx, ty), timeout=4.5)
            # Tiến nhẹ sao cho mép trước tag cách tâm xe ~0.270m (đầu kẹp vươn 0.335m vào giữa khay)
            t0 = time.time()
            while (time.time() - t0) < 3.0 and rclpy.ok():
                rel = self._world_to_robot(tx, ty)
                if rel is None:
                    break
                err_x = rel[0] - 0.270
                err_y = rel[1]
                if abs(err_x) <= 0.018 and abs(err_y) <= 0.020:
                    break
                cmd = Twist()
                cmd.linear.x = clamp(err_x * 1.2, -0.10, 0.10)
                cmd.linear.y = clamp(err_y * 1.2, -0.10, 0.10)
                self.pub_cmd_vel.publish(cmd)
                time.sleep(0.05)
            self.pub_cmd_vel.publish(Twist())

        self._min_hold_z = place_z
        elev_place, sh, el = inverse_kinematics(0.332, 0.0, place_z)
        self.move_to([elev_place, sh, el, GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE], duration=0.85)
        time.sleep(0.28)
        if box_name:
            self._sync_attached_box()
        time.sleep(0.10)

        # Ngắt giữ trước khi mở kẹp để hộp hạ êm trên bề mặt kệ/khay, không bật lực ODE
        self.attached_box = None
        self._min_hold_z = 0.030
        time.sleep(0.08)
        self.move_to([elev_place, sh, el, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE], duration=0.45)
        time.sleep(0.10)

        # Nhấc nhẹ + lùi ra khỏi mép kệ rồi mới thu tay về HOME
        elev_up = clamp(elev_place + 0.025, ELEV_MIN, ELEV_MAX)
        self.move_to([elev_up, sh, el, GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE], duration=0.30)
        if tx is not None:
            self._retract_robot(distance=0.18)

        # Thu tay về HOME an toàn (gập gọn)
        self.do_home()
        self._publish_status(f"PLACED:{box_name or 'MANUAL'}")
        self.get_logger().info(f"[PLACE] Đã thả xong vật ({box_name or 'MANUAL'}) tại z={place_z:.3f}m và thu tay về HOME.")

    def _arm_needs_home(self, tol: float = 0.03) -> bool:
        with self.joint_lock:
            cur = list(self.cur_joints)
            has_real = (time.time() - self.last_joint_state_time) < 1.0
            real = list(self.real_joints)
        if any(abs(cur[i] - HOME_JOINTS[i]) > tol for i in range(5)):
            return True
        if has_real and any(abs(real[i] - HOME_JOINTS[i]) > tol * 2.5 for i in range(5)):
            return True
        return False

    def _enforce_travel_arm_pose(self, source: str):
        if self.is_busy or self.busy_lock.locked():
            return
        now = time.time()
        if now - self._last_travel_check < 1.0:
            return
        if self.attached_box is None:
            if self._arm_needs_home():
                self._last_travel_check = now
                self.get_logger().info(
                    f"[AN TOÀN DI CHUYỂN - {source}] Thu tay máy về HOME gập gọn khi robot di chuyển."
                )
                self._run_async(self.do_home)
        else:
            with self.joint_lock:
                cur = list(self.cur_joints)
            if cur[0] < CARRY_ELEV - 0.025:
                self._last_travel_check = now
                self.get_logger().info(
                    f"[AN TOÀN DI CHUYỂN - {source}] Nâng vật lên cao độ CARRY trên tia LiDAR."
                )
                self._run_async(self.move_to, [CARRY_ELEV, 0.0, 0.0, cur[3], cur[4]], 0.5)

    def _cb_nav_plan(self, msg: Path):
        if not msg.poses:
            return
        self._enforce_travel_arm_pose("PLAN")

    def cb_cmd_vel(self, msg: Twist):
        if (
            abs(float(msg.linear.x)) <= 0.02
            and abs(float(msg.linear.y)) <= 0.02
            and abs(float(msg.angular.z)) <= 0.02
        ):
            return
        self._enforce_travel_arm_pose("CMD_VEL")

    def do_home(self):
        self._publish_status("HOMING")
        with self.joint_lock:
            cur = list(self.cur_joints)
        already_folded = (
            abs(cur[1] - HOME_JOINTS[1]) <= 0.15 and abs(cur[2] - HOME_JOINTS[2]) <= 0.15
        )
        if not already_folded:
            fold_elev = max(cur[0], 0.030)
            if cur[0] < 0.025:
                self.move_to([fold_elev, cur[1], cur[2], GRIP_STOW_ANGLE, -GRIP_STOW_ANGLE], duration=0.28)
            self.move_to(
                [fold_elev, HOME_JOINTS[1], HOME_JOINTS[2], GRIP_STOW_ANGLE, -GRIP_STOW_ANGLE],
                duration=0.70,
            )
        self.move_to(list(HOME_JOINTS), duration=0.25 if not already_folded else 0.35)
        self._publish_status("IDLE" if not self.attached_box else f"PICKED:{self.attached_box}")

    def cb_pick_id(self, msg: Int32):
        self._has_manual_arm_cmd = True
        self._run_async(self.do_pick, int(msg.data))

    def cb_place_bool(self, msg: Bool):
        if msg.data:
            self._has_manual_arm_cmd = True
            self._run_async(self.do_place, None)

    def cb_command(self, msg: String):
        cmd = msg.data.strip()
        if not cmd:
            return
        self._has_manual_arm_cmd = True
        low = cmd.lower()
        if low == "pick":
            self._run_async(self.do_pick, None)
        elif low.startswith("pick:"):
            try:
                bid = int(low.split(":", 1)[1])
            except ValueError:
                bid = None
            self._run_async(self.do_pick, bid)
        elif low == "place":
            self._run_async(self.do_place, None)
        elif low.startswith("place:"):
            try:
                tid = int(low.split(":", 1)[1])
            except ValueError:
                tid = None
            self._run_async(self.do_place, tid)
        elif low == "home":
            self._run_async(self.do_home)
        elif low == "carry":
            with self.joint_lock:
                gl, gr = self.cur_joints[3], self.cur_joints[4]
            self._run_async(self.move_to, [CARRY_ELEV, 0.0, 0.0, gl, gr], 0.7)
        elif low == "open":
            with self.joint_lock:
                j = list(self.cur_joints)
            j[3], j[4] = GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE
            self._publish_joints(j)
        elif low == "close":
            with self.joint_lock:
                j = list(self.cur_joints)
            j[3], j[4] = GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE
            self._publish_joints(j)
        elif low.startswith(("elev:", "sh:", "el:")):
            key, val_s = low.split(":", 1)
            try:
                delta = float(val_s)
            except ValueError:
                return
            with self.joint_lock:
                j = list(self.cur_joints)
            idx = {"elev": 0, "sh": 1, "el": 2}[key]
            j[idx] += delta
            self._publish_joints(j)
        elif low.startswith("ik:"):
            try:
                x, y, z = [float(v) for v in low[3:].split(",")]
            except Exception:
                return
            elev, sh, el = inverse_kinematics(x, y, z)
            with self.joint_lock:
                gl, gr = self.cur_joints[3], self.cur_joints[4]
            self._run_async(self.move_to, [elev, sh, el, gl, gr], 0.6)
        elif low.startswith("joints:"):
            try:
                vals = [float(v) for v in low[7:].split(",")]
                if len(vals) >= 5:
                    self._run_async(self.move_to, vals[:5], 0.6)
            except Exception:
                return


def _send_cli_command(cmd_text: str):
    node = rclpy.create_node("arm_pick_cli_sender")
    pub = node.create_publisher(String, "/arm/command", 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    msg = String()
    msg.data = cmd_text
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.1)
    node.get_logger().info(f"Đã gửi lệnh tới /arm/command: {cmd_text}")
    node.destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(description="Điều khiển cánh tay gắp vật V3 Robot")
    parser.add_argument("--pick", nargs="?", const="auto", default=None, help="Gắp hộp (tùy chọn truyền box ID)")
    parser.add_argument("--place", action="store_true", help="Thả hộp xuống")
    parser.add_argument("--home", action="store_true", help="Đưa tay về HOME")
    parser.add_argument("--open", action="store_true", help="Mở tay kẹp")
    parser.add_argument("--close", action="store_true", help="Đóng tay kẹp")
    parsed, _ = parser.parse_known_args()

    rclpy.init(args=args)

    one_shot = None
    if parsed.pick is not None:
        one_shot = "pick" if parsed.pick == "auto" else f"pick:{parsed.pick}"
    elif parsed.place:
        one_shot = "place"
    elif parsed.home:
        one_shot = "home"
    elif parsed.open:
        one_shot = "open"
    elif parsed.close:
        one_shot = "close"

    if one_shot is not None:
        _send_cli_command(one_shot)
        if rclpy.ok():
            rclpy.shutdown()
        return

    node = ArmPickNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
