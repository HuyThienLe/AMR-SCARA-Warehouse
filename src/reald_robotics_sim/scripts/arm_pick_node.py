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

import re
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, Int32, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# ── ĐỌC CHÍNH XÁC TỌA ĐỘ TỪ CODE ARDUINO datn.ino ────────────────────────────
def _find_datn_ino_path() -> str:
    candidates = [
        os.path.expanduser("~/RB_warehouse_ws/datn.ino"),
        f"{_WS_ROOT}/src/reald_robotics_real/config/datn.ino",
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(
            os.path.join(get_package_share_directory("reald_robotics_real"), "config", "datn.ino")
        )
    except Exception:
        pass
    for p in candidates:
        if p and os.path.isfile(p):
            return p
    return ""


def _parse_datn_ino_constants(ino_path: str) -> Dict[str, Any]:
    """Parse trực tiếp các hằng số tọa độ T1/T2, THU_X/Y, GAP_X/Y, Z_T1, NHAC, GRIP từ datn.ino."""
    cfg: Dict[str, Any] = {
        "source_file": "",
        "thu_x_deg": 0.0,
        "thu_y_deg": 0.0,
        "gap_x_deg": 93.39,
        "gap_y_deg": 61.36,
        "z_t1_mm": 120.0,
        "z_t1_lift_mm": 8.0,
        "t2_uses_zmax": True,
        "z_t2_mm": 220.0,
        "z_max_travel_mm": 1500.0,
        "grip_open_deg": 70,
        "grip_close_deg": 160,
        "grip_step_ms": 5,
        "sign1": 1,
        "sign2": 1,
        "l1_mm": 101.74,
        "l2_mm": 85.0,
        "off1_deg": 0.0,
        "off2_deg": 45.0,
    }
    if not ino_path or not os.path.isfile(ino_path):
        return cfg
    try:
        raw = open(ino_path, "r", encoding="utf-8", errors="ignore").read()
    except Exception:
        return cfg
    text = re.sub(r"/\*.*?\*/", "", raw, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)

    def _find_float(name: str, default: float) -> float:
        m = re.search(rf"\b{name}\s*=\s*([+-]?\d+(?:\.\d+)?)", text)
        return float(m.group(1)) if m else default

    cfg["source_file"] = ino_path
    cfg["thu_x_deg"] = _find_float("THU_X", cfg["thu_x_deg"])
    cfg["thu_y_deg"] = _find_float("THU_Y", cfg["thu_y_deg"])
    cfg["gap_x_deg"] = _find_float("GAP_X", cfg["gap_x_deg"])
    cfg["gap_y_deg"] = _find_float("GAP_Y", cfg["gap_y_deg"])
    cfg["z_t1_mm"] = _find_float("Z_T1", cfg["z_t1_mm"])
    cfg["z_t1_lift_mm"] = _find_float("NHAC", cfg["z_t1_lift_mm"])
    cfg["grip_open_deg"] = int(round(_find_float("GRIP_OPEN", cfg["grip_open_deg"])))
    cfg["grip_close_deg"] = int(round(_find_float("GRIP_CLOSE", cfg["grip_close_deg"])))
    cfg["grip_step_ms"] = int(round(_find_float("GRIP_STEP_MS", cfg["grip_step_ms"])))
    cfg["sign1"] = 1 if _find_float("SIGN1", 1.0) >= 0 else -1
    cfg["sign2"] = 1 if _find_float("SIGN2", 1.0) >= 0 else -1
    cfg["l1_mm"] = _find_float("L1", cfg["l1_mm"])
    cfg["l2_mm"] = _find_float("L2", cfg["l2_mm"])
    cfg["off1_deg"] = _find_float("OFF1", cfg["off1_deg"])
    cfg["off2_deg"] = _find_float("OFF2", cfg["off2_deg"])

    m_hmax = re.search(
        r"HOME_MAX_TRAVEL\s*\[\s*[^\]]*\]\s*=\s*\{\s*([+-]?\d+(?:\.\d+)?)\s*,\s*([+-]?\d+(?:\.\d+)?)\s*,\s*([+-]?\d+(?:\.\d+)?)",
        text,
    )
    if m_hmax:
        cfg["z_max_travel_mm"] = float(m_hmax.group(3))

    m_zt2 = re.search(r"\bZ_T2\s*=\s*([+-]?\d+(?:\.\d+)?)", text)
    m_t2_block = re.search(r"TANG2\s*\[\s*\]\s*=\s*\{(.*?)\}\s*;", text, flags=re.S)
    if m_t2_block:
        t2_body = m_t2_block.group(1)
        if "Z_LEN_MAX" in t2_body:
            cfg["t2_uses_zmax"] = True
            cfg["z_t2_mm"] = cfg["z_t1_mm"] + 100.0
        elif m_zt2:
            cfg["t2_uses_zmax"] = False
            cfg["z_t2_mm"] = float(m_zt2.group(1))
    elif m_zt2:
        cfg["t2_uses_zmax"] = False
        cfg["z_t2_mm"] = float(m_zt2.group(1))
    else:
        cfg["z_t2_mm"] = cfg["z_t1_mm"] + 100.0
    return cfg


# ── THÔNG SỐ HÌNH HỌC ĐỘNG HỌC CÁNH TAY V3 ROBOT (hệ base_footprint) ─────────
# Đồng bộ 1:1 với vị trí công tắc hành trình thực tế (Hình 2) & dây đai đồng trục 34T/62T trong datn.ino:
#   - Tại HOME (THU_X=0°, THU_Y=0°, Z=0mm): vai gập sang phải (-108.39°), khuỷu gập VỀ PHÍA TRƯỚC (+112.57°),
#     tay kẹp hướng thẳng về trước (+4.2°) song song camera, nằm gọn ngoài góc nhìn FOV 50° (đúng ảnh robot thật).
#   - Do motor Y gắn cố định trên bàn nâng với tỉ số puly đồng trục 34/62 (couplingYX=0 trong datn.ino):
#     khi X quay +108.39°, dây đai tự kéo khuỷu mở -(34/62)*108.39° = -59.44°, cộng thêm Y quay 53.13° -> tổng -112.57°
#     nên tại GAP (GAP_X=108.39°, GAP_Y=53.13°), cả vai và khuỷu về đúng (sh=0.00°, el=0.00°) duỗi thẳng +X!
X_SHOULDER = 0.09331      # Tâm khớp vai so với base_footprint (m)
L1 = 0.10000              # Chiều dài đốt arm_link_1 (shoulder -> elbow) (m)
L2 = 0.16300              # Khoảng cách từ elbow -> tâm má kẹp răng cưa bậc thang (m)
Z_BASE_OFFSET = 0.08381   # Chiều cao tâm kẹp tại elevator_joint = 0.0 (m)

ELEV_MIN, ELEV_MAX = 0.0, 0.19
SH_MIN, SH_MAX = -2.1500, 2.1500
EL_MIN, EL_MAX = -2.2000, 2.2000
GRIP_MIN, GRIP_MAX = -0.5000, 0.5000

# Tỉ số kéo dây đai đồng trục Y theo X trong datn.ino (GEAR_Y = (62/20)*(62/34), couplingYX = 0)
BELT_YX_RATIO = 34.0 / 62.0

# Góc đóng/mở kẹp phù hợp hộp hàng 5cm tại má răng cưa bậc thang
GRIP_OPEN_ANGLE = 0.48    # Mở rộng (~7.5 cm) <-> GRIP_OPEN (70°) trong datn.ino
GRIP_HOLD_ANGLE = 0.21    # Ép khít chặt hai mặt hộp 5 cm <-> GRIP_CLOSE (160°) trong datn.ino
GRIP_STOW_ANGLE = GRIP_OPEN_ANGLE  # datn.ino khởi động ở GRIP_START = GRIP_OPEN

_BOOT_INO_CFG = _parse_datn_ino_constants(_find_datn_ino_path())
# Góc gốc công tắc hành trình X/Y trên URDF tính trực tiếp từ GAP_X, GAP_Y trong datn.ino
# để HOME đúng tư thế Hình 2 (kẹp hướng thẳng về trước) và GAP duỗi thẳng (0°, 0°) dọc +X
SH_ENDSTOP_URDF_DEG = -float(_BOOT_INO_CFG["gap_x_deg"])
EL_ENDSTOP_URDF_DEG = BELT_YX_RATIO * float(_BOOT_INO_CFG["gap_x_deg"]) + float(_BOOT_INO_CFG["gap_y_deg"])

HOME_JOINTS = [
    0.000,
    math.radians(SH_ENDSTOP_URDF_DEG + _BOOT_INO_CFG["thu_x_deg"]),
    math.radians(EL_ENDSTOP_URDF_DEG - BELT_YX_RATIO * _BOOT_INO_CFG["thu_x_deg"] - _BOOT_INO_CFG["thu_y_deg"]),
    GRIP_OPEN_ANGLE,
    -GRIP_OPEN_ANGLE,
]
HOME_HOLD_ELEV = 0.000    # Khi thu về HOME (Z=0mm), đáy hộp ~0.059m > sàn và đỉnh ~0.109m < LiDAR (0.167m)
CARRY_ELEV = 0.160        # Tâm hộp ở z ≈ 0.244m, cao hẳn trên mặt phẳng LiDAR (0.167m)
SHELF_BOX_Z = 0.125       # Độ cao tâm hộp Tầng 1 (mặt ván z=0.100 + 0.025) <-> Z_T1 = 120mm trong datn.ino
SHELF_BOX_Z_T2 = 0.225    # Độ cao tâm hộp Tầng 2 (mặt ván z=0.200 + 0.025) <-> Z-MAX trong datn.ino
TRAY_BOX_Z = 0.125        # Độ cao tâm hộp Kệ OUT 1 tầng (mặt ván z=0.100 + 0.025) <-> Z_T1 = 120mm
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

        self.cur_joints: List[float] = list(HOME_JOINTS)
        self.real_joints: List[float] = list(HOME_JOINTS)
        self.last_joint_state_time: float = 0.0
        self.joint_lock = threading.Lock()
        self.busy_lock = threading.Lock()
        self.is_busy = False

        # Nạp chính xác tọa độ cánh tay từ file Arduino datn.ino
        self.ino_cfg: Dict[str, Any] = _parse_datn_ino_constants(_find_datn_ino_path())
        self.datn_ino_source: str = str(self.ino_cfg.get("source_file") or "")
        self.thu_x_deg: float = float(self.ino_cfg["thu_x_deg"])
        self.thu_y_deg: float = float(self.ino_cfg["thu_y_deg"])
        self.gap_x_deg: float = float(self.ino_cfg["gap_x_deg"])
        self.gap_y_deg: float = float(self.ino_cfg["gap_y_deg"])
        self.z_t1_mm: float = float(self.ino_cfg["z_t1_mm"])
        self.z_t1_lift_mm: float = float(self.ino_cfg["z_t1_lift_mm"])
        self.t2_uses_zmax: bool = bool(self.ino_cfg["t2_uses_zmax"])
        self.z_t2_mm: float = float(self.ino_cfg["z_t2_mm"])
        self.grip_open_deg: int = int(self.ino_cfg["grip_open_deg"])
        self.grip_close_deg: int = int(self.ino_cfg["grip_close_deg"])
        self.sign1: int = int(self.ino_cfg["sign1"])
        self.sign2: int = int(self.ino_cfg["sign2"])
        self.ino_l1_mm: float = float(self.ino_cfg["l1_mm"])
        self.ino_l2_mm: float = float(self.ino_cfg["l2_mm"])
        self.ino_off1_deg: float = float(self.ino_cfg["off1_deg"])
        self.ino_off2_deg: float = float(self.ino_cfg["off2_deg"])

        # Trạng thái SCARA mô phỏng đồng bộ giao diện Web /scara/*
        self._abort_flag = threading.Event()
        self._allow_extended_drive: bool = False
        self._scara_status: str = "READY"
        self._scara_homed: Dict[str, bool] = {"x": True, "y": True, "z": True}
        self._scara_is_homing: bool = False
        self._scara_is_picking: bool = False
        self._scara_is_moving: bool = False
        self._scara_active_tier: int = 0
        self._scara_enabled: bool = True
        self._scara_last_error: str = ""
        self._approach_dist_m: float = 0.050
        self._place_pre_retreat_m: float = 0.100
        self._place_advance_m: float = 0.200
        self._place_post_retreat_m: float = 0.150

        # Trạng thái Gazebo & thị giác ArUco kệ (Cách 1: không dùng ArUco trên hộp)
        self.robot_pose: Optional[Pose] = None
        self.box_poses: Dict[str, Pose] = {}
        self.detected_box_tags: List[Tuple[int, float, float]] = []
        self.detected_shelf_tags: Dict[int, Dict] = {}
        self.vision_lock = threading.Lock()
        self.attached_box: Optional[str] = None
        self.last_picked_box: Optional[str] = None
        self._min_hold_z: float = 0.030
        self._pose_in_flight: bool = False
        self._pose_req_ts: float = 0.0
        self._use_link_ref: bool = False
        self._last_sync_sig: Optional[Tuple] = None
        self._manifest_lock = threading.Lock()
        self.active_map_key: str = "lab"
        self.tags_db: Dict[int, Dict] = self._load_tags_db("lab")
        self.offsets_cfg: Dict = self._load_offsets_cfg()
        cam_cfg = self.offsets_cfg.get("camera_to_base") or {}
        self.cam_x: float = float(cam_cfg.get("x_m", 0.12444))
        self.cam_y: float = float(cam_cfg.get("y_m", 0.0))
        self.cam_z: float = float(cam_cfg.get("z_m", 0.05914))
        self.require_roi_check: bool = bool(self.offsets_cfg.get("require_roi_object_check", True))
        self.shelf_group_by_tag: Dict[int, Dict] = {}
        for _, grp in (self.offsets_cfg.get("shelf_groups") or {}).items():
            for tid in grp.get("tag_ids") or []:
                self.shelf_group_by_tag[int(tid)] = grp

        # Publishers
        self.pub_arm_targets = self.create_publisher(
            Float64MultiArray, "/arm/joint_targets", 10
        )
        self.pub_traj = self.create_publisher(
            JointTrajectory, "/set_joint_trajectory", 10
        )
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/arm/status", 10)
        self.pub_scara_state = self.create_publisher(String, "/scara/state", 10)
        self.pub_scara_rx = self.create_publisher(String, "/scara/serial_rx", 20)

        # Subscribers
        self.sub_cmd = self.create_subscription(
            String, "/arm/command", self.cb_command, 10, callback_group=self.cbg
        )
        self.sub_scara_raw = self.create_subscription(
            String, "/scara/raw_cmd", self.cb_scara_raw_cmd, 10, callback_group=self.cbg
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
        qos_map = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_map = self.create_subscription(
            OccupancyGrid, "/map", self.cb_map_grid, qos_map, callback_group=self.cbg
        )

        # ROS 2 Services /scara/* đồng bộ 100% với scara_arm_node.py (để Web Dashboard & CLI điều khiển y hệt robot thật)
        self.srv_scara_home = self.create_service(Trigger, "/scara/home", lambda rq, rs: self._srv_scara_op("home", rs), callback_group=self.cbg)
        self.srv_scara_hx = self.create_service(Trigger, "/scara/home_x", lambda rq, rs: self._srv_scara_op("home_x", rs), callback_group=self.cbg)
        self.srv_scara_hy = self.create_service(Trigger, "/scara/home_y", lambda rq, rs: self._srv_scara_op("home_y", rs), callback_group=self.cbg)
        self.srv_scara_hz = self.create_service(Trigger, "/scara/home_z", lambda rq, rs: self._srv_scara_op("home_z", rs), callback_group=self.cbg)
        self.srv_scara_pt1 = self.create_service(Trigger, "/scara/pick_t1", lambda rq, rs: self._srv_scara_op("pick_t1", rs), callback_group=self.cbg)
        self.srv_scara_pt2 = self.create_service(Trigger, "/scara/pick_t2", lambda rq, rs: self._srv_scara_op("pick_t2", rs), callback_group=self.cbg)
        self.srv_scara_plt1 = self.create_service(Trigger, "/scara/place_t1", lambda rq, rs: self._srv_scara_op("place_t1", rs), callback_group=self.cbg)
        self.srv_scara_plt2 = self.create_service(Trigger, "/scara/place_t2", lambda rq, rs: self._srv_scara_op("place_t2", rs), callback_group=self.cbg)
        self.srv_scara_ept1 = self.create_service(Trigger, "/scara/extend_pick_t1", lambda rq, rs: self._srv_scara_op("extend_pick_t1", rs), callback_group=self.cbg)
        self.srv_scara_ept2 = self.create_service(Trigger, "/scara/extend_pick_t2", lambda rq, rs: self._srv_scara_op("extend_pick_t2", rs), callback_group=self.cbg)
        self.srv_scara_gt1 = self.create_service(Trigger, "/scara/grip_t1", lambda rq, rs: self._srv_scara_op("grip_t1", rs), callback_group=self.cbg)
        self.srv_scara_gt2 = self.create_service(Trigger, "/scara/grip_t2", lambda rq, rs: self._srv_scara_op("grip_t2", rs), callback_group=self.cbg)
        self.srv_scara_eplt1 = self.create_service(Trigger, "/scara/extend_place_t1", lambda rq, rs: self._srv_scara_op("extend_place_t1", rs), callback_group=self.cbg)
        self.srv_scara_eplt2 = self.create_service(Trigger, "/scara/extend_place_t2", lambda rq, rs: self._srv_scara_op("extend_place_t2", rs), callback_group=self.cbg)
        self.srv_scara_rt1 = self.create_service(Trigger, "/scara/release_t1", lambda rq, rs: self._srv_scara_op("release_t1", rs), callback_group=self.cbg)
        self.srv_scara_rt2 = self.create_service(Trigger, "/scara/release_t2", lambda rq, rs: self._srv_scara_op("release_t2", rs), callback_group=self.cbg)
        self.srv_scara_ret = self.create_service(Trigger, "/scara/retract_home", lambda rq, rs: self._srv_scara_op("retract_home", rs), callback_group=self.cbg)
        self.srv_scara_go = self.create_service(Trigger, "/scara/gripper_open", lambda rq, rs: self._srv_scara_op("gripper_open", rs), callback_group=self.cbg)
        self.srv_scara_gc = self.create_service(Trigger, "/scara/gripper_close", lambda rq, rs: self._srv_scara_op("gripper_close", rs), callback_group=self.cbg)
        self.srv_scara_en = self.create_service(Trigger, "/scara/enable", lambda rq, rs: self._srv_scara_op("enable", rs), callback_group=self.cbg)
        self.srv_scara_dis = self.create_service(Trigger, "/scara/disable", lambda rq, rs: self._srv_scara_op("disable", rs), callback_group=self.cbg)
        self.srv_scara_stop = self.create_service(Trigger, "/scara/stop", self._srv_scara_stop, callback_group=self.cbg)
        self.srv_scara_lim = self.create_service(Trigger, "/scara/get_limits", self._srv_scara_get_limits, callback_group=self.cbg)
        self.srv_scara_pos = self.create_service(Trigger, "/scara/get_position", self._srv_scara_get_position, callback_group=self.cbg)

        # Service Gazebo set_entity_state để di chuyển vật theo kẹp
        self.cli_set_entity = self.create_client(
            SetEntityState, "/gazebo/set_entity_state", callback_group=self.cbg
        )

        # Timer 60 Hz theo thời gian thực (tuần tự + bỏ qua khi đứng yên) cập nhật vị trí hộp không rung giật
        self.attach_timer = self.create_timer(
            1.0 / 60.0,
            self._sync_attached_box,
            callback_group=self.cbg,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        # Timer 2 Hz phát trạng thái /scara/state (JSON) cho Web Dashboard
        self.scara_state_timer = self.create_timer(
            0.5,
            self._publish_scara_state,
            callback_group=self.cbg,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

        # Đảm bảo Gazebo & tay máy gập mượt đúng tư thế HOME ngay khi khởi động
        self._startup_done = False
        self.startup_home_timer = self.create_timer(
            0.2, self._startup_home_tick, callback_group=self.cbg
        )
        self._publish_status("READY")
        self._publish_scara_state()
        t2_lbl = f"Z-MAX ({self.z_t2_mm:.0f}mm)" if self.t2_uses_zmax else f"Z={self.z_t2_mm:.1f}mm"
        self.get_logger().info(
            f"ArmPickNode (Gazebo <-> datn.ino) sẵn sàng! Nguồn: '{self.datn_ino_source or 'mặc định'}' | "
            f"HOME(THU)=({self.thu_x_deg:.2f}°, {self.thu_y_deg:.2f}°, Z=0mm) -> URDF[{HOME_JOINTS[0]:.3f}, {HOME_JOINTS[1]:.3f}, {HOME_JOINTS[2]:.3f}] | "
            f"GAP=({self.gap_x_deg:.2f}°, {self.gap_y_deg:.2f}°) | T1: Z={self.z_t1_mm:.1f}mm (+{self.z_t1_lift_mm:.1f}mm) | T2: {t2_lbl}."
        )

    @staticmethod
    def _load_tags_db(map_key: str = "lab") -> Dict[int, Dict]:
        is_room = str(map_key or "lab").strip().lower() == "room"
        fname = "tag_locations_map_phong_rieng.yaml" if is_room else "tag_locations.yaml"
        candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/{fname}",
            f"{_WS_ROOT}/src/reald_robotics_real/config/{fname}",
            f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/{fname}",
            f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/{fname}",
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

    def cb_map_grid(self, msg: OccupancyGrid):
        w = int(msg.info.width)
        h = int(msg.info.height)
        new_key = "room" if (0 < w < 180 and 0 < h < 180) else "lab"
        if new_key != self.active_map_key:
            self.active_map_key = new_key
            self.tags_db = self._load_tags_db(new_key)
            self.get_logger().info(
                f"[ArmPickNode] Đã đồng bộ tọa độ kệ theo bản đồ mới ({new_key}: {w}x{h}px, {len(self.tags_db)} tags)."
            )

    @staticmethod
    def _load_offsets_cfg() -> Dict:
        candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/shelf_pick_offsets.yaml",
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "shelf_pick_offsets.yaml"),
        ]
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.insert(
                0,
                os.path.join(get_package_share_directory("reald_robotics_sim"), "config", "shelf_pick_offsets.yaml"),
            )
        except Exception:
            pass
        for path in candidates:
            if os.path.isfile(path):
                try:
                    with open(path, "r", encoding="utf-8") as f:
                        return yaml.safe_load(f) or {}
                except Exception:
                    pass
        return {}

    def _load_box_manifest(self) -> Dict[int, Dict]:
        is_room = getattr(self, "active_map_key", "lab") == "room"
        fname = "box_locations_map_phong_rieng.yaml" if is_room else "box_locations.yaml"
        candidates = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/{fname}",
            f"{_WS_ROOT}/src/reald_robotics_real/config/{fname}",
            f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/{fname}",
        ]
        for path in candidates:
            if os.path.isfile(path):
                try:
                    with open(path, "r", encoding="utf-8") as f:
                        raw = yaml.safe_load(f) or {}
                    return {int(k): v for k, v in (raw.get("boxes") or {}).items()}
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

    # ── QUY ĐỔI 1:1 GIỮA TỌA ĐỘ ARDUINO datn.ino (độ / mm) VÀ KHỚP GAZEBO URDF ──
    # Mô phỏng đúng động học dây đai đồng trục 34T/62T (couplingYX = 0):
    #   sh_urdf(X)   = -GAP_X + X
    #   el_urdf(X,Y) = +(34/62)*GAP_X + GAP_Y - (34/62)*X - Y
    #   -> HOME (X=0, Y=0)         : sh=-108.39°, el=+112.57° (gập tay kẹp HƯỚNG THẲNG VỀ TRƯỚC đúng Hình 2!)
    #   -> GAP  (X=108.39, Y=53.13): sh=  0.00°,  el=  0.00°  (duỗi thẳng chính giữa +X!)
    def _ino_x_to_sh(self, x_deg: float) -> float:
        return clamp(math.radians(SH_ENDSTOP_URDF_DEG + float(x_deg)), SH_MIN, SH_MAX)

    def _ino_xy_to_el(self, x_deg: float, y_deg: float) -> float:
        return clamp(
            math.radians(EL_ENDSTOP_URDF_DEG - BELT_YX_RATIO * float(x_deg) - float(y_deg)),
            EL_MIN,
            EL_MAX,
        )

    def _sh_to_ino_x(self, sh_rad: float) -> float:
        return math.degrees(float(sh_rad)) - SH_ENDSTOP_URDF_DEG

    def _shel_to_ino_y(self, sh_rad: float, el_rad: float) -> float:
        x_deg = self._sh_to_ino_x(sh_rad)
        return EL_ENDSTOP_URDF_DEG - BELT_YX_RATIO * x_deg - math.degrees(float(el_rad))

    def _ino_z_to_elev(self, z_mm: float) -> float:
        """Ánh xạ cao độ Z (mm) trong datn.ino sang elevator_joint (m) trên URDF Gazebo:
          - Z = 0.0 mm (HOME Z-MIN)       -> elev = 0.0000 m (tâm kẹp 0.0838 m)
          - Z = Z_T1 (120.0 mm)           -> elev = 0.0412 m (tâm kẹp 0.1250 m = Tầng 1)
          - Z = Z_T1 + NHAC (128.0 mm)    -> elev = 0.0492 m (tâm kẹp 0.1330 m = Tầng 1 + 8mm)
          - Z = Z-MAX (220.0 mm)          -> elev = 0.1412 m (tâm kẹp 0.2250 m = Tầng 2)
        """
        z_t1_elev = max(0.01, SHELF_BOX_Z - Z_BASE_OFFSET)
        z_val = float(z_mm)
        if z_val <= 0.0:
            return 0.0
        if self.z_t1_mm > 1e-3 and z_val <= self.z_t1_mm:
            return clamp(z_t1_elev * (z_val / self.z_t1_mm), ELEV_MIN, ELEV_MAX)
        return clamp(z_t1_elev + (z_val - self.z_t1_mm) / 1000.0, ELEV_MIN, ELEV_MAX)

    def _elev_to_ino_z(self, elev_m: float) -> float:
        z_t1_elev = max(0.01, SHELF_BOX_Z - Z_BASE_OFFSET)
        ev = max(0.0, float(elev_m))
        if ev <= z_t1_elev:
            return self.z_t1_mm * (ev / z_t1_elev)
        return self.z_t1_mm + (ev - z_t1_elev) * 1000.0

    def _ino_z_t2_mm(self) -> float:
        if self.t2_uses_zmax:
            return self.z_t1_mm + (SHELF_BOX_Z_T2 - SHELF_BOX_Z) * 1000.0
        return self.z_t2_mm

    def _ino_grip_to_rad(self, grip_deg: float) -> float:
        span = float(self.grip_close_deg - self.grip_open_deg)
        if abs(span) < 1e-3:
            return GRIP_OPEN_ANGLE
        frac = clamp((float(grip_deg) - float(self.grip_open_deg)) / span, 0.0, 1.0)
        return GRIP_OPEN_ANGLE + frac * (GRIP_HOLD_ANGLE - GRIP_OPEN_ANGLE)

    def _rad_to_ino_grip(self, gl_rad: float) -> float:
        span = float(GRIP_HOLD_ANGLE - GRIP_OPEN_ANGLE)
        if abs(span) < 1e-6:
            return float(self.grip_open_deg)
        frac = clamp((float(gl_rad) - GRIP_OPEN_ANGLE) / span, 0.0, 1.0)
        return float(self.grip_open_deg) + frac * float(self.grip_close_deg - self.grip_open_deg)

    def _ino_pose_to_urdf(self, x_deg: float, y_deg: float, z_mm: float, grip_deg: Optional[float] = None) -> List[float]:
        if grip_deg is None:
            with self.joint_lock:
                gl, gr = self.cur_joints[3], self.cur_joints[4]
        else:
            gl = self._ino_grip_to_rad(grip_deg)
            gr = -gl
        return [
            self._ino_z_to_elev(z_mm),
            self._ino_x_to_sh(x_deg),
            self._ino_xy_to_el(x_deg, y_deg),
            gl,
            gr,
        ]

    def _get_current_ino_pose(self) -> Tuple[float, float, float, float]:
        with self.joint_lock:
            elev, sh, el, gl = self.cur_joints[0], self.cur_joints[1], self.cur_joints[2], self.cur_joints[3]
        return (
            self._sh_to_ino_x(sh),
            self._shel_to_ino_y(sh, el),
            self._elev_to_ino_z(elev),
            self._rad_to_ino_grip(gl),
        )

    def _publish_scara_state(self):
        ix, iy, iz, ig = self._get_current_ino_pose()
        t1 = math.radians(self.ino_off1_deg + self.sign1 * ix)
        t2 = math.radians(self.ino_off2_deg + self.sign2 * iy)
        cx = self.ino_l1_mm * math.cos(t1) + self.ino_l2_mm * math.cos(t1 + t2)
        cy = self.ino_l1_mm * math.sin(t1) + self.ino_l2_mm * math.sin(t1 + t2)
        z_t2 = self._ino_z_t2_mm()
        lim = {
            "x": 1 if abs(ix - self.thu_x_deg) <= 1.5 else 0,
            "y": 1 if abs(iy - self.thu_y_deg) <= 1.5 else 0,
            "z": 1 if iz <= 1.5 else 0,
            "zmax": 1 if abs(iz - z_t2) <= 2.0 else 0,
        }
        payload = {
            "connected": True,
            "port": "GAZEBO_SIM (datn.ino)",
            "status": self._scara_status,
            "is_homing": bool(self._scara_is_homing),
            "is_picking": bool(self._scara_is_picking),
            "is_moving": bool(self._scara_is_moving),
            "holding_box": bool(self.attached_box is not None),
            "active_tier": int(self._scara_active_tier),
            "homed": dict(self._scara_homed),
            "pos_deg_mm": {"x": round(ix, 2), "y": round(iy, 2), "z": round(iz, 1)},
            "grip_deg": round(ig, 1),
            "cart_mm": {"x": round(cx, 2), "y": round(cy, 2), "z": round(iz, 1)},
            "limits": lim,
            "last_error": self._scara_last_error,
            "datn_ino": {
                "source": self.datn_ino_source,
                "thu_x": self.thu_x_deg,
                "thu_y": self.thu_y_deg,
                "gap_x": self.gap_x_deg,
                "gap_y": self.gap_y_deg,
                "z_t1": self.z_t1_mm,
                "nhac": self.z_t1_lift_mm,
                "t2_zmax": self.t2_uses_zmax,
                "z_t2": round(z_t2, 1),
                "grip_open": self.grip_open_deg,
                "grip_close": self.grip_close_deg,
            },
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub_scara_state.publish(msg)

    def _publish_status(self, text: str):
        self._scara_status = str(text)
        msg = String()
        msg.data = text
        self.pub_status.publish(msg)
        self._publish_scara_state()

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

    def move_to(self, target: List[float], duration: float = 0.8) -> bool:
        with self.joint_lock:
            start = list(self.cur_joints)
        steps = max(1, int(duration * 60.0))
        self._scara_is_moving = True
        try:
            for step in range(1, steps + 1):
                if self._abort_flag.is_set() or not rclpy.ok():
                    return False
                t = step / float(steps)
                # Làm mượt cosine (ease-in-out)
                alpha = 0.5 * (1.0 - math.cos(math.pi * t))
                interp = [start[i] + (target[i] - start[i]) * alpha for i in range(5)]
                self._publish_joints(interp)
                time.sleep(1.0 / 60.0)
            return True
        finally:
            self._scara_is_moving = False
            self._publish_scara_state()

    def cb_model_states(self, msg: ModelStates):
        boxes: Dict[str, Pose] = {}
        robot_p: Optional[Pose] = None
        for name, pose in zip(msg.name, msg.pose):
            if name in ("reald_robot", "v3_robot"):
                robot_p = pose
                self._robot_model_name = name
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
            # Dùng quỹ đạo khớp chuẩn cur_joints để tránh rung lắc do nhiễu /joint_states
            elev, sh, el = self.cur_joints[0], self.cur_joints[1], self.cur_joints[2]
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

    def _send_box_pose(
        self,
        box_name: str,
        wx: float,
        wy: float,
        wz: float,
        wyaw: float,
        ref_frame: str = "world",
        pending_sig: Optional[Tuple] = None,
        force: bool = False,
    ):
        if not self.cli_set_entity.service_is_ready():
            return
        now = time.time()
        if not force and self._pose_in_flight and (now - self._pose_req_ts) < 0.25:
            return
        req = SetEntityState.Request()
        st = EntityState()
        st.name = box_name
        st.reference_frame = ref_frame
        st.pose.position.x = float(wx)
        st.pose.position.y = float(wy)
        st.pose.position.z = float(wz)
        st.pose.orientation.z = math.sin(wyaw * 0.5)
        st.pose.orientation.w = math.cos(wyaw * 0.5)
        req.state = st
        self._pose_in_flight = True
        self._pose_req_ts = now
        fut = self.cli_set_entity.call_async(req)

        def _done(f):
            self._pose_in_flight = False
            try:
                res = f.result()
            except Exception:
                res = None
            if res is not None and res.success:
                if pending_sig is not None:
                    self._last_sync_sig = pending_sig
            elif ref_frame != "world" and self._use_link_ref:
                self._use_link_ref = False
                self._last_sync_sig = None
                self.get_logger().warn(
                    f"[SYNC] reference_frame '{ref_frame}' không khả dụng -> chuyển fallback sang 'world'."
                )

        fut.add_done_callback(_done)

    def _sync_attached_box(self, force: bool = False):
        box_name = self.attached_box
        if not box_name:
            self._last_sync_sig = None
            return
        if self.robot_pose is None:
            return
        with self.joint_lock:
            elev, sh, el = self.cur_joints[0], self.cur_joints[1], self.cur_joints[2]
        rp = self.robot_pose
        ryaw = quat_to_yaw(rp.orientation)
        sig = (
            box_name,
            round(rp.position.x, 4),
            round(rp.position.y, 4),
            round(rp.position.z, 4),
            round(ryaw, 4),
            round(elev, 4),
            round(sh, 4),
            round(el, 4),
            self._use_link_ref,
        )
        if not force and self._last_sync_sig == sig:
            return
        if self._use_link_ref:
            model_name = getattr(self, "_robot_model_name", "reald_robot")
            self._send_box_pose(
                box_name,
                L2,
                0.0,
                -0.00945,
                0.0,
                ref_frame=f"{model_name}::arm_link_2",
                pending_sig=sig,
                force=force,
            )
            return
        gp = self._get_world_grasp_pose()
        if gp is None:
            return
        self._send_box_pose(
            box_name,
            gp[0],
            gp[1],
            gp[2],
            gp[3],
            ref_frame="world",
            pending_sig=sig,
            force=force,
        )

    def cb_detected_tags(self, msg: String):
        try:
            items = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(items, list):
            return
        now = time.time()
        found_boxes: List[Tuple[int, float, float]] = []
        with self.vision_lock:
            for it in items:
                if not isinstance(it, dict) or "id" not in it:
                    continue
                tid = int(it["id"])
                dist = float(it.get("distance_m", 9.9))
                if tid in SHELF_TAG_IDS:
                    prev = self.detected_shelf_tags.get(tid, {})
                    hist = [h for h in prev.get("roi_history", []) if (now - h[0]) < 1.8]
                    roi_valid = bool(it.get("roi_valid", False))
                    slot_has_box = it.get("slot_has_box")
                    roi_score = float(it.get("roi_score", 0.0))
                    if roi_valid and slot_has_box is not None:
                        hist.append((now, bool(slot_has_box), roi_score))
                        hist = hist[-7:]
                    self.detected_shelf_tags[tid] = {
                        "id": tid,
                        "x_m": float(it.get("x_m", 0.0)),
                        "y_m": float(it.get("y_m", 0.0)),
                        "z_m": float(it.get("z_m", dist)),
                        "distance_m": dist,
                        "yaw_deg": float(it.get("yaw_deg", 0.0)),
                        "cx_norm": float(it.get("cx_norm", 0.0)),
                        "roi_valid": roi_valid,
                        "slot_has_box": slot_has_box,
                        "roi_score": roi_score,
                        "roi_history": hist,
                        "ts": now,
                    }
                else:
                    found_boxes.append((tid, dist, now))
        if found_boxes:
            found_boxes.sort(key=lambda x: x[1])
            self.detected_box_tags = found_boxes

    def _get_fresh_shelf_tag(self, shelf_tid: int, max_age: float = 0.8) -> Optional[Dict]:
        now = time.time()
        with self.vision_lock:
            entry = self.detected_shelf_tags.get(int(shelf_tid))
            if entry and (now - entry["ts"]) <= max_age:
                return dict(entry)
        return None

    def _get_shelf_group_cfg(self, shelf_tid: int) -> Dict:
        grp = self.shelf_group_by_tag.get(int(shelf_tid))
        if grp:
            return grp
        is_tray = int(shelf_tid) >= 12
        return {
            "dock_tag_x_m": 0.285 if is_tray else 0.282,
            "dock_tol_x_m": 0.025,
            "dock_tol_y_m": 0.025,
            "dock_tol_yaw_deg": 10.0,
            "box_offset_from_tag": {
                "dx_into_shelf_m": 0.057 if is_tray else 0.068,
                "dy_lateral_m": 0.0,
                "z_pick_m": TRAY_BOX_Z if is_tray else SHELF_BOX_Z,
                "z_place_m": 0.190 if is_tray else 0.125,
                "z_lift_m": 0.022,
            },
            "roi_check": {"enabled": not is_tray, "non_bg_ratio_thresh": 0.20},
        }

    def _resolve_target_shelf_tag(self, target_id: Optional[int]) -> Optional[int]:
        """Xác định ID ArUco KỆ cần gắp (Cách 1: luôn dùng mã ArUco kệ, không đọc ArUco hộp)."""
        if target_id is not None:
            tid_i = int(target_id)
            if tid_i in SHELF_TAG_IDS and tid_i not in (21, 45):
                return tid_i
            # Nếu Web/CLI truyền box_id cũ (vd 22..25) -> tra ô kệ (shelf_tag_id) tương ứng trong manifest
            manifest = self._load_box_manifest()
            m_entry = manifest.get(tid_i)
            if isinstance(m_entry, dict) and m_entry.get("shelf_tag_id") is not None:
                st = int(m_entry["shelf_tag_id"])
                if st in SHELF_TAG_IDS and st not in (21, 45):
                    return st

        # Ưu tiên ArUco kệ đang nhìn thấy rõ nhất trước camera (<= 2.0s)
        now = time.time()
        with self.vision_lock:
            visible = [
                dict(v)
                for k, v in self.detected_shelf_tags.items()
                if k not in (21, 45) and (now - v["ts"]) <= 2.0 and v["z_m"] <= 1.15
            ]
        if visible:
            visible.sort(key=lambda v: abs(v["x_m"]) + 0.5 * v["z_m"])
            return int(visible[0]["id"])

        # Fallback: tìm ô kệ gần robot nhất trong tag_locations.yaml
        if self.robot_pose is not None and self.tags_db:
            best = (None, 1.05)
            for tid, info in self.tags_db.items():
                if tid in (21, 45):
                    continue
                tp = info.get("tag_pose", {})
                if "x" not in tp or "y" not in tp:
                    continue
                d = math.hypot(
                    float(tp["x"]) - self.robot_pose.position.x,
                    float(tp["y"]) - self.robot_pose.position.y,
                )
                if d < best[1]:
                    best = (int(tid), d)
            if best[0] is not None:
                return best[0]
        return None

    def _check_camera_roi_has_box(
        self, shelf_tid: int, grp: Dict, wait_sec: float = 0.85
    ) -> Tuple[Optional[bool], float]:
        """Đọc kết quả ROI từ camera ngay phía trên ArUco kệ (voting nhiều frame) để xác nhận có hộp trơn hay trống."""
        roi_cfg = grp.get("roi_check") or {}
        if not self.require_roi_check or not bool(roi_cfg.get("enabled", False)):
            return True, 1.0

        t0 = time.time()
        while (time.time() - t0) < wait_sec and rclpy.ok():
            det = self._get_fresh_shelf_tag(shelf_tid, max_age=0.6)
            if det and len(det.get("roi_history", [])) >= 2:
                break
            time.sleep(0.06)

        det = self._get_fresh_shelf_tag(shelf_tid, max_age=1.2)
        if not det:
            return None, 0.0
        hist = det.get("roi_history") or []
        if not hist:
            if det.get("roi_valid") and det.get("slot_has_box") is not None:
                return bool(det["slot_has_box"]), float(det.get("roi_score", 0.0))
            return None, 0.0

        scores = sorted(h[2] for h in hist)
        med_score = float(scores[len(scores) // 2])
        votes_true = sum(1 for h in hist if h[1])
        has_box = votes_true >= (len(hist) / 2.0)
        return has_box, med_score

    def _align_to_shelf_tag_via_camera(self, shelf_tid: int, grp: Dict) -> Optional[Dict]:
        """Căn chỉnh thân xe trước ArUco kệ CHỈ BẰNG CAMERA theo 2 pha chống cắt mép:
        - Pha 1: Kéo mã ArUco kệ vào chính giữa khung hình (|tx| <= 2.5cm, |yaw| <= 10°) TRƯỚC khi tiến gần.
        - Pha 2: Tiến chậm đúng cự ly dock_tag_x_m (tay máy SCARA tự bù sai số dư bằng IK).
        - Edge recovery: Nếu mã vừa trôi ra sát mép ảnh -> dịch/lùi nhẹ kéo mã trở lại ngay.
        """
        # 1. Nếu camera chưa thấy mã kệ -> xoay đầu xe hướng về tag_pose trong map để đưa mã vào khung hình
        if self._get_fresh_shelf_tag(shelf_tid, max_age=0.6) is None:
            tinfo = self.tags_db.get(int(shelf_tid), {})
            tp = tinfo.get("tag_pose", {})
            if "x" in tp and "y" in tp and self.robot_pose is not None:
                self._turn_to_xy(lambda: (float(tp["x"]), float(tp["y"])), timeout=4.5)
                time.sleep(0.25)

        dock_x = float(grp.get("dock_tag_x_m", 0.282))
        tol_x = float(grp.get("dock_tol_x_m", 0.020))
        tol_y = float(grp.get("dock_tol_y_m", 0.020))
        tol_yaw = float(grp.get("dock_tol_yaw_deg", 10.0))

        t0 = time.time()
        stable_hits = 0
        last_det: Optional[Dict] = None
        while (time.time() - t0) < 9.0 and rclpy.ok():
            det = self._get_fresh_shelf_tag(shelf_tid, max_age=0.45)
            if det is None:
                # Edge recovery: kéo mã vừa trượt khỏi mép ảnh quay lại khung hình
                if last_det is not None:
                    cmd = Twist()
                    ltx = float(last_det.get("x_m", 0.0))
                    ltz = float(last_det.get("z_m", 0.20))
                    if abs(ltx) > 0.03:
                        cmd.linear.y = -math.copysign(0.055, ltx)
                    if ltz < 0.16:
                        cmd.linear.x = -0.045
                    self.pub_cmd_vel.publish(cmd)
                else:
                    self.pub_cmd_vel.publish(Twist())
                time.sleep(0.05)
                continue

            last_det = det
            tag_x_rob = self.cam_x + float(det["z_m"])
            tag_y_rob = self.cam_y - float(det["x_m"])
            yaw_deg = float(det.get("yaw_deg", 0.0))
            cx_norm = float(det.get("cx_norm", 0.0))

            err_x = tag_x_rob - dock_x
            err_y = tag_y_rob
            if abs(err_x) <= tol_x and abs(err_y) <= tol_y and abs(yaw_deg) <= tol_yaw:
                stable_hits += 1
                self.pub_cmd_vel.publish(Twist())
                if stable_hits >= 2:
                    self.get_logger().info(
                        f"[PICK-CACH1] Đã căn chuẩn trước ArUco kệ Tag #{shelf_tid}: "
                        f"tag_x={tag_x_rob:.3f}m, tag_y={tag_y_rob:+.3f}m, yaw={yaw_deg:+.1f}°"
                    )
                    break
                time.sleep(0.08)
                continue

            stable_hits = 0
            cmd = Twist()
            # Pha 1 (Center-First): Nếu mã còn lệch ngang > 2.5cm hoặc gần mép (|cx_norm| > 0.28)
            # -> CHỈ dịch ngang & xoay cân góc trước, KHÔNG tiến tới để không cắt mất mã khỏi FOV!
            if abs(err_y) > 0.025 or abs(cx_norm) > 0.28:
                cmd.linear.y = clamp(err_y * 0.95, -0.08, 0.08)
                if abs(cmd.linear.y) < 0.03:
                    cmd.linear.y = math.copysign(0.03, err_y)
                if abs(yaw_deg) > 5.0:
                    cmd.angular.z = clamp(math.radians(yaw_deg) * 0.8, -0.22, 0.22)
            else:
                # Pha 2: Mã đã nằm gọn ở giữa ảnh -> tiến/lùi đúng cự ly dock_x đồng thời tinh chỉnh ngang
                cmd.linear.x = clamp(err_x * 0.85, -0.07, 0.07)
                if abs(err_x) > tol_x and abs(cmd.linear.x) < 0.025:
                    cmd.linear.x = math.copysign(0.025, err_x)
                cmd.linear.y = clamp(err_y * 0.80, -0.05, 0.05)
                if abs(yaw_deg) > 4.0:
                    cmd.angular.z = clamp(math.radians(yaw_deg) * 0.8, -0.20, 0.20)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.05)

        self.pub_cmd_vel.publish(Twist())
        time.sleep(0.25)
        return self._get_fresh_shelf_tag(shelf_tid, max_age=0.8) or last_det

    def _compute_compensated_pick_pose(
        self, shelf_tid: int, grp: Dict, cam_det: Optional[Dict], tier: int = 1
    ) -> Tuple[float, float, float, str]:
        """Tính tọa độ gắp (x, y, z) trong hệ base_footprint = Offset chuẩn từ ArUco kệ + Bù sai số dư camera."""
        off = grp.get("box_offset_from_tag") or {}
        dx_into = float(off.get("dx_into_shelf_m", 0.068))
        dy_lat = float(off.get("dy_lateral_m", 0.0))
        if int(shelf_tid) >= 12:
            z_pick = float(off.get("z_pick_m", TRAY_BOX_Z))
        elif int(tier) == 2:
            z_pick = float(off.get("z_pick_t2_m", SHELF_BOX_Z_T2))
        else:
            z_pick = float(off.get("z_pick_m", SHELF_BOX_Z))

        if cam_det is not None:
            tag_x_rob = self.cam_x + float(cam_det["z_m"])
            tag_y_rob = self.cam_y - float(cam_det["x_m"])
            yaw_deg = float(cam_det.get("yaw_deg", 0.0))
            yaw_rad = math.radians(clamp(yaw_deg, -30.0, 30.0))
            # Pháp tuyến hướng VÀO SÂU KỆ trong hệ base_footprint: (cos(yaw_rad), sin(yaw_rad))
            pick_x = tag_x_rob + dx_into * math.cos(yaw_rad) - dy_lat * math.sin(yaw_rad)
            pick_y = tag_y_rob + dx_into * math.sin(yaw_rad) + dy_lat * math.cos(yaw_rad)
            src_desc = (
                f"CAMERA_SHELF_TAG#{shelf_tid}_T{tier}(tz={cam_det['z_m']:.3f}m, "
                f"tx={cam_det['x_m']:+.3f}m, yaw={yaw_deg:+.1f}deg)"
            )
            return pick_x, pick_y, z_pick, src_desc

        # Fallback nếu camera tạm che khuất: dùng tag_pose tĩnh của kệ trong map + offset chuẩn
        tinfo = self.tags_db.get(int(shelf_tid), {})
        tp = tinfo.get("tag_pose", {})
        tnav = tinfo.get("target_pose", {})
        if "x" in tp and "y" in tp and self.robot_pose is not None:
            syaw = float(tnav.get("yaw", 0.0))
            wx = float(tp["x"]) + dx_into * math.cos(syaw)
            wy = float(tp["y"]) + dx_into * math.sin(syaw)
            rel = self._world_to_robot(wx, wy)
            if rel is not None:
                return rel[0], rel[1], z_pick, f"MAP_SHELF_TAG#{shelf_tid}_T{tier}"
        return 0.350, 0.0, z_pick, f"FIXED_NOMINAL_T{tier}"

    def _find_box_inside_gripper(self, tol_xy: float = 0.055, tol_z: float = 0.045) -> Tuple[Optional[str], float]:
        """Kiểm tra vật lý Gazebo tại thời điểm đóng kẹp: hộp trơn nào nằm lọt giữa 2 má kẹp?"""
        gp = self._get_world_grasp_pose()
        if gp is None or not self.box_poses:
            return None, 999.0
        gx, gy, gz, _ = gp
        best_name = None
        best_d = 999.0
        min_any_d = 999.0
        for name, pose in self.box_poses.items():
            d_xy = math.hypot(pose.position.x - gx, pose.position.y - gy)
            d_z = abs(pose.position.z - gz)
            if d_xy < min_any_d:
                min_any_d = d_xy
            if d_xy <= tol_xy and d_z <= tol_z and d_xy < best_d:
                best_name = name
                best_d = d_xy
        return best_name, (best_d if best_name is not None else min_any_d)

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

    def _turn_to_xy(self, get_target_xy, timeout: float = 6.0) -> bool:
        """Xoay tại chỗ chậm rãi ở lối đi để đầu xe (+X) hướng thẳng về tọa độ mục tiêu."""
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
            if abs(yaw_err) <= 0.035:
                self.pub_cmd_vel.publish(Twist())
                return True
            cmd = Twist()
            cmd.angular.z = clamp(yaw_err * 1.0, -0.35, 0.35)
            if abs(cmd.angular.z) < 0.05:
                cmd.angular.z = math.copysign(0.05, yaw_err)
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

    def _approach_box(self, box_name: str, desired_dx: float = 0.350) -> bool:
        """Xoay hướng về hộp rồi tiến áp sát chậm rãi theo trục X/Y để hộp lọt chính giữa 2 ngón tay kẹp."""
        self._turn_to_box(box_name)
        t_start = time.time()
        while (time.time() - t_start) < 6.5 and rclpy.ok():
            pose = self.box_poses.get(box_name)
            if pose is None or self.robot_pose is None:
                break
            rel = self._world_to_robot(pose.position.x, pose.position.y)
            if rel is None:
                break
            dx, dy = rel
            if dx < 0.08 or abs(math.atan2(dy, max(dx, 0.05))) > 0.35:
                self.pub_cmd_vel.publish(Twist())
                self._turn_to_box(box_name, timeout=3.5)
                continue
            err_x = dx - desired_dx
            err_y = dy
            if abs(err_x) <= 0.012 and abs(err_y) <= 0.012:
                self.pub_cmd_vel.publish(Twist())
                return True
            cmd = Twist()
            cmd.linear.x = clamp(err_x * 0.8, -0.06, 0.06)
            cmd.linear.y = clamp(err_y * 0.8, -0.06, 0.06)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.05)
        self.pub_cmd_vel.publish(Twist())
        return False

    def _retract_robot(self, distance: float = 0.22):
        """Lùi thẳng xe chậm theo -X_robot để kéo hộp ra khỏi hốc kệ trước khi thu tay."""
        if self.robot_pose is None:
            return
        sx, sy = self.robot_pose.position.x, self.robot_pose.position.y
        t_start = time.time()
        while (time.time() - t_start) < 5.0 and rclpy.ok():
            if self.robot_pose is None:
                break
            moved = math.hypot(self.robot_pose.position.x - sx, self.robot_pose.position.y - sy)
            if moved >= distance:
                break
            cmd = Twist()
            cmd.linear.x = -0.07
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

    def _drive_straight(self, distance_m: float, speed_mps: float = 0.08) -> bool:
        """Di chuyển xe tiến (+distance_m) hoặc lùi (-distance_m) chính xác theo vị trí Gazebo (ví dụ ±5 cm)."""
        if self.robot_pose is None or abs(distance_m) < 0.002:
            return True
        target_d = abs(float(distance_m))
        direction = 1.0 if distance_m >= 0.0 else -1.0
        sx, sy = self.robot_pose.position.x, self.robot_pose.position.y
        vx = clamp(abs(float(speed_mps)), 0.03, 0.14)
        timeout = max(2.0, target_d / vx + 2.5)
        t_start = time.time()
        while (time.time() - t_start) < timeout and rclpy.ok():
            if self._abort_flag.is_set():
                self.pub_cmd_vel.publish(Twist())
                return False
            if self.robot_pose is None:
                break
            moved = math.hypot(self.robot_pose.position.x - sx, self.robot_pose.position.y - sy)
            rem = target_d - moved
            if rem <= 0.003:
                break
            cmd = Twist()
            cmd.linear.x = direction * min(vx, max(0.035, rem * 1.4))
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.03)
        self.pub_cmd_vel.publish(Twist())
        time.sleep(0.15)
        return True

    def _align_to_shelf_target_pose(self, shelf_tid: int, timeout: float = 6.0) -> bool:
        """Căn chỉnh nhẹ thân xe về đúng target_pose (cách mặt tag kệ 0.340m, vuông góc mặt kệ) trước khi duỗi tay datn.ino."""
        if self.robot_pose is None or int(shelf_tid) not in self.tags_db:
            return False
        tnav = self.tags_db[int(shelf_tid)].get("target_pose") or {}
        if "x" not in tnav or "y" not in tnav:
            return False
        gx = float(tnav["x"])
        gy = float(tnav["y"])
        gyaw = float(tnav.get("yaw", 0.0))
        t0 = time.time()
        while (time.time() - t0) < timeout and rclpy.ok():
            if self._abort_flag.is_set():
                self.pub_cmd_vel.publish(Twist())
                return False
            rp = self.robot_pose
            if rp is None:
                break
            ryaw = quat_to_yaw(rp.orientation)
            dx_w = gx - rp.position.x
            dy_w = gy - rp.position.y
            c, s = math.cos(ryaw), math.sin(ryaw)
            ex = c * dx_w + s * dy_w
            ey = -s * dx_w + c * dy_w
            eyaw = math.atan2(math.sin(gyaw - ryaw), math.cos(gyaw - ryaw))
            if abs(ex) <= 0.012 and abs(ey) <= 0.012 and abs(eyaw) <= 0.035:
                break
            cmd = Twist()
            cmd.linear.x = clamp(ex * 0.9, -0.08, 0.08)
            cmd.linear.y = clamp(ey * 0.9, -0.08, 0.08)
            cmd.angular.z = clamp(eyaw * 1.1, -0.35, 0.35)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)
        self.pub_cmd_vel.publish(Twist())
        time.sleep(0.15)
        return True

    # ── CÁC HÀM ĐIỀU KHIỂN CÁNH TAY CHUẨN 1:1 VỚI CODE ARDUINO datn.ino ────────
    def _scara_home_locked(self, axis: str = "ALL") -> Tuple[bool, str]:
        """Homing chuẩn datn.ino: HOME_ORDER = {Z, X, Y} (hoặc từng trục X/Y/Z), mô phỏng đúng dây đai 34/62."""
        self._abort_flag.clear()
        self._allow_extended_drive = False
        self._scara_is_homing = True
        ax = str(axis or "ALL").upper()
        self._publish_status(f"HOMING:{ax}")
        try:
            grip_deg = float(self.grip_close_deg if self.attached_box is not None else self.grip_open_deg)
            order = ["Z", "X", "Y"] if ax == "ALL" else [ax]
            for step_ax in order:
                if self._abort_flag.is_set():
                    return False, "Đã dừng khẩn cấp khi HOME"
                cx, cy, cz, _ = self._get_current_ino_pose()
                if step_ax == "Z":
                    ok = self.move_to(self._ino_pose_to_urdf(cx, cy, 0.0, grip_deg), duration=0.65)
                elif step_ax == "X":
                    ok = self.move_to(self._ino_pose_to_urdf(self.thu_x_deg, cy, cz, grip_deg), duration=0.85)
                elif step_ax == "Y":
                    ok = self.move_to(self._ino_pose_to_urdf(cx, self.thu_y_deg, cz, grip_deg), duration=0.65)
                else:
                    return False, f"Trục không hợp lệ: {step_ax}"
                if not ok:
                    return False, f"Đã hủy HOME {step_ax}"
                self._scara_homed[step_ax.lower()] = True

            self._scara_active_tier = 0
            self._publish_status("HOMED" if self.attached_box is None else f"PICKED:{self.attached_box}")
            return True, (
                f"OK HOME {ax} theo datn.ino "
                f"(THU_X={self.thu_x_deg:.2f}°, THU_Y={self.thu_y_deg:.2f}°, Z=0.0mm)"
            )
        finally:
            self._scara_is_homing = False
            self._publish_scara_state()

    def _scara_retract_home_locked(self) -> Tuple[bool, str]:
        """Thu tay về HOME đúng thứ tự cuối chuỗi t1/t2 trong datn.ino: X -> Y -> Z (giữ nguyên kẹp)."""
        self._abort_flag.clear()
        self._allow_extended_drive = False
        self._scara_is_homing = True
        self._publish_status("HOMING:RETRACT")
        try:
            for step_ax, dur in (("X", 0.85), ("Y", 0.65), ("Z", 0.70)):
                if self._abort_flag.is_set():
                    return False, "Đã dừng khi thu tay về HOME"
                cx, cy, cz, _ = self._get_current_ino_pose()
                if step_ax == "X":
                    tgt = self._ino_pose_to_urdf(self.thu_x_deg, cy, cz, None)
                elif step_ax == "Y":
                    tgt = self._ino_pose_to_urdf(cx, self.thu_y_deg, cz, None)
                else:
                    tgt = self._ino_pose_to_urdf(cx, cy, 0.0, None)
                if not self.move_to(tgt, duration=dur):
                    return False, f"Đã hủy thu tay tại trục {step_ax}"
                self._scara_homed[step_ax.lower()] = True
            if self.attached_box is not None:
                self._sync_attached_box(force=True)
            self._publish_status("IDLE" if self.attached_box is None else f"PICKED:{self.attached_box}")
            return True, f"Đã thu tay về HOME (X→Y→Z: {self.thu_x_deg:.2f}°, {self.thu_y_deg:.2f}°, 0mm)"
        finally:
            self._scara_is_homing = False
            self._publish_scara_state()

    def _scara_extend_pick_locked(self, tier: int) -> Tuple[bool, str]:
        """Bước 1-2 của TANG1[] / TANG2[] trong datn.ino: Mở kẹp (70°), nâng Z (120mm | Z-MAX), duỗi X=108.39°, Y=53.13°."""
        self._abort_flag.clear()
        t = 2 if int(tier) == 2 else 1
        self._scara_is_picking = True
        self._scara_active_tier = t
        self._publish_status(f"EXTENDING:PICK_T{t}")
        try:
            z_tgt = self._ino_z_t2_mm() if t == 2 else self.z_t1_mm
            # Bước 1: Tại vị trí thu (THU_X, THU_Y), mở kẹp GRIP_OPEN (70°) & nâng Z lên Z_T1 / Z-MAX
            p1 = self._ino_pose_to_urdf(self.thu_x_deg, self.thu_y_deg, z_tgt, self.grip_open_deg)
            if not self.move_to(p1, duration=0.85 if t == 1 else 1.15):
                return False, f"Đã dừng khi nâng Z T{t}"
            time.sleep(0.15)
            # Bước 2: Duỗi X -> GAP_X (108.39°), Y -> GAP_Y (53.13°) ở đúng cao độ Z_T1 / Z-MAX
            p2 = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_tgt, self.grip_open_deg)
            if not self.move_to(p2, duration=1.05):
                return False, f"Đã dừng khi duỗi tay X/Y T{t}"
            self._allow_extended_drive = True
            self._publish_status(f"EXTENDED:PICK_T{t}")
            return True, (
                f"Đã duỗi tay lấy T{t} theo datn.ino "
                f"(X={self.gap_x_deg:.2f}°, Y={self.gap_y_deg:.2f}°, Z={z_tgt:.1f}mm, kẹp mở {self.grip_open_deg}°)"
            )
        finally:
            self._scara_is_picking = False
            self._publish_scara_state()

    def _scara_grip_locked(self, tier: int, require_box: bool = False) -> Tuple[bool, str]:
        """Bước 3-4 của TANG1[] / TANG2[] trong datn.ino: Đóng kẹp (160°) gắp hộp + nhấc +NHAC (8mm) nếu T1."""
        self._abort_flag.clear()
        t = 2 if int(tier) == 2 else 1
        self._scara_is_picking = True
        self._scara_active_tier = t
        self._publish_status(f"GRIPPING:T{t}")
        try:
            z_tgt = self._ino_z_t2_mm() if t == 2 else self.z_t1_mm
            # Bước 3: Đóng kẹp GRIP_CLOSE (160°) tại (GAP_X, GAP_Y, z_tgt)
            p_close = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_tgt, self.grip_close_deg)
            if not self.move_to(p_close, duration=0.65):
                return False, f"Đã dừng khi đóng kẹp T{t}"

            matched_box, err_xy = self._find_box_inside_gripper(tol_xy=0.085, tol_z=0.055)
            if require_box and self.box_poses and matched_box is None:
                p_open = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_tgt, self.grip_open_deg)
                self.move_to(p_open, duration=0.45)
                return False, f"Không chạm hộp nào trong má kẹp tại T{t} (gần nhất {err_xy*100:.1f}cm)"

            if matched_box is not None:
                self._min_hold_z = max(0.030, (SHELF_BOX_Z_T2 if t == 2 else SHELF_BOX_Z) + 0.002)
                self._last_sync_sig = None
                self.attached_box = matched_box
                self.last_picked_box = matched_box
                self._sync_attached_box(force=True)
                time.sleep(0.12)

            # Bước 4 (chỉ T1 theo TANG1[] trong datn.ino): Nhấc lên +NHAC (+8.0mm)
            if t == 1 and self.z_t1_lift_mm > 0.1:
                z_lift_mm = self.z_t1_mm + self.z_t1_lift_mm
                p_lift = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_lift_mm, self.grip_close_deg)
                if not self.move_to(p_lift, duration=0.55):
                    return False, "Đã dừng khi nhấc hộp T1"
                if matched_box is not None:
                    self._sync_attached_box(force=True)

            self._min_hold_z = 0.030
            self._allow_extended_drive = True
            self._publish_status(f"GRIPPED:{matched_box or f'T{t}'}")
            box_note = f" (đã kẹp {matched_box}, sai số {err_xy*1000:.1f}mm)" if matched_box else " (chạy không tải)"
            lift_note = f" + nhấc {self.z_t1_lift_mm:.0f}mm" if t == 1 else " (Z-MAX)"
            return True, f"Đã gắp T{t} theo datn.ino{lift_note}{box_note}"
        finally:
            self._scara_is_picking = False
            self._publish_scara_state()

    def _scara_extend_place_locked(self, tier: int) -> Tuple[bool, str]:
        """Duỗi tay ra vị trí đặt T1 (Z_T1 + NHAC = 128mm) hoặc T2 (Z-MAX) theo datn.ino, giữ chặt hộp."""
        self._abort_flag.clear()
        t = 2 if int(tier) == 2 else 1
        self._scara_is_picking = True
        self._scara_active_tier = t
        self._publish_status(f"EXTENDING:PLACE_T{t}")
        try:
            z_tgt = self._ino_z_t2_mm() if t == 2 else (self.z_t1_mm + self.z_t1_lift_mm)
            # Nâng Z lên cao độ đặt tại (THU_X, THU_Y), giữ nguyên trạng thái kẹp đang giữ vật
            p1 = self._ino_pose_to_urdf(self.thu_x_deg, self.thu_y_deg, z_tgt, None)
            if not self.move_to(p1, duration=0.85 if t == 1 else 1.15):
                return False, f"Đã dừng khi nâng Z đặt T{t}"
            time.sleep(0.15)
            # Duỗi X -> GAP_X (108.39°), Y -> GAP_Y (53.13°)
            p2 = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_tgt, None)
            if not self.move_to(p2, duration=1.05):
                return False, f"Đã dừng khi duỗi tay đặt T{t}"
            self._allow_extended_drive = True
            self._publish_status(f"EXTENDED:PLACE_T{t}")
            return True, (
                f"Đã duỗi tay đặt T{t} theo datn.ino "
                f"(X={self.gap_x_deg:.2f}°, Y={self.gap_y_deg:.2f}°, Z={z_tgt:.1f}mm)"
            )
        finally:
            self._scara_is_picking = False
            self._publish_scara_state()

    def _scara_release_locked(self, tier: int, dest_tag: Optional[int] = None) -> Tuple[bool, str]:
        """Hạ Z về Z_T1 (nếu T1), đặt hộp lên kệ đích & mở kẹp GRIP_OPEN (70°) theo datn.ino."""
        self._abort_flag.clear()
        t = 2 if int(tier) == 2 else 1
        self._scara_is_picking = True
        self._scara_active_tier = t
        self._publish_status(f"RELEASING:T{t}")
        try:
            z_drop_mm = self._ino_z_t2_mm() if t == 2 else self.z_t1_mm
            if t == 1:
                p_down = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_drop_mm, None)
                if not self.move_to(p_down, duration=0.50):
                    return False, "Đã dừng khi hạ hộp xuống mặt kệ T1"

            box_name = self.attached_box
            tid, _, _ = self._resolve_place_target(dest_tag, tier=t)
            eff_tier = 1 if (tid is not None and tid >= 12) else t
            rest_z_fb = SHELF_BOX_Z_T2 if eff_tier == 2 else SHELF_BOX_Z
            slot_x, slot_y, rest_z, slot_yaw = self._compute_shelf_slot_world_pose(
                tid, rest_z_fb, tier=eff_tier
            )

            # Ngắt giữ NGAY TRƯỚC khi mở kẹp để hộp nằm êm trên mặt kệ
            self.attached_box = None
            self._last_sync_sig = None
            self._min_hold_z = 0.030
            if box_name:
                self._send_box_pose(box_name, slot_x, slot_y, rest_z, slot_yaw, ref_frame="world", force=True)
                p_drop = Pose()
                p_drop.position.x = float(slot_x)
                p_drop.position.y = float(slot_y)
                p_drop.position.z = float(rest_z)
                p_drop.orientation.z = math.sin(slot_yaw * 0.5)
                p_drop.orientation.w = math.cos(slot_yaw * 0.5)
                self.box_poses[box_name] = p_drop
                self._update_box_manifest(box_name, tid, slot_x, slot_y, rest_z, slot_yaw, tier=eff_tier)

            p_open = self._ino_pose_to_urdf(self.gap_x_deg, self.gap_y_deg, z_drop_mm, self.grip_open_deg)
            if not self.move_to(p_open, duration=0.60):
                return False, f"Đã dừng khi mở kẹp thả T{t}"
            if box_name:
                self._send_box_pose(box_name, slot_x, slot_y, rest_z, slot_yaw, ref_frame="world", force=True)

            self._allow_extended_drive = True
            self._publish_status(f"RELEASED:{box_name or f'T{t}'}")
            return True, f"Đã mở kẹp thả vật tại T{eff_tier} (Tag #{tid}, Z={z_drop_mm:.1f}mm)"
        finally:
            self._scara_is_picking = False
            self._publish_scara_state()

    def _srv_scara_op(self, action: str, res: Trigger.Response) -> Trigger.Response:
        self._has_manual_arm_cmd = True
        with self.busy_lock:
            self.is_busy = True
            try:
                if action == "home":
                    ok, msg = self._scara_home_locked("ALL")
                elif action == "home_x":
                    ok, msg = self._scara_home_locked("X")
                elif action == "home_y":
                    ok, msg = self._scara_home_locked("Y")
                elif action == "home_z":
                    ok, msg = self._scara_home_locked("Z")
                elif action == "extend_pick_t1":
                    ok, msg = self._scara_extend_pick_locked(1)
                elif action == "extend_pick_t2":
                    ok, msg = self._scara_extend_pick_locked(2)
                elif action == "grip_t1":
                    ok, msg = self._scara_grip_locked(1, require_box=False)
                elif action == "grip_t2":
                    ok, msg = self._scara_grip_locked(2, require_box=False)
                elif action == "extend_place_t1":
                    ok, msg = self._scara_extend_place_locked(1)
                elif action == "extend_place_t2":
                    ok, msg = self._scara_extend_place_locked(2)
                elif action == "release_t1":
                    ok, msg = self._scara_release_locked(1)
                elif action == "release_t2":
                    ok, msg = self._scara_release_locked(2)
                elif action == "retract_home":
                    ok, msg = self._scara_retract_home_locked()
                elif action in ("pick_t1", "pick_t2"):
                    t = 2 if action.endswith("t2") else 1
                    ok, msg = self._scara_extend_pick_locked(t)
                    if ok:
                        time.sleep(0.5)
                        ok, msg = self._scara_grip_locked(t, require_box=False)
                    if ok:
                        ok, msg_r = self._scara_retract_home_locked()
                        msg = f"{msg} | {msg_r}"
                elif action in ("place_t1", "place_t2"):
                    t = 2 if action.endswith("t2") else 1
                    ok, msg = self._scara_extend_place_locked(t)
                    if ok:
                        time.sleep(0.35)
                        ok, msg = self._scara_release_locked(t)
                    if ok:
                        ok, msg_r = self._scara_retract_home_locked()
                        msg = f"{msg} | {msg_r}"
                elif action == "gripper_open":
                    with self.joint_lock:
                        j = list(self.cur_joints)
                    gl = self._ino_grip_to_rad(self.grip_open_deg)
                    j[3], j[4] = gl, -gl
                    self.move_to(j, duration=0.35)
                    ok, msg = True, f"OK MO ({self.grip_open_deg}°)"
                elif action == "gripper_close":
                    with self.joint_lock:
                        j = list(self.cur_joints)
                    gl = self._ino_grip_to_rad(self.grip_close_deg)
                    j[3], j[4] = gl, -gl
                    self.move_to(j, duration=0.35)
                    ok, msg = True, f"OK DONG ({self.grip_close_deg}°)"
                elif action == "enable":
                    self._scara_enabled = True
                    ok, msg = True, "OK EN (Gazebo SCARA)"
                elif action == "disable":
                    self._scara_enabled = False
                    ok, msg = True, "OK DIS (Gazebo SCARA)"
                else:
                    ok, msg = False, f"Hành động không hỗ trợ: {action}"
                res.success = bool(ok)
                res.message = str(msg)
                return res
            finally:
                self.is_busy = False
                self._publish_scara_state()

    def _srv_scara_stop(self, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._abort_flag.set()
        self._allow_extended_drive = False
        self.pub_cmd_vel.publish(Twist())
        self._publish_status("STOPPED")
        res.success = True
        res.message = "STOPPED (Đã dừng cánh tay mô phỏng SCARA)"
        return res

    def _srv_scara_get_limits(self, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ix, iy, iz, _ = self._get_current_ino_pose()
        z_t2 = self._ino_z_t2_mm()
        res.success = True
        res.message = (
            f"LIM X={1 if abs(ix - self.thu_x_deg) <= 1.5 else 0} "
            f"Y={1 if abs(iy - self.thu_y_deg) <= 1.5 else 0} "
            f"Z={1 if iz <= 1.5 else 0} "
            f"ZMAX={1 if abs(iz - z_t2) <= 2.0 else 0}"
        )
        return res

    def _srv_scara_get_position(self, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ix, iy, iz, ig = self._get_current_ino_pose()
        res.success = True
        res.message = f"POS X={ix:.2f} Y={iy:.2f} Z={iz:.2f} | GRIP={ig:.0f}"
        return res

    def cb_scara_raw_cmd(self, msg: String):
        """Nhận trực tiếp lệnh Serial kiểu datn.ino (t1, t2, h, hx, hy, hz, x108.39 y53.13 z120, go, gc, g130, !)."""
        raw = str(msg.data or "").strip()
        if not raw:
            return
        self._has_manual_arm_cmd = True
        low = raw.lower()
        if low == "!":
            self._abort_flag.set()
            self.pub_cmd_vel.publish(Twist())
            self._publish_status("STOPPED")
            return
        if low == "h":
            self._run_async(self._scara_home_locked, "ALL")
            return
        if low in ("hx", "hy", "hz"):
            self._run_async(self._scara_home_locked, low[1].upper())
            return
        if low in ("t1", "t2"):
            t = 2 if low == "t2" else 1
            def _run_t():
                ok, _ = self._scara_extend_pick_locked(t)
                if ok:
                    time.sleep(0.5)
                    ok, _ = self._scara_grip_locked(t, require_box=False)
                if ok:
                    self._scara_retract_home_locked()
            self._run_async(_run_t)
            return
        if low == "go":
            self._run_async(lambda: self.move_to(self._ino_pose_to_urdf(*self._get_current_ino_pose()[:3], self.grip_open_deg), 0.35))
            return
        if low == "gc":
            self._run_async(lambda: self.move_to(self._ino_pose_to_urdf(*self._get_current_ino_pose()[:3], self.grip_close_deg), 0.35))
            return
        if low.startswith("g") and len(low) > 1:
            try:
                g_deg = float(low[1:])
                self._run_async(lambda: self.move_to(self._ino_pose_to_urdf(*self._get_current_ino_pose()[:3], g_deg), 0.35))
                return
            except ValueError:
                pass
        # Lệnh tọa độ khớp tuyệt đối kiểu Arduino: x108.39 y53.13 z120
        tokens = low.split()
        cur_x, cur_y, cur_z, _ = self._get_current_ino_pose()
        tx, ty, tz = cur_x, cur_y, cur_z
        matched = False
        for tok in tokens:
            if len(tok) >= 2 and tok[0] in ("x", "y", "z"):
                try:
                    val = float(tok[1:])
                    if tok[0] == "x":
                        tx = val
                    elif tok[0] == "y":
                        ty = val
                    elif tok[0] == "z":
                        tz = val
                    matched = True
                except ValueError:
                    pass
        if matched:
            def _mv():
                self._abort_flag.clear()
                self.move_to(self._ino_pose_to_urdf(tx, ty, tz, None), duration=0.95)
            self._run_async(_mv)

    def do_pick(self, box_id: Optional[int] = None, tier: int = 1):
        """Gắp hàng theo ĐÚNG tọa độ cánh tay datn.ino & quy trình 7 bước:
        Căn vị trí kệ -> Duỗi tay ra (T1/T2) -> Xe tiến vào 5cm -> Gắp vật -> Xe lùi lại 5cm -> Thu tay về HOME (X→Y→Z).
        """
        if self.attached_box:
            self.get_logger().warn(f"Tay đang giữ hộp {self.attached_box}, hãy thả trước khi gắp hộp mới.")
            return
        self._abort_flag.clear()

        shelf_tid = self._resolve_target_shelf_tag(box_id)
        if shelf_tid is None:
            self.get_logger().warn("[PICK-INO] Không xác định được kệ nào trong tầm gắp gần xe!")
            self._publish_status(f"EMPTY:{box_id if box_id is not None else 'NO_SHELF_TAG'}")
            return

        eff_tier = 2 if (int(tier or 1) == 2 and int(shelf_tid) < 12) else 1
        self.get_logger().info(
            f"[PICK-INO] Bắt đầu lấy hàng tại Ô Tag #{shelf_tid} (Tầng {eff_tier}) theo datn.ino "
            f"(GAP_X={self.gap_x_deg:.2f}°, GAP_Y={self.gap_y_deg:.2f}°, "
            f"Z={'Z-MAX' if eff_tier == 2 else f'{self.z_t1_mm:.1f}mm'})..."
        )
        self._publish_status(f"PICKING:SLOT_{shelf_tid}_T{eff_tier}")

        # 1. Căn thân xe thẳng vào target_pose của kệ (cách mặt tag 0.340m)
        self._align_to_shelf_target_pose(shelf_tid, timeout=5.5)
        if self._abort_flag.is_set():
            return

        # 2. Duỗi tay ra đúng tọa độ datn.ino (mở kẹp sẵn, nâng Z lên Z_T1 hoặc Z-MAX, X=108.39°, Y=53.13°)
        ok_ext, msg_ext = self._scara_extend_pick_locked(eff_tier)
        if not ok_ext or self._abort_flag.is_set():
            self.get_logger().warn(f"[PICK-INO] {msg_ext}")
            return

        # 3. Xe tiến vào 5cm để đưa hộp lọt chính giữa 2 má kẹp
        self.get_logger().info(f"[PICK-INO] Xe tiến vào {self._approach_dist_m*100:.1f}cm...")
        if not self._drive_straight(+self._approach_dist_m, speed_mps=0.07):
            return

        # 4. Đóng kẹp (160°) gắp vật (+ nhấc 8mm nếu T1)
        ok_grip, msg_grip = self._scara_grip_locked(eff_tier, require_box=True)
        if not ok_grip:
            self.get_logger().warn(f"[PICK-INO] {msg_grip}")
            self._drive_straight(-self._approach_dist_m, speed_mps=0.07)
            self._scara_retract_home_locked()
            self._publish_status(f"EMPTY:MISS_SLOT_{shelf_tid}_T{eff_tier}")
            return

        # 5. Xe lùi lại 5cm rút hộp khỏi mặt kệ
        self.get_logger().info(f"[PICK-INO] Xe lùi lại {self._approach_dist_m*100:.1f}cm...")
        if not self._drive_straight(-self._approach_dist_m, speed_mps=0.07):
            return

        # 6. Thu tay về HOME theo đúng thứ tự datn.ino (X -> Y -> Z, giữ chặt hộp!)
        self._scara_retract_home_locked()
        picked_tag = self.attached_box or f"SLOT_{shelf_tid}"
        self._publish_status(f"PICKED:{picked_tag}")
        self.get_logger().info(
            f"[PICK-INO] Hoàn tất gắp {picked_tag} tại Ô Tag #{shelf_tid} (Tầng {eff_tier}) theo datn.ino và thu tay về HOME!"
        )

    def _is_tag_occupied(self, tag_id: int, radius: float = 0.14, tier: int = 1) -> bool:
        """Kiểm tra tại vị trí (tag_id, tier) đã có hộp hàng khác nằm sẵn hay chưa để chống đặt đè."""
        info = self.tags_db.get(int(tag_id))
        if not info:
            return False
        tp = info.get("tag_pose", {})
        if "x" not in tp or "y" not in tp:
            return False
        tx, ty = float(tp["x"]), float(tp["y"])
        tid_i = int(tag_id)
        eff_tier = 2 if (int(tier or 1) == 2 and tid_i < 12) else 1
        expected_z = 0.125 if tid_i >= 12 else (0.225 if eff_tier == 2 else 0.125)
        for name, pose in self.box_poses.items():
            if name == self.attached_box:
                continue
            if pose.position.x < -2.0 or pose.position.x > 7.5 or abs(pose.position.y) > 3.5 or pose.position.z < 0.02:
                continue
            if abs(pose.position.z - expected_z) > 0.055:
                continue
            if math.hypot(pose.position.x - tx, pose.position.y - ty) < radius:
                return True
        return False

    def _resolve_place_target(
        self, dest_tag: Optional[int], tier: int = 1
    ) -> Tuple[Optional[int], Optional[float], Optional[float]]:
        rack_clusters = (
            [0, 1],
            [3, 4],
            [12],
            [15],
        )
        if dest_tag is not None and int(dest_tag) in self.tags_db and int(dest_tag) not in (21, 45):
            tid = int(dest_tag)
            if not self._is_tag_occupied(tid, tier=tier):
                tp = self.tags_db[tid].get("tag_pose", {})
                if "x" in tp and "y" in tp:
                    return tid, float(tp["x"]), float(tp["y"])
            # Nếu ô đích đã có hàng, tự tìm ô trống lân cận trên cùng kệ & cùng tầng để tránh đặt chồng
            cluster = next((c for c in rack_clusters if tid in c), [tid])
            for cand_tid in cluster:
                if cand_tid == tid or cand_tid not in self.tags_db:
                    continue
                if self._is_tag_occupied(cand_tid, tier=tier):
                    continue
                ctp = self.tags_db[cand_tid].get("tag_pose", {})
                if "x" in ctp and "y" in ctp:
                    self.get_logger().warn(
                        f"[PLACE] Ô Tag #{tid} Tầng {tier} đã có hộp hàng -> tự chuyển sang ô trống Tag #{cand_tid}!"
                    )
                    return int(cand_tid), float(ctp["x"]), float(ctp["y"])
            tp = self.tags_db[tid].get("tag_pose", {})
            if "x" in tp and "y" in tp:
                return tid, float(tp["x"]), float(tp["y"])
        if self.robot_pose is None or not self.tags_db:
            return None, None, None
        best = (None, None, None, 0.95)
        for tid, info in self.tags_db.items():
            if tid in (21, 45) or self._is_tag_occupied(tid, tier=tier):
                continue
            tp = info.get("tag_pose", {})
            if "x" not in tp or "y" not in tp:
                continue
            tx, ty = float(tp["x"]), float(tp["y"])
            d = math.hypot(tx - self.robot_pose.position.x, ty - self.robot_pose.position.y)
            if d < best[3]:
                best = (tid, tx, ty, d)
        return best[0], best[1], best[2]

    def _compute_shelf_slot_world_pose(
        self, tid: Optional[int], z_fallback: float, tier: int = 1
    ) -> Tuple[float, float, float, float]:
        """Tính tọa độ đặt hộp chuẩn xác tại tâm ô kệ/khay đích trong hệ 'world' theo đúng tầng."""
        if tid is not None and int(tid) in self.tags_db:
            tid_i = int(tid)
            eff_tier = 2 if (int(tier or 1) == 2 and tid_i < 12) else 1
            info = self.tags_db[tid_i]
            tp = info.get("tag_pose", {})
            t_nav = info.get("target_pose", {})
            if "x" in tp and "y" in tp:
                tx = float(tp["x"])
                ty = float(tp["y"])
                slot_yaw = float(t_nav.get("yaw", 0.0))
                depth_in = 0.0473
                slot_x = round(tx + depth_in * math.cos(slot_yaw), 4)
                slot_y = round(ty + depth_in * math.sin(slot_yaw), 4)
                rest_z = 0.125 if tid_i >= 12 else (0.225 if eff_tier == 2 else 0.125)
                return (slot_x, slot_y, rest_z, round(slot_yaw, 4))
        gp = self._get_world_grasp_pose()
        if gp is not None:
            return (round(gp[0], 4), round(gp[1], 4), round(float(z_fallback), 4), round(gp[3], 4))
        if self.robot_pose is not None:
            ryaw = quat_to_yaw(self.robot_pose.orientation)
            return (
                round(self.robot_pose.position.x + 0.35 * math.cos(ryaw), 4),
                round(self.robot_pose.position.y + 0.35 * math.sin(ryaw), 4),
                round(float(z_fallback), 4),
                round(ryaw, 4),
            )
        return (0.0, 0.0, round(float(z_fallback), 4), 0.0)

    def _update_box_manifest(
        self,
        box_name: str,
        tid: Optional[int],
        sx: float,
        sy: float,
        sz: float,
        syaw: float,
        tier: int = 1,
    ):
        """Cập nhật vị trí mới, tầng và shelf_tag_id của hộp vừa đặt vào box_locations.yaml."""
        if not box_name or not str(box_name).startswith("box_id"):
            return
        try:
            box_id = int(str(box_name).replace("box_id", ""))
        except ValueError:
            return
        is_room = getattr(self, "active_map_key", "lab") == "room"
        fname = "box_locations_map_phong_rieng.yaml" if is_room else "box_locations.yaml"
        manifest_paths = [
            f"{_WS_ROOT}/src/reald_robotics_sim/config/{fname}",
            f"{_WS_ROOT}/src/reald_robotics_real/config/{fname}",
            f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/{fname}",
        ]
        if not is_room:
            manifest_paths.append(os.path.expanduser("~/RB_warehouse_ws/src/reald_robotics/config/box_locations.yaml"))
        rack_label = ""
        col_label = ""
        if tid is not None and int(tid) in self.tags_db:
            tinfo = self.tags_db[int(tid)]
            rack_label = str(tinfo.get("group", "") or "")
            raw_name = str(tinfo.get("name", "") or "")
            col_label = raw_name.split(" - ")[-1].strip() if " - " in raw_name else raw_name

        with self._manifest_lock:
            seen_real = set()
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
                    entry = boxes.get(box_id)
                    if not isinstance(entry, dict):
                        entry = {"model_name": box_name, "aruco_id": box_id}
                    if tid is not None:
                        entry["shelf_tag_id"] = int(tid)
                        if int(tid) >= 12:
                            entry["tier"] = "tray"
                        elif int(tier or 1) == 2 or float(sz) >= 0.185:
                            entry["tier"] = "t2"
                        else:
                            entry["tier"] = "t1"
                        if rack_label:
                            entry["rack"] = rack_label
                        if col_label:
                            entry["col_name"] = col_label
                    entry["pose"] = {
                        "x": round(float(sx), 4),
                        "y": round(float(sy), 4),
                        "z": round(float(sz), 4),
                        "yaw": round(float(syaw), 4),
                    }
                    boxes[box_id] = entry
                    data["boxes"] = boxes
                    with open(rp, "w", encoding="utf-8") as f:
                        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
                except Exception as exc:
                    self.get_logger().warn(f"[MANIFEST] Không thể cập nhật {rp}: {exc}")

    def do_place(self, dest_tag: Optional[int] = None, tier: int = 1):
        """Đặt/trả hàng theo ĐÚNG tọa độ cánh tay datn.ino & quy trình an toàn chống chạm kệ:
        Căn vị trí kệ đích -> Lùi ra 10cm -> Duỗi tay (giữ vật) -> Tiến lên 20cm -> Thả vật -> Lùi thoát 15cm -> Thu tay về HOME (X→Y→Z).
        """
        self._abort_flag.clear()
        box_name = self.attached_box
        if box_name is None and self.last_picked_box and self.robot_pose is not None:
            bp = self.box_poses.get(self.last_picked_box)
            if bp is not None and math.hypot(
                bp.position.x - self.robot_pose.position.x,
                bp.position.y - self.robot_pose.position.y,
            ) < 0.55:
                box_name = self.last_picked_box
                self.attached_box = box_name

        eff_tier = 2 if (int(tier or 1) == 2 and (dest_tag is None or int(dest_tag) < 12)) else 1
        tid, tx, ty = self._resolve_place_target(dest_tag, tier=eff_tier)
        if tid is not None and tid >= 12:
            eff_tier = 1

        self.get_logger().info(
            f"[PLACE-INO] Bắt đầu trả hàng ({box_name or 'MANUAL'}) tại Ô Tag #{tid} (Tầng {eff_tier}): "
            f"Lùi {self._place_pre_retreat_m*100:.0f}cm -> Duỗi tay -> Tiến {self._place_advance_m*100:.0f}cm -> Thả..."
        )
        self._publish_status(f"PLACING:{box_name or 'MANUAL'}")

        # 1. Căn thân xe thẳng vào target_pose của kệ đích
        if tid is not None:
            self._align_to_shelf_target_pose(tid, timeout=5.5)
        if self._abort_flag.is_set():
            return

        # 2. Lùi ra 10cm trước khi vung tay (tạo khoảng trống phía trước kệ chống va đập)
        self.get_logger().info(f"[PLACE-INO] Xe lùi ra {self._place_pre_retreat_m*100:.0f}cm trước khi duỗi cánh tay...")
        if not self._drive_straight(-self._place_pre_retreat_m, speed_mps=0.08):
            return

        # 3. Duỗi tay ra đúng tọa độ datn.ino (giữ chặt hộp)
        ok_ext, msg_ext = self._scara_extend_place_locked(eff_tier)
        if not ok_ext or self._abort_flag.is_set():
            self.get_logger().warn(f"[PLACE-INO] {msg_ext}")
            return

        # 4. Xe tiến lên 20cm đưa hộp vào đúng vị trí đặt trên kệ
        self.get_logger().info(f"[PLACE-INO] Xe tiến lên {self._place_advance_m*100:.0f}cm đưa hàng vào kệ...")
        if not self._drive_straight(+self._place_advance_m, speed_mps=0.08):
            return

        # 5. Thả vật (hạ Z_T1 nếu T1, đặt hộp lên kệ, mở kẹp 70°)
        ok_rel, msg_rel = self._scara_release_locked(eff_tier, dest_tag=tid)
        if not ok_rel:
            self.get_logger().warn(f"[PLACE-INO] {msg_rel}")

        # 6. Xe lùi thoát 15cm rút kẹp ra khỏi hộp & mép kệ
        self.get_logger().info(f"[PLACE-INO] Xe lùi lại {self._place_post_retreat_m*100:.0f}cm thoát khỏi kệ...")
        self._drive_straight(-self._place_post_retreat_m, speed_mps=0.08)

        # 7. Thu tay về HOME theo đúng thứ tự datn.ino (X -> Y -> Z)
        self._scara_retract_home_locked()
        self._publish_status(f"PLACED:{box_name or 'MANUAL'}")
        self.get_logger().info(
            f"[PLACE-INO] Hoàn tất trả hàng ({box_name or 'MANUAL'}) tại Ô Tag #{tid} (Tầng {eff_tier}) và thu tay về HOME."
        )

    def _arm_needs_home(self, tol: float = 0.04) -> bool:
        with self.joint_lock:
            cur = list(self.cur_joints)
            has_real = (time.time() - self.last_joint_state_time) < 1.0
            real = list(self.real_joints)
        # Kiểm tra 3 trục SCARA (Z, X, Y) so với HOME datn.ino (THU_X=0, THU_Y=0, Z=0), bỏ qua kẹp mở/đóng
        if (
            abs(cur[0] - HOME_JOINTS[0]) > tol
            or abs(cur[1] - HOME_JOINTS[1]) > 0.12
            or abs(cur[2] - HOME_JOINTS[2]) > 0.12
        ):
            return True
        if has_real and (
            abs(real[0] - HOME_JOINTS[0]) > tol * 2.0
            or abs(real[1] - HOME_JOINTS[1]) > 0.12
            or abs(real[2] - HOME_JOINTS[2]) > 0.12
        ):
            return True
        return False

    def _enforce_travel_arm_pose(self, source: str):
        if self.is_busy:
            return
        # Cho phép xe tiến/lùi ±5cm khi tay đang duỗi theo chuỗi 7 bước từ Web/CLI
        if self._allow_extended_drive and source == "CMD_VEL":
            return
        if not self._arm_needs_home():
            return
        now = time.time()
        if now - self._last_travel_check < 0.3:
            return
        self._last_travel_check = now
        self.get_logger().info(
            f"[AN TOÀN DI CHUYỂN - {source}] Phát hiện robot di chuyển! Đưa cánh tay về vị trí HOME (datn.ino) ngay lập tức."
        )
        self._run_async(self.do_home)

    def _cb_nav_plan(self, msg: Path):
        if not msg.poses:
            return
        self._enforce_travel_arm_pose("PLAN")

    def cb_cmd_vel(self, msg: Twist):
        if (
            abs(float(msg.linear.x)) <= 0.005
            and abs(float(msg.linear.y)) <= 0.005
            and abs(float(msg.angular.z)) <= 0.005
        ):
            return
        self._enforce_travel_arm_pose("CMD_VEL")

    def do_home(self):
        self._scara_retract_home_locked()

    def cb_pick_id(self, msg: Int32):
        self._has_manual_arm_cmd = True
        self._run_async(self.do_pick, int(msg.data))

    def cb_place_bool(self, msg: Bool):
        if msg.data:
            self._has_manual_arm_cmd = True
            self._run_async(self.do_place, None)

    @staticmethod
    def _parse_id_and_tier(rest: str) -> Tuple[Optional[int], int]:
        parts = [p.strip() for p in str(rest).split(":") if p.strip() != ""]
        if not parts:
            return None, 1
        try:
            first_id = int(parts[0])
        except ValueError:
            first_id = None
        tier_val = 1
        if len(parts) >= 2:
            try:
                tier_val = 2 if int(parts[1]) == 2 else 1
            except ValueError:
                tier_val = 2 if parts[1].lower() in ("t2", "tier2") else 1
        return first_id, tier_val

    def cb_command(self, msg: String):
        cmd = msg.data.strip()
        if not cmd:
            return
        self._has_manual_arm_cmd = True
        low = cmd.lower()
        if low in ("!", "stop"):
            self._abort_flag.set()
            self._allow_extended_drive = False
            self.pub_cmd_vel.publish(Twist())
            self._publish_status("STOPPED")
        elif low == "pick":
            self._run_async(self.do_pick, None, 1)
        elif low in ("t1", "pick_t1"):
            def _pt1():
                ok, _ = self._scara_extend_pick_locked(1)
                if ok:
                    time.sleep(0.5)
                    ok, _ = self._scara_grip_locked(1, require_box=False)
                if ok:
                    self._scara_retract_home_locked()
            self._run_async(_pt1)
        elif low in ("t2", "pick_t2"):
            def _pt2():
                ok, _ = self._scara_extend_pick_locked(2)
                if ok:
                    time.sleep(0.5)
                    ok, _ = self._scara_grip_locked(2, require_box=False)
                if ok:
                    self._scara_retract_home_locked()
            self._run_async(_pt2)
        elif low in ("place_t1", "place_t2"):
            t = 2 if low.endswith("t2") else 1
            def _plt():
                ok, _ = self._scara_extend_place_locked(t)
                if ok:
                    time.sleep(0.35)
                    ok, _ = self._scara_release_locked(t)
                if ok:
                    self._scara_retract_home_locked()
            self._run_async(_plt)
        elif low == "extend_pick_t1":
            self._run_async(self._scara_extend_pick_locked, 1)
        elif low == "extend_pick_t2":
            self._run_async(self._scara_extend_pick_locked, 2)
        elif low == "grip_t1":
            self._run_async(self._scara_grip_locked, 1, False)
        elif low == "grip_t2":
            self._run_async(self._scara_grip_locked, 2, False)
        elif low == "extend_place_t1":
            self._run_async(self._scara_extend_place_locked, 1)
        elif low == "extend_place_t2":
            self._run_async(self._scara_extend_place_locked, 2)
        elif low == "release_t1":
            self._run_async(self._scara_release_locked, 1)
        elif low == "release_t2":
            self._run_async(self._scara_release_locked, 2)
        elif low == "retract_home":
            self._run_async(self._scara_retract_home_locked)
        elif low.startswith("pick_slot:"):
            stid, tier_val = self._parse_id_and_tier(low.split(":", 1)[1])
            self._run_async(self.do_pick, stid, tier_val)
        elif low.startswith("pick:"):
            bid, tier_val = self._parse_id_and_tier(low.split(":", 1)[1])
            self._run_async(self.do_pick, bid, tier_val)
        elif low == "place":
            self._run_async(self.do_place, None, 1)
        elif low.startswith("place:"):
            tid, tier_val = self._parse_id_and_tier(low.split(":", 1)[1])
            self._run_async(self.do_place, tid, tier_val)
        elif low in ("home", "h"):
            self._run_async(self._scara_home_locked, "ALL")
        elif low in ("hx", "hy", "hz"):
            self._run_async(self._scara_home_locked, low[1].upper())
        elif low == "carry":
            with self.joint_lock:
                gl, gr = self.cur_joints[3], self.cur_joints[4]
            self._run_async(self.move_to, [CARRY_ELEV, 0.0, 0.0, gl, gr], 0.7)
        elif low in ("open", "go"):
            with self.joint_lock:
                j = list(self.cur_joints)
            j[3], j[4] = GRIP_OPEN_ANGLE, -GRIP_OPEN_ANGLE
            self._publish_joints(j)
            self._publish_scara_state()
        elif low in ("close", "gc"):
            with self.joint_lock:
                j = list(self.cur_joints)
            j[3], j[4] = GRIP_HOLD_ANGLE, -GRIP_HOLD_ANGLE
            self._publish_joints(j)
            self._publish_scara_state()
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
