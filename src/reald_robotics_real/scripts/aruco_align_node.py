#!/usr/bin/env python3
"""aruco_align_node.py – Căn chỉnh robot thật ĐỨNG THẲNG, CHÍNH GIỮA TÂM & SONG SONG
mặt kệ theo mã ArUco (DiffDrive thuần vx + wz, tối ưu cho camera Pi 4 8 fps qua WiFi).

Cơ chế chống nhòe & căn chính xác để cánh tay SCARA gắp chuẩn:
  1. Khóa chặt ĐÚNG 1 MÃ (locked_tag_id): ưu tiên target_tag_id hoặc mã gần tâm nhất.
  2. Chống rớt khung hình WiFi (WAIT_FRAME): khi mất frame < 0.95s -> DỪNG HẲN (0, 0) chờ camera
     chụp khung hình sắc nét trở lại thay vì quay mù gây lệch vị trí!
  3. Khóa cứng khi đã ALIGNED: khi đã chốt đứng thẳng & song song -> tuyệt đối KHÔNG tự lùi hay
     xoay lại nếu camera rớt frame WiFi hoặc cánh tay che mã; chỉ căn lại khi có ảnh rõ liên tục > 0.5s
     báo xe bị xê dịch thực sự.
  4. Xoay nhích từng nhịp (Pulse-and-See) cho CENTERING / EDGE_GUARD / REACQUIRING:
     xoay nhịp ngắn 0.09–0.22s rồi dừng 0.26s cho camera 8 fps chụp rõ nét -> không nhòe mã, không quay lố!
  5. Căn vuông góc 3 pha khép kín theo IMU/Encoder (/odom) có bù khoảng cách camera (14.1cm):
     MEASURE_YAW (dừng 0.35s lấy trung vị) -> SQUARE_TURN_OUT -> SQUARE_BACKUP (lùi thẳng wz=0) -> SQUARE_TURN_BACK -> APPROACHING!
"""

import json
import math
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, Int32, String


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(v)))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def median_val(vals: List[float]) -> float:
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return 0.0
    if n % 2 == 1:
        return s[n // 2]
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


class ArucoAlignNode(Node):
    def __init__(self):
        super().__init__("aruco_align_node")

        self.declare_parameter("enabled", False)                # Mặc định STANDBY khi mới vào; chỉ bật qua /aruco_align/enable khi vào kệ gắp/đặt!
        self.declare_parameter("target_tag_id", -1)             # -1 = tự khóa 1 mã gần tâm nhất
        self.declare_parameter("target_distance", 0.20)         # Khoảng cách dừng trước mặt mã (m, mặc định 20cm an toàn không cắt mép trên)
        self.declare_parameter("target_x_offset", 0.025)        # Bù lệch ngang cố định camera <-> kẹp SCARA (+0.025m = đẩy hộp sang TRÁI 2.5cm vào chính giữa!)
        self.declare_parameter("dist_tolerance", 0.015)         # ±1.5 cm (vừa gọn 1 nhịp không lui đi lui lại, an toàn tuyệt đối cho ngón kẹp 8.6cm)
        self.declare_parameter("lateral_tolerance", 0.015)      # ±1.5 cm chính giữa tâm mã (mỏ kẹp mở ~9cm cho hộp 5cm -> dư ±2cm mỗi bên)
        self.declare_parameter("yaw_tolerance_deg", 5.0)        # ±5.0° (đảm bảo xe đứng THẲNG VUÔNG GÓC với mặt kệ; lệch >5° lùi đúng 1 lần căn thẳng!)
        self.declare_parameter("use_strafe", False)             # TẮT đi ngang (vy=0) tránh trượt bánh lệch map AMCL -> ĐI CUA MƯỢT (vx + wz)!
        self.declare_parameter("strafe_cmd_vy", 0.35)           # Chỉ dùng nếu bật thủ công use_strafe:=true
        self.declare_parameter("align_parallel", True)
        self.declare_parameter("max_parallel_retries", 1)       # Tối đa 1 lần căn vuông góc nếu chéo rất nặng (>14°)
        self.declare_parameter("camera_forward_offset", 0.141)  # URDF: 0.120 + 0.021 m
        self.declare_parameter("cancel_nav2_on_detect", True)
        self.declare_parameter("one_shot", False)
        self.declare_parameter("max_linear_speed", 0.16)
        self.declare_parameter("min_linear_speed", 0.075)       # Khớp sàn êm 0.06 m/s của ESP32 (hết vọt lố qua cửa sổ dừng!)
        self.declare_parameter("max_angular_speed", 1.10)
        self.declare_parameter("min_angular_speed", 0.90)       # Đủ lực phá ma sát tĩnh L298N trên nền gạch (tránh kẹt đứng im 35s ở 0.60!)
        self.declare_parameter("lock_confirm_sec", 0.10)        # Khóa tức thì sau 0.10s (1-2 frame) để cua vào luôn!
        self.declare_parameter("frame_stale_sec", 0.28)         # >0.28s chưa có frame mới -> dừng chờ nét (WAIT_FRAME)
        self.declare_parameter("lost_trigger_sec", 0.95)        # >0.95s đứng yên vẫn không thấy -> mới REACQUIRING
        self.declare_parameter("reacquire_timeout_sec", 4.5)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.target_tag_id = int(self.get_parameter("target_tag_id").value)
        self.target_distance = float(self.get_parameter("target_distance").value)
        self.target_x_offset = float(self.get_parameter("target_x_offset").value)
        self.dist_tol = float(self.get_parameter("dist_tolerance").value)
        self.lat_tol = float(self.get_parameter("lateral_tolerance").value)
        self.yaw_tol_deg = float(self.get_parameter("yaw_tolerance_deg").value)
        self.use_strafe = bool(self.get_parameter("use_strafe").value)
        self.strafe_cmd_vy = float(self.get_parameter("strafe_cmd_vy").value)
        self.align_parallel = bool(self.get_parameter("align_parallel").value)
        self.max_parallel_retries = int(self.get_parameter("max_parallel_retries").value)
        self.camera_forward_offset = float(self.get_parameter("camera_forward_offset").value)
        self.cancel_nav2_on_detect = bool(self.get_parameter("cancel_nav2_on_detect").value)
        self.one_shot = bool(self.get_parameter("one_shot").value)
        self.max_vx = float(self.get_parameter("max_linear_speed").value)
        self.min_vx = float(self.get_parameter("min_linear_speed").value)
        self.max_wz = float(self.get_parameter("max_angular_speed").value)
        self.min_wz = float(self.get_parameter("min_angular_speed").value)
        self.lock_confirm_sec = float(self.get_parameter("lock_confirm_sec").value)
        self.frame_stale_sec = float(self.get_parameter("frame_stale_sec").value)
        self.lost_trigger_sec = float(self.get_parameter("lost_trigger_sec").value)
        self.reacquire_timeout_sec = float(self.get_parameter("reacquire_timeout_sec").value)

        # Trạng thái khóa 1 mã duy nhất (bắt đầu ở DISABLED khi enabled=False để không tự bắt mã lúc mới khởi chạy)
        self.state = "IDLE" if self.enabled else "DISABLED"
        self.active_tag: Optional[dict] = None
        self.locked_tag_id: Optional[int] = None
        self.last_tag_mono = 0.0
        self.first_seen_mono = 0.0
        self.locked = False
        self.aligned_tag_id: Optional[int] = None
        self._aligned_drift_since = 0.0
        self.parallel_retries = 0
        self._fine_center_attempts = 0
        self._fine_total_attempts = 0
        self._fine_reset_count = 0
        self._did_single_backup = False
        self._shelf_parallel_odom_yaw: Optional[float] = None
        self._shelf_parallel_mono = 0.0
        self.sending_cmd = False

        # Phản hồi Odometry (IMU MPU6050 + Encoder từ ESP32)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_valid = False
        self.last_odom_mono = 0.0

        # Đo trung vị góc yaw lúc đứng yên (MEASURE_YAW)
        self._measure_start_mono = 0.0
        self._measure_samples: List[Tuple[float, float, float]] = []
        self._measure_cooldown_until = 0.0

        # Nhịp xoay/đi ngang/lùi ngắn chống nhòe (Pulse-and-See) + tự tăng lực vượt ma sát tĩnh L298N
        self._pulse_end_mono = 0.0
        self._pulse_cmd = (0.0, 0.0, 0.0)  # (vx, vy, wz)
        self._pulse_state = ""
        self._pulse_target_dtheta = 0.0
        self._pulse_start_yaw = 0.0
        self._pulse_target_dist = 0.0
        self._pulse_start_xy = (0.0, 0.0)
        self._pulse_start_tx = 0.0
        self._pulse_strafe_start_tx = 0.0
        self._stiction_boost = 1.0
        self._last_motion_check_mono = 0.0
        self._last_motion_pose = (0.0, 0.0, 0.0, 0.0, 0.0)  # (tx, tz, odom_yaw, odom_x, odom_y)

        # Trạng thái 3 pha căn vuông góc (SQUARE_TURN_OUT -> SQUARE_BACKUP -> SQUARE_TURN_BACK)
        self._sq_phase = ""
        self._sq_next_phase = ""
        self._sq_phase_start = 0.0
        self._sq_start_yaw = 0.0
        self._sq_start_xy = (0.0, 0.0)
        self._sq_dtheta1 = 0.0
        self._sq_d_back = 0.0
        self._sq_dtheta2 = 0.0
        self._sq_final_yaw = 0.0
        self._sq_fresh_after_mono = 0.0

        # Bộ nhớ vị trí cuối cùng để quay tìm lại theo từng nhịp + tự tìm mã mục tiêu (SEARCHING)
        self.last_tx = 0.0
        self.last_tz = 0.25
        self.last_cx_norm = 0.0
        self.last_near_edge = False
        self.last_cmd_wz = 0.0
        self.reacquire_start_mono = 0.0
        self.reacquire_dir = 0.0
        self._enabled_since_mono = time.monotonic()
        self._search_start_mono = 0.0
        self._search_origin_yaw = 0.0
        self._search_origin_xy = (0.0, 0.0)
        self._search_phase = ""
        self._search_phase_start = 0.0
        self._search_backed_up = False
        self._search_cycles = 0
        # Lưu vết các mã vừa thấy kể cả lúc Nav2 đang tiếp cận: tag_id -> (timestamp, x_m, z_m)
        self._other_seen_ids: Dict[int, Tuple[float, float, float]] = {}
        # Quan hệ cột trái/phải trên cùng 1 kệ 2 cột: (wanted_id, seen_sibling_id) -> hướng xoay (+1 trái, -1 phải)
        self._sibling_search_dir = {
            (0, 1): +1.0,  # tìm #0 (trái) mà thấy #1 (phải) -> xoay TRÁI (+wz)
            (1, 0): -1.0,  # tìm #1 (phải) mà thấy #0 (trái) -> xoay PHẢI (-wz)
            (3, 4): +1.0,  # tìm #3 (trái) mà thấy #4 (phải) -> xoay TRÁI (+wz)
            (4, 3): -1.0,  # tìm #4 (phải) mà thấy #3 (trái) -> xoay PHẢI (-wz)
        }

        self.settle_end_mono = 0.0
        self._last_status_pub = 0.0
        self._last_log_mono = 0.0

        qos_odom = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub_odom = self.create_subscription(Odometry, "/odom", self.odom_callback, qos_odom)
        self.sub_tags = self.create_subscription(String, "/vision/detected_tags", self.tags_callback, 10)
        self.sub_enable = self.create_subscription(Bool, "/aruco_align/enable", self.enable_callback, 10)
        self.sub_tid = self.create_subscription(Int32, "/aruco_align/target_id", self.target_id_callback, 10)
        self.sub_dist = self.create_subscription(Float32, "/aruco_align/target_distance", self.target_dist_callback, 10)
        self.sub_x_off = self.create_subscription(Float32, "/aruco_align/target_x_offset", self.target_x_offset_callback, 10)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/aruco_align/status", 10)
        self.cancel_nav2_cli = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info(
            f"=== ArUco Auto-Align v2 ({'BẬT' if self.enabled else 'CHỜ LỆNH / STANDBY'}) | "
            f"target_id={self.target_tag_id} | cự ly={self.target_distance * 100:.0f}cm ±{self.dist_tol * 100:.1f}cm | "
            f"tâm ±{self.lat_tol * 100:.1f}cm (bù ngang={self.target_x_offset * 100:+.1f}cm) | góc ±{self.yaw_tol_deg:.1f}° ==="
        )

    def odom_callback(self, msg: Odometry):
        self.odom_x = float(msg.pose.pose.position.x)
        self.odom_y = float(msg.pose.pose.position.y)
        self.odom_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom_valid = True
        self.last_odom_mono = time.monotonic()

    def _odom_fresh(self, now: float) -> bool:
        return self.odom_valid and (now - self.last_odom_mono) < 0.6

    def enable_callback(self, msg: Bool):
        self.enabled = bool(msg.data)
        self._stop_if_active()
        self._reset_lock()
        self.aligned_tag_id = None
        self.active_tag = None
        self._enabled_since_mono = time.monotonic()
        self._search_start_mono = 0.0
        self._search_phase = ""
        self._search_backed_up = False
        self._search_cycles = 0
        # Giữ nguyên _other_seen_ids (6s gần nhất) để biết mã cột cạnh vừa thấy lúc Nav2 dừng!
        self.state = "IDLE" if self.enabled else "DISABLED"
        self.get_logger().info(f"ArUco Auto-Align: {'BẬT' if self.enabled else 'TẮT'}")
        self._publish_status(force=True)

    def target_id_callback(self, msg: Int32):
        self.target_tag_id = int(msg.data)
        self._reset_lock()
        self.aligned_tag_id = None
        self.active_tag = None
        self._enabled_since_mono = time.monotonic()
        self._search_start_mono = 0.0
        self._search_phase = ""
        self._search_backed_up = False
        self._search_cycles = 0
        self.get_logger().info(f"Đổi mã ArUco mục tiêu -> ID={self.target_tag_id}")

    def target_dist_callback(self, msg: Float32):
        self.target_distance = clamp(msg.data, 0.15, 0.80)
        if self.state == "ALIGNED":
            self.state = "IDLE"
            self.aligned_tag_id = None
        self.get_logger().info(f"Đổi khoảng cách dừng trước mã -> {self.target_distance:.2f} m")

    def target_x_offset_callback(self, msg: Float32):
        self.target_x_offset = clamp(msg.data, -0.08, 0.08)
        self.get_logger().info(
            f"Đổi bù lệch ngang camera <-> tay kẹp -> {self.target_x_offset * 100:+.1f} cm "
            f"({'dịch hộp sang TRÁI' if self.target_x_offset > 0 else 'dịch hộp sang PHẢI'})"
        )

    def _reset_lock(self):
        self.locked = False
        self.locked_tag_id = None
        self.first_seen_mono = 0.0
        self._aligned_drift_since = 0.0
        self.parallel_retries = 0
        self._fine_center_attempts = 0
        self._fine_total_attempts = 0
        self._fine_reset_count = 0
        self._did_single_backup = False
        self._shelf_parallel_odom_yaw = None
        self._shelf_parallel_mono = 0.0
        self.settle_end_mono = 0.0
        self._measure_start_mono = 0.0
        self._measure_samples = []
        self._measure_cooldown_until = 0.0
        self._pulse_end_mono = 0.0
        self._pulse_state = ""
        self._stiction_boost = 1.0
        self._last_motion_check_mono = 0.0
        self._sq_phase = ""
        self._sq_next_phase = ""
        self._sq_fresh_after_mono = 0.0
        self.reacquire_start_mono = 0.0
        self.reacquire_dir = 0.0

    def _cancel_nav2(self):
        if not self.cancel_nav2_on_detect:
            return
        if self.cancel_nav2_cli.service_is_ready():
            try:
                self.cancel_nav2_cli.call_async(CancelGoal.Request())
                self.get_logger().info("Đã tạm dừng Nav2 Goal để ưu tiên căn chỉnh mã ArUco.")
            except Exception:
                pass

    def _send_cmd(self, vx: float, wz: float, vy: float = 0.0):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.pub_cmd.publish(msg)
        self.sending_cmd = (abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4)
        if abs(wz) > 0.05:
            self.last_cmd_wz = float(wz)

    def _stop_if_active(self):
        if self.sending_cmd:
            self._send_cmd(0.0, 0.0, 0.0)
            self.sending_cmd = False

    def _update_stiction_boost(self, now: float):
        """Tự động tăng lực nhẹ (tối đa 1.28x) CHỈ KHI đang phát lệnh liên tục >0.45s mà bánh chưa nhúc nhích."""
        cur_pose = (self.last_tx, self.last_tz, self.odom_yaw, self.odom_x, self.odom_y)
        if self._last_motion_check_mono <= 0.0 or not self.sending_cmd:
            self._last_motion_check_mono = now
            self._last_motion_pose = cur_pose
            return
        d_cam = math.hypot(cur_pose[0] - self._last_motion_pose[0], cur_pose[1] - self._last_motion_pose[1])
        d_yaw = abs(wrap_angle(cur_pose[2] - self._last_motion_pose[2]))
        d_odom = math.hypot(cur_pose[3] - self._last_motion_pose[3], cur_pose[4] - self._last_motion_pose[4])
        if d_cam > 0.010 or d_yaw > 0.032 or d_odom > 0.009:
            self._last_motion_check_mono = now
            self._last_motion_pose = cur_pose
            self._stiction_boost = 1.0
        elif (now - self._last_motion_check_mono) >= 0.45:
            self._stiction_boost = min(1.28, self._stiction_boost + 0.12)
            self._last_motion_check_mono = now
            self._last_motion_pose = cur_pose

    def _start_pulse(
        self,
        now: float,
        state_name: str,
        vx: float,
        wz: float,
        dur: float,
        settle: float = 0.16,
        target_dtheta: float = 0.0,
        target_dist: float = 0.0,
        vy: float = 0.0,
        strafe_start_tx: float = 0.0,
    ):
        """Phát 1 nhịp điều khiển ngắn (tiến/lùi/đi ngang vy/xoay) rồi dừng chụp nét."""
        self._update_stiction_boost(now)
        eff_vx = clamp(vx * self._stiction_boost, -0.22, 0.22) if abs(vx) > 1e-4 else 0.0
        eff_vy = clamp(vy, -0.50, 0.50) if abs(vy) > 1e-4 else 0.0
        eff_wz = clamp(wz * self._stiction_boost, -1.25, 1.25) if abs(wz) > 1e-4 else 0.0
        eff_dur = clamp(dur * (1.0 + 0.18 * (self._stiction_boost - 1.0)), 0.07, 1.30)
        self._pulse_state = state_name
        self._pulse_cmd = (eff_vx, eff_vy, eff_wz)
        self._pulse_end_mono = now + eff_dur
        self._pulse_settle = settle
        self._pulse_target_dtheta = abs(float(target_dtheta))
        self._pulse_start_yaw = self.odom_yaw
        self._pulse_target_dist = abs(float(target_dist))
        self._pulse_start_xy = (self.odom_x, self.odom_y)
        self._pulse_start_tx = self.last_tx
        self._pulse_strafe_start_tx = float(strafe_start_tx)
        self.state = state_name
        self._send_cmd(eff_vx, eff_wz, eff_vy)

    def tags_callback(self, msg: String):
        try:
            tags = json.loads(msg.data)
            if not isinstance(tags, list) or not tags:
                return
        except Exception:
            return

        now = time.monotonic()
        # Ghi nhận các mã hàng xóm đang thấy (kèm x_m, z_m) để định hướng xoay/lùi mở góc nhìn tìm mã mục tiêu
        for t in tags:
            try:
                self._other_seen_ids[int(t.get("id", -1))] = (
                    now,
                    float(t.get("x_m", 0.0)),
                    float(t.get("z_m", 0.30)),
                )
            except Exception:
                pass

        if not self.enabled:
            return

        chosen = None
        wanted_id = self.target_tag_id if self.target_tag_id >= 0 else self.locked_tag_id
        if wanted_id is not None and wanted_id >= 0:
            for t in tags:
                if int(t.get("id", -1)) == wanted_id:
                    chosen = t
                    break
        if chosen is None and self.target_tag_id < 0 and not self.locked:
            valid = [t for t in tags if float(t.get("z_m", 99.0)) > 0.05]
            if valid:
                chosen = min(valid, key=lambda t: abs(float(t.get("cx_norm", 0.0))) + 0.5 * float(t.get("z_m", 1.0)))

        if chosen is None:
            return

        was_searching = self._search_start_mono > 0.0
        self._search_start_mono = 0.0
        self._search_phase = ""
        self._search_backed_up = False
        self._search_cycles = 0
        self.active_tag = chosen
        self.last_tag_mono = now
        if self._sq_fresh_after_mono > 0.0 and now >= self._sq_fresh_after_mono:
            self._sq_fresh_after_mono = 0.0
        self.last_tx = float(chosen.get("x_m", 0.0))
        self.last_tz = float(chosen.get("z_m", 0.25))
        self.last_cx_norm = float(chosen.get("cx_norm", clamp(self.last_tx / max(0.12, self.last_tz * 0.55), -1.0, 1.0)))
        self.last_near_edge = bool(chosen.get("near_edge", abs(self.last_cx_norm) > 0.55))

        # Khi camera thấy CẢ 2 MÃ cùng mặt kệ ở cự ly gần/trung bình (z <= 0.75m -> độ chính xác stereo ±1°;
        # tránh lấy ở 1.3-1.4m vốn nhiễu 3..15°), ghi nhớ góc song song mặt kệ theo IMU!
        if bool(chosen.get("yaw_from_pair", False)) and self.last_tz <= 0.75 and self._odom_fresh(now):
            pair_yaw_rad = math.radians(float(chosen.get("yaw_deg", 0.0)))
            est_par_yaw = wrap_angle(self.odom_yaw + pair_yaw_rad)
            if self._shelf_parallel_odom_yaw is not None and (now - self._shelf_parallel_mono) < 8.0:
                diff = wrap_angle(est_par_yaw - self._shelf_parallel_odom_yaw)
                self._shelf_parallel_odom_yaw = wrap_angle(self._shelf_parallel_odom_yaw + 0.45 * diff)
            else:
                self._shelf_parallel_odom_yaw = est_par_yaw
            self._shelf_parallel_mono = now

        if was_searching and self.enabled:
            # Phanh cắt nhịp đi ngang tìm kiếm NGAY LẬP TỨC khi vừa bắt gặp mã mục tiêu!
            self._pulse_end_mono = 0.0
            self._pulse_target_dtheta = 0.0
            self._pulse_target_dist = 0.0
            self._stop_if_active()
            self.get_logger().info(
                f"[SEARCHING] Đã bắt gặp mã mục tiêu ID={int(chosen.get('id', -1))} "
                f"(z={self.last_tz*100:.1f}cm, x={self.last_tx*100:+.1f}cm) -> dừng ngay để tiến thẳng vào!"
            )

        # Phanh cắt nhịp STRAFING NGAY LẬP TỨC khi camera thấy mã vừa lọt vào vùng tâm (±lat_tol) hoặc vượt qua 0!
        if self._pulse_end_mono > 0.0 and self._pulse_state == "STRAFING":
            cur_tx_eff = self.last_tx - self.target_x_offset
            crossed_zero = (
                abs(self._pulse_strafe_start_tx) > 0.005
                and (self._pulse_strafe_start_tx * cur_tx_eff) <= 0.0
            )
            if abs(cur_tx_eff) <= self.lat_tol or crossed_zero:
                self._pulse_end_mono = 0.0
                self._pulse_target_dtheta = 0.0
                self._pulse_target_dist = 0.0
                self._stop_if_active()
                self.state = "SETTLING"
                self.settle_end_mono = now + 0.12

        if self._measure_start_mono > 0.0:
            self._measure_samples.append((
                self.last_tx,
                self.last_tz,
                float(chosen.get("yaw_deg", 0.0)),
                bool(chosen.get("yaw_reliable", True)),
            ))

        if self.first_seen_mono <= 0.0:
            self.first_seen_mono = now
        if self.reacquire_start_mono > 0.0:
            self.reacquire_start_mono = 0.0
            self._pulse_end_mono = 0.0
            self.get_logger().info(
                f"Đã bắt lại mã ArUco ID={int(chosen.get('id', -1))} (cx={self.last_cx_norm:+.2f}, z={self.last_tz:.2f}m) -> kéo về giữa tâm!"
            )

    def _publish_status(self, force: bool = False):
        now = time.monotonic()
        if not force and (now - self._last_status_pub) < 0.20:
            return
        self._last_status_pub = now
        tag_fresh = self.active_tag is not None and (now - self.last_tag_mono) <= self.lost_trigger_sec
        tag = self.active_tag if tag_fresh else None
        payload = {
            "enabled": self.enabled,
            "state": self.state,
            "ready_for_arm": (self.state == "ALIGNED"),
            "locked_tag_id": self.locked_tag_id,
            "target_distance_m": round(self.target_distance, 3),
            "tag_id": int(tag["id"]) if tag else self.locked_tag_id,
            "z_m": round(float(tag.get("z_m", 0.0)), 3) if tag else None,
            "x_m": round(float(tag.get("x_m", 0.0)), 3) if tag else None,
            "yaw_deg": round(float(tag.get("yaw_deg", 0.0)), 1) if tag else None,
        }
        out = String()
        out.data = json.dumps(payload)
        self.pub_status.publish(out)

    def _start_square_up(self, now: float, tid: int, tx_m: float, tz_m: float, yaw_m: float):
        """Khởi động chu trình căn vuông góc 1 lần chính xác theo hình học DiffDrive + camera offset.
        - Nếu lệch pháp tuyến nhỏ (<2cm): KHÔNG ép góc beta tối thiểu 10° (tránh sinh lỗi lệch ngang giả!)
          mà xoay thẳng về song song 0° rồi lùi thẳng 12cm!
        """
        self.parallel_retries += 1
        yaw_clamped = clamp(yaw_m, -20.0, 20.0)
        yaw_rad = math.radians(yaw_clamped)
        tz_base = tz_m + self.camera_forward_offset

        lat_signed = tz_base * math.sin(yaw_rad) + tx_m * math.cos(yaw_rad)
        lat_dist = abs(lat_signed)
        sgn = 1.0 if lat_signed >= 0.0 else -1.0

        if lat_dist < 0.020:
            # Đã nằm đúng trên trục pháp tuyến -> chỉ cần xoay song song 0° rồi lùi thẳng 12cm, KHÔNG bẻ chéo 10°!
            d_back = 0.12
            beta = 0.0
        else:
            d_back = clamp(max(0.14, lat_dist / 0.40), 0.14, 0.24)
            sin_beta = clamp(lat_dist / d_back, 0.0, math.sin(math.radians(24.0)))
            beta = math.asin(sin_beta)

        self._sq_dtheta1 = yaw_rad + sgn * beta
        self._sq_d_back = d_back
        self._sq_dtheta2 = -sgn * beta
        # Góc IMU tuyệt đối mong muốn sau khi xong pha 3 (= song song 0° với mặt kệ) để tự bù quán tính xoay lố pha 1!
        self._sq_final_yaw = wrap_angle(self.odom_yaw + yaw_rad)

        self._sq_phase = "TURN_OUT"
        self._sq_next_phase = ""
        self._sq_phase_start = now
        self._sq_start_yaw = self.odom_yaw
        self._sq_start_xy = (self.odom_x, self.odom_y)
        self.state = "SQUARE_TURN_OUT"

        self.get_logger().info(
            f"[SQUARE_UP {self.parallel_retries}/{self.max_parallel_retries}] ID={tid} | "
            f"yaw={yaw_clamped:+.1f}°, x={tx_m*100:+.1f}cm, z={tz_m*100:.1f}cm (lệch pháp tuyến {lat_signed*100:+.1f}cm) "
            f"-> Xoay {math.degrees(self._sq_dtheta1):+.1f}° -> Lùi thẳng {d_back*100:.1f}cm -> "
            f"Xoay lại {math.degrees(self._sq_dtheta2):+.1f}°"
        )

    def _step_square_up(self, now: float) -> bool:
        """Thực thi 3 pha căn song song khép kín bằng /odom (IMU + Encoder). Trả True nếu đang chạy."""
        if not self._sq_phase:
            return False

        elapsed = now - self._sq_phase_start
        odom_ok = self._odom_fresh(now)

        if self._sq_phase == "TURN_OUT":
            self.state = "SQUARE_TURN_OUT"
            target = self._sq_dtheta1
            done = False
            if abs(target) < 0.04:
                done = True
            elif odom_ok:
                turned = wrap_angle(self.odom_yaw - self._sq_start_yaw)
                rem = target - turned
                # Trừ sớm ~3.7° quán tính phanh khi xoay ở min_wz=0.90 để dừng đúng góc mục tiêu (không xoay lố!)
                lead_out = min(0.065, abs(target) * 0.45)
                if (target > 0.0 and turned >= target - lead_out) or (target < 0.0 and turned <= target + lead_out):
                    done = True
                elif elapsed > (abs(target) / 0.38 + 1.5):
                    done = True
                else:
                    self._update_stiction_boost(now)
                    wz_mag = clamp(1.25 * abs(rem) * self._stiction_boost, self.min_wz * self._stiction_boost, 1.18)
                    self._send_cmd(0.0, wz_mag if rem > 0.0 else -wz_mag)
            else:
                dur = abs(target) / 0.65
                if elapsed >= dur:
                    done = True
                else:
                    self._send_cmd(0.0, self.min_wz if target > 0.0 else -self.min_wz)

            if done:
                self._stop_if_active()
                self._stiction_boost = 1.0
                self._last_motion_check_mono = 0.0
                self._sq_phase = ""
                self._sq_next_phase = "BACKUP"
                self.state = "SETTLING"
                self.settle_end_mono = now + 0.18
            self._publish_status()
            return True

        if self._sq_phase == "BACKUP":
            self.state = "SQUARE_BACKUP"
            target_d = self._sq_d_back
            done = False
            if odom_ok:
                moved = math.hypot(self.odom_x - self._sq_start_xy[0], self.odom_y - self._sq_start_xy[1])
                rem = target_d - moved
                if rem <= 0.008 or elapsed > (target_d / 0.07 + 1.4):
                    done = True
                else:
                    self._update_stiction_boost(now)
                    vx_mag = clamp((0.09 + 0.28 * rem) * self._stiction_boost, self.min_vx * self._stiction_boost, 0.17)
                    self._send_cmd(-vx_mag, 0.0)
            else:
                dur = target_d / 0.13
                if elapsed >= dur:
                    done = True
                else:
                    self._send_cmd(-max(0.10, self.min_vx), 0.0)

            if done:
                self._stop_if_active()
                self._stiction_boost = 1.0
                self._last_motion_check_mono = 0.0
                self._sq_phase = ""
                self._sq_next_phase = "TURN_BACK"
                self.state = "SETTLING"
                self.settle_end_mono = now + 0.18
            self._publish_status()
            return True

        if self._sq_phase == "TURN_BACK":
            self.state = "SQUARE_TURN_BACK"
            target = self._sq_dtheta2
            done = False

            if odom_ok:
                # Xoay trực tiếp về góc IMU tuyệt đối song song kệ (_sq_final_yaw) + trừ sớm 3.4° quán tính phanh -> dừng chuẩn ±1°!
                rem = wrap_angle(self._sq_final_yaw - self.odom_yaw)
                if abs(rem) <= 0.060 or elapsed > (abs(target) / 0.35 + 1.6):
                    done = True
                else:
                    self._update_stiction_boost(now)
                    wz_mag = clamp(1.25 * abs(rem) * self._stiction_boost, self.min_wz * self._stiction_boost, 1.18)
                    self._send_cmd(0.0, wz_mag if rem > 0.0 else -wz_mag)
            else:
                dur = abs(target) / 0.65
                if abs(target) < 0.03 or elapsed >= dur:
                    done = True
                else:
                    self._send_cmd(0.0, self.min_wz if target > 0.0 else -self.min_wz)

            if done:
                self._stop_if_active()
                self._stiction_boost = 1.0
                self._last_motion_check_mono = 0.0
                self._sq_phase = ""
                self._sq_next_phase = ""
                self.state = "SETTLING"
                self.settle_end_mono = now + 0.26
                # Bắt buộc chờ đúng 1 khung hình MỚI sau khi xe đã dừng hẳn TURN_BACK (tránh chạy mù theo frame cũ!)
                self._sq_fresh_after_mono = now + 0.22
                self.last_tag_mono = now + 0.35
                self.get_logger().info("[SQUARE_UP] Hoàn tất 3 pha -> dừng lấy nét rồi tiến thẳng vào cự ly gắp!")
            self._publish_status()
            return True

        return False

    def _handle_lost_marker(self, now: float):
        """Tìm mã mục tiêu bằng ĐI NGANG MECANUM (vy + khóa góc IMU) cực nhanh:
        1) Thấy cột hàng xóm (#1<->#0, #4<->#3): ĐI NGANG ngay sang cột mục tiêu (phanh cắt tức thì khi vừa thấy mã!).
        2) Chưa thấy mã nào: đi ngang quét Trái 18cm -> Phải 36cm -> về giữa -> lùi 14cm mở FOV (tối đa 22s).
        """
        if not self.locked:
            if self.target_tag_id >= 0 and (now - self._enabled_since_mono) >= 0.35:
                if self._search_start_mono <= 0.0:
                    self._search_start_mono = now
                    self._search_origin_yaw = self.odom_yaw
                    self._search_origin_xy = (self.odom_x, self.odom_y)
                    self._search_phase = "STRAFE_LEFT" if self.use_strafe else "SWEEP_LEFT"
                    self._search_phase_start = now
                    self._search_backed_up = False
                    self._search_cycles = 0

                elapsed_s = now - self._search_start_mono
                if elapsed_s <= 22.0:
                    odom_ok = self._odom_fresh(now)
                    rel_yaw = wrap_angle(self.odom_yaw - self._search_origin_yaw) if odom_ok else 0.0
                    # Độ dịch ngang thực tế (m, + = TRÁI, - = PHẢI) theo trục robot lúc bắt đầu tìm
                    if odom_ok:
                        dx_o = self.odom_x - self._search_origin_xy[0]
                        dy_o = self.odom_y - self._search_origin_xy[1]
                        rel_y = -dx_o * math.sin(self._search_origin_yaw) + dy_o * math.cos(self._search_origin_yaw)
                    else:
                        rel_y = 0.0

                    # Ưu tiên 1: Thấy cột hàng xóm cùng kệ (#1<->#0, #4<->#3) -> ĐI NGANG THẲNG sang cột mục tiêu!
                    sib_hint = 0.0
                    sib_id = -1
                    sib_z = 0.40
                    for seen_id, info in list(self._other_seen_ids.items()):
                        seen_t, _seen_x, seen_zm = info
                        if (now - seen_t) < 6.0:
                            d_hint = self._sibling_search_dir.get((self.target_tag_id, seen_id), 0.0)
                            if d_hint != 0.0:
                                sib_hint = d_hint
                                sib_id = seen_id
                                sib_z = seen_zm
                                break

                    if sib_hint != 0.0:
                        # Nếu đang đứng gần kệ (< 32cm khi không đi ngang, hoặc < 22cm khi đi ngang) -> lùi 14cm mở rộng gấp đôi FOV thấy rõ cả 2 cột!
                        sib_back_thresh = 0.22 if self.use_strafe else 0.32
                        if sib_z < sib_back_thresh and not self._search_backed_up:
                            self._search_backed_up = True
                            self.get_logger().info(
                                f"[SEARCHING] Đứng gần cột cạnh #{sib_id} (z={sib_z*100:.0f}cm) -> lùi 14cm mở rộng khung camera thấy mã ID={self.target_tag_id}!"
                            )
                            self._start_pulse(now, "SEARCHING", -0.13, 0.0, dur=1.05, settle=0.26, target_dist=0.14)
                            self._publish_status()
                            return

                        if self.use_strafe:
                            if (not odom_ok) or (sib_hint > 0.0 and rel_y < 0.28) or (sib_hint < 0.0 and rel_y > -0.28):
                                if (now - self._last_log_mono) >= 1.0:
                                    self._last_log_mono = now
                                    self.get_logger().info(
                                        f"[SEARCHING] Thấy cột cạnh #{sib_id} -> ĐI NGANG {'TRÁI' if sib_hint > 0 else 'PHẢI'} tìm ID={self.target_tag_id}!"
                                    )
                                self._start_pulse(
                                    now, "SEARCHING", 0.0, 0.0,
                                    dur=0.26, settle=0.16, target_dist=0.09,
                                    vy=sib_hint * self.strafe_cmd_vy,
                                )
                                self._publish_status()
                                return
                        else:
                            search_wz = max(0.66, self.min_wz + 0.05)
                            if (not odom_ok) or (sib_hint > 0.0 and rel_yaw < 0.65) or (sib_hint < 0.0 and rel_yaw > -0.65):
                                if (now - self._last_log_mono) >= 1.0:
                                    self._last_log_mono = now
                                    self.get_logger().info(
                                        f"[SEARCHING] Thấy cột cạnh #{sib_id} -> quay nhẹ {'TRÁI' if sib_hint > 0 else 'PHẢI'} bắt ID={self.target_tag_id}!"
                                    )
                                self._start_pulse(now, "SEARCHING", 0.0, sib_hint * search_wz, dur=0.22, settle=0.24, target_dtheta=0.15)
                                self._publish_status()
                                return

                    # Ưu tiên 2 (Mecanum Strafe Scan): Đi ngang quét Trái 18cm -> Phải 36cm -> về tâm -> Lùi 14cm
                    phase_el = now - self._search_phase_start
                    if self.use_strafe:
                        lim_y = 0.18 if self._search_cycles == 0 else 0.28
                        if self._search_phase == "STRAFE_LEFT":
                            if (odom_ok and rel_y >= lim_y) or phase_el >= 1.8:
                                self._search_phase = "STRAFE_RIGHT"
                                self._search_phase_start = now
                            else:
                                if (now - self._last_log_mono) >= 1.0:
                                    self._last_log_mono = now
                                    self.get_logger().info(f"[SEARCHING] Đi ngang TRÁI quét tìm ID={self.target_tag_id} (y={rel_y*100:+.0f}cm)...")
                                self._start_pulse(now, "SEARCHING", 0.0, 0.0, dur=0.24, settle=0.14, target_dist=0.09, vy=+self.strafe_cmd_vy)
                                self._publish_status()
                                return

                        if self._search_phase == "STRAFE_RIGHT":
                            if (odom_ok and rel_y <= -lim_y) or phase_el >= 3.2:
                                self._search_phase = "STRAFE_CENTER"
                                self._search_phase_start = now
                            else:
                                if (now - self._last_log_mono) >= 1.0:
                                    self._last_log_mono = now
                                    self.get_logger().info(f"[SEARCHING] Đi ngang PHẢI quét tìm ID={self.target_tag_id} (y={rel_y*100:+.0f}cm)...")
                                self._start_pulse(now, "SEARCHING", 0.0, 0.0, dur=0.24, settle=0.14, target_dist=0.09, vy=-self.strafe_cmd_vy)
                                self._publish_status()
                                return

                        if self._search_phase == "STRAFE_CENTER":
                            if (not odom_ok) or abs(rel_y) <= 0.05 or phase_el >= 1.8:
                                self._search_phase = "BACKUP" if self._search_cycles < 2 else "STRAFE_LEFT"
                                self._search_phase_start = now
                            else:
                                ret_dir = -1.0 if rel_y > 0.0 else +1.0
                                self._start_pulse(now, "SEARCHING", 0.0, 0.0, dur=0.22, settle=0.14, target_dist=min(0.10, abs(rel_y)), vy=ret_dir * self.strafe_cmd_vy)
                                self._publish_status()
                                return

                        if self._search_phase == "BACKUP":
                            self._search_cycles += 1
                            self._search_backed_up = True
                            self._search_phase = "STRAFE_LEFT"
                            self._search_phase_start = now
                            self._search_origin_xy = (self.odom_x, self.odom_y)
                            self.get_logger().info(
                                f"[SEARCHING] Chưa thấy ID={self.target_tag_id} -> lùi 14cm mở khung rồi đi ngang quét tiếp!"
                            )
                            self._start_pulse(now, "SEARCHING", -0.14, 0.0, dur=1.0, settle=0.20, target_dist=0.14)
                            self._publish_status()
                            return
                    else:
                        # Quét mượt có dừng lấy nét 0.24s (đủ 2 frame nét ở 8fps!) -> về thẳng giữa -> mới lùi 15cm mở FOV!
                        search_wz = max(0.66, self.min_wz + 0.05)
                        sweep_lim = 0.36 if self._search_cycles == 0 else 0.60
                        if self._search_phase == "SWEEP_LEFT":
                            if (odom_ok and rel_yaw >= sweep_lim) or phase_el >= 2.6:
                                self._search_phase = "SWEEP_RIGHT"
                                self._search_phase_start = now
                            else:
                                self._start_pulse(now, "SEARCHING", 0.0, +search_wz, dur=0.20, settle=0.24, target_dtheta=0.15)
                                self._publish_status()
                                return
                        if self._search_phase == "SWEEP_RIGHT":
                            if (odom_ok and rel_yaw <= -sweep_lim) or phase_el >= 4.8:
                                self._search_phase = "RETURN_CENTER"
                                self._search_phase_start = now
                            else:
                                self._start_pulse(now, "SEARCHING", 0.0, -search_wz, dur=0.20, settle=0.24, target_dtheta=0.15)
                                self._publish_status()
                                return
                        if self._search_phase == "RETURN_CENTER":
                            if (not odom_ok) or abs(rel_yaw) <= 0.09 or phase_el >= 2.8:
                                self._search_phase = "BACKUP" if self._search_cycles < 2 else "SWEEP_LEFT"
                                self._search_phase_start = now
                            else:
                                ret_dir = -1.0 if rel_yaw > 0.0 else +1.0
                                self._start_pulse(now, "SEARCHING", 0.0, ret_dir * search_wz, dur=0.20, settle=0.22, target_dtheta=min(0.18, abs(rel_yaw)))
                                self._publish_status()
                                return
                        if self._search_phase == "BACKUP":
                            self._search_cycles += 1
                            self._search_backed_up = True
                            self._search_phase = "SWEEP_LEFT"
                            self._search_phase_start = now
                            self.get_logger().info(
                                f"[SEARCHING] Chưa thấy ID={self.target_tag_id} -> lùi thẳng 15cm mở rộng khung camera (lần {self._search_cycles})!"
                            )
                            self._start_pulse(now, "SEARCHING", -0.13, 0.0, dur=1.10, settle=0.26, target_dist=0.15)
                            self._publish_status()
                            return

                    self.state = "SEARCHING"
                    self._publish_status()
                    return
            self._stop_if_active()
            self._reset_lock()
            self.state = "IDLE"
            self._publish_status()
            return

        if self.reacquire_start_mono <= 0.0:
            self.reacquire_start_mono = now
            self._measure_start_mono = 0.0
            self._measure_samples = []
            act_verb = "ĐI NGANG" if self.use_strafe else "QUAY NHẸ"
            if (abs(self.last_cx_norm) <= 0.40 and self.last_tz < 0.24) or self.last_tz < 0.19:
                self.reacquire_dir = 0.0
                reason = f"mất mã ở cự ly gần (z={self.last_tz*100:.0f}cm) -> lùi 8cm mở khung hình!"
            elif self.last_cx_norm > 0.08 or self.last_tx > 0.015:
                self.reacquire_dir = -1.0
                reason = f"mất mã phía PHẢI (cx={self.last_cx_norm:+.2f}) -> {act_verb} PHẢI!"
            elif self.last_cx_norm < -0.08 or self.last_tx < -0.015:
                self.reacquire_dir = 1.0
                reason = f"mất mã phía TRÁI (cx={self.last_cx_norm:+.2f}) -> {act_verb} TRÁI!"
            else:
                self.reacquire_dir = -1.0 if self.last_cmd_wz > 0.0 else 1.0
                reason = f"tìm lại mã -> {act_verb.lower()}!"
            self.get_logger().info(f"[REACQUIRING] ID={self.locked_tag_id}: {reason}")

        elapsed = now - self.reacquire_start_mono
        if elapsed > self.reacquire_timeout_sec:
            self._stop_if_active()
            self.get_logger().info(f"Không tìm thấy lại mã ID={self.locked_tag_id} sau {elapsed:.1f}s -> dừng về IDLE.")
            self._reset_lock()
            self.state = "IDLE"
            self._publish_status(force=True)
            return

        if self.reacquire_dir == 0.0:
            self._start_pulse(now, "REACQUIRING", -0.11, 0.0, dur=0.75, settle=0.24, target_dist=0.08)
        elif self.use_strafe:
            cur_dir = self.reacquire_dir if elapsed <= 2.0 else -self.reacquire_dir
            self._start_pulse(now, "REACQUIRING", 0.0, 0.0, dur=0.20, settle=0.18, target_dist=0.06, vy=cur_dir * self.strafe_cmd_vy)
        else:
            cur_dir = self.reacquire_dir if elapsed <= 2.2 else -self.reacquire_dir
            self._start_pulse(now, "REACQUIRING", 0.0, cur_dir * self.min_wz, dur=0.20, settle=0.24, target_dtheta=0.14)
        self._publish_status()

    def control_loop(self):
        now = time.monotonic()

        if not self.enabled:
            self._stop_if_active()
            self._publish_status()
            return

        # 1) Đang thực thi 1 nhịp xoay/lùi ngắn (Pulse-and-See — dừng đúng góc/quãng đường IMU tránh nhảy lố!)
        if self._pulse_end_mono > 0.0:
            imu_reached = (
                self._pulse_target_dtheta > 0.015
                and self._odom_fresh(now)
                and abs(wrap_angle(self.odom_yaw - self._pulse_start_yaw)) >= max(0.012, self._pulse_target_dtheta - 0.012)
            )
            dist_reached = (
                self._pulse_target_dist > 0.005
                and self._odom_fresh(now)
                and math.hypot(self.odom_x - self._pulse_start_xy[0], self.odom_y - self._pulse_start_xy[1])
                >= max(0.004, self._pulse_target_dist - 0.004)
            )
            if now < self._pulse_end_mono and not imu_reached and not dist_reached:
                self.state = self._pulse_state
                self._send_cmd(self._pulse_cmd[0], self._pulse_cmd[2], self._pulse_cmd[1])
                self._publish_status()
                return
            # Kiểm tra xem nhịp vừa rồi bánh xe có thực sự nhúc nhích không:
            # nếu bị ma sát tĩnh giữ đứng im -> TĂNG _stiction_boost cho nhịp kế tiếp (tránh kẹt lặp vô hạn ở 0.60!)
            moved_yaw = abs(wrap_angle(self.odom_yaw - self._pulse_start_yaw)) if self._odom_fresh(now) else 0.0
            moved_xy = math.hypot(self.odom_x - self._pulse_start_xy[0], self.odom_y - self._pulse_start_xy[1]) if self._odom_fresh(now) else 0.0
            moved_tx = abs(self.last_tx - self._pulse_start_tx)
            actually_moved = (moved_yaw > 0.025) or (moved_xy > 0.008) or (moved_tx > 0.010)
            self._pulse_end_mono = 0.0
            self._pulse_target_dtheta = 0.0
            self._pulse_target_dist = 0.0
            self._stop_if_active()
            self._last_motion_check_mono = 0.0
            if actually_moved:
                self._stiction_boost = 1.0
            else:
                self._stiction_boost = min(1.45, self._stiction_boost + 0.16)
            self.state = "SETTLING"
            self.settle_end_mono = now + getattr(self, "_pulse_settle", 0.18)
            self._publish_status()
            return

        # 2) Nghỉ lấy nét ổn định giữa các pha / nhịp xoay
        if now < self.settle_end_mono:
            self._stop_if_active()
            self._last_motion_check_mono = 0.0
            self._publish_status()
            return

        # Chuyển sang pha tiếp theo của chu trình 3 pha sau khi đã dừng hẳn
        if self._sq_next_phase:
            self._sq_phase = self._sq_next_phase
            self._sq_next_phase = ""
            self._sq_phase_start = now
            self._sq_start_yaw = self.odom_yaw
            self._sq_start_xy = (self.odom_x, self.odom_y)

        # 3) Đang thực hiện chu trình 3 pha căn vuông góc
        if self._step_square_up(now):
            return

        tag_age = (now - self.last_tag_mono) if self.active_tag is not None else 999.0

        # 4) KHI ĐÃ ALIGNED: KHÓA CỨNG ĐỨNG YÊN TUYỆT ĐỐI!
        #    Không bao giờ tự lùi hay quay lại nếu WiFi rớt khung hình hoặc cánh tay che mã!
        if self.state == "ALIGNED" and self.locked:
            self._stop_if_active()
            if self.one_shot or self.active_tag is None or tag_age > self.frame_stale_sec:
                self._aligned_drift_since = 0.0
                self._publish_status()
                return
            tag = self.active_tag
            tid = int(tag.get("id", -1))
            if tid != self.aligned_tag_id:
                self._publish_status()
                return
            tx = float(tag.get("x_m", 0.0))
            tz = float(tag.get("z_m", 0.0))
            yaw_deg = float(tag.get("yaw_deg", 0.0))
            drifted = (
                abs(tz - self.target_distance) > 0.042
                or abs(tx - self.target_x_offset) > 0.032
                or (self.align_parallel and abs(yaw_deg) > max(9.5, self.yaw_tol_deg + 5.0))
            )
            if not drifted:
                self._aligned_drift_since = 0.0
                self._publish_status()
                return
            if self._aligned_drift_since <= 0.0:
                self._aligned_drift_since = now
                self._publish_status()
                return
            if (now - self._aligned_drift_since) < 0.60:
                self._publish_status()
                return
            # Chỉ mở khóa căn lại nếu xe thực sự bị đẩy lệch liên tục > 0.6s
            self._aligned_drift_since = 0.0
            self.state = "CENTERING"
            self.parallel_retries = 0

        # 5) Xử lý trễ khung hình WiFi 8fps:
        #    - 0.28s..0.95s: DỪNG HẲN (WAIT_FRAME) để hết nhòe & nhận frame tiếp theo!
        #    - >0.95s      : mới kích REACQUIRING xoay nhích tìm lại mã!
        if self.active_tag is None or tag_age > self.lost_trigger_sec:
            self._measure_start_mono = 0.0
            self._measure_samples = []
            self._handle_lost_marker(now)
            return
        if tag_age > self.frame_stale_sec:
            self._stop_if_active()
            self._last_motion_check_mono = 0.0
            if self.locked and self._measure_start_mono <= 0.0:
                self.state = "WAIT_FRAME"
            self._publish_status()
            return

        # Sau khi vừa xong SQUARE_UP: chờ đúng frame ảnh mới chụp SAU lúc dừng xoay (tránh lao theo frame cũ!)
        if self._sq_fresh_after_mono > 0.0:
            if now < self._sq_fresh_after_mono + 0.70:
                self._stop_if_active()
                self._last_motion_check_mono = 0.0
                self.state = "WAIT_FRAME"
                self._publish_status()
                return
            self._sq_fresh_after_mono = 0.0

        tag = self.active_tag
        tid = int(tag.get("id", -1))
        tx = float(tag.get("x_m", 0.0))
        tz = float(tag.get("z_m", 0.0))
        yaw_deg = float(tag.get("yaw_deg", 0.0))
        nx = float(tag.get("nx", math.sin(math.radians(yaw_deg))))
        nz = float(tag.get("nz", -math.cos(math.radians(yaw_deg))))
        cx_norm = float(tag.get("cx_norm", 0.0))
        near_edge = bool(tag.get("near_edge", False))
        near_edge_x = bool(tag.get("near_edge_x", near_edge and abs(cx_norm) > 0.30))
        near_edge_y = bool(tag.get("near_edge_y", near_edge and not near_edge_x))

        err_z = tz - self.target_distance
        tx_eff = tx - self.target_x_offset
        bearing = -math.atan2(tx_eff, max(0.05, tz))

        # 6) Xác nhận khóa ĐÚNG 1 MÃ duy nhất
        if not self.locked:
            if (now - self.first_seen_mono) < self.lock_confirm_sec:
                self._publish_status()
                return
            self.locked = True
            self.locked_tag_id = tid
            self._cancel_nav2()
            self.get_logger().info(
                f"Đã khóa chặt mã ArUco ID={tid} (z={tz*100:.1f}cm, x={tx*100:+.1f}cm, yaw={yaw_deg:+.1f}°) -> bắt đầu căn thẳng & song song!"
            )

        # 7) Đang đứng yên đo nhanh (MEASURE_YAW) ngay khi tới cự ly dừng (20cm):
        #    - Lượt 1: Nếu thẳng & đúng tâm -> CHỐT ALIGNED LUÔN (0 lần lùi)!
        #              Nếu còn lệch tâm/góc/quá sát -> LÙI ĐÚNG 1 LẦN DUY NHẤT (_did_single_backup=True) căn thẳng rồi tiến thẳng vào!
        #    - Lượt 2 (đã lùi 1 lần): Tiến thẳng vào tới 20cm -> CHỐT ALIGNED LUÔN (tuyệt đối KHÔNG lùi lần 2!).
        if self._measure_start_mono > 0.0:
            self._stop_if_active()
            self._last_motion_check_mono = 0.0
            self.state = "MEASURE_YAW"
            dur = now - self._measure_start_mono
            if dur < 0.16 or (len(self._measure_samples) < 2 and dur < 0.34):
                self._publish_status()
                return

            if self._measure_samples:
                tx_m = median_val([s[0] for s in self._measure_samples])
                tz_m = median_val([s[1] for s in self._measure_samples])
                yaws_m = [s[2] for s in self._measure_samples]
                yaw_m = median_val(yaws_m)
                rels_m = [s[3] for s in self._measure_samples if len(s) >= 4]
                yaw_spread = (max(yaws_m) - min(yaws_m)) if len(yaws_m) >= 2 else 0.0
                yaw_trusted = (not rels_m or any(rels_m)) and (yaw_spread <= 10.0) and (abs(yaw_m) <= 32.0)
            else:
                tx_m, tz_m, yaw_m = tx, tz, yaw_deg
                yaw_trusted = bool(tag.get("yaw_reliable", True)) and (abs(yaw_m) <= 32.0)

            self._measure_start_mono = 0.0
            self._measure_samples = []

            tx_m_eff = tx_m - self.target_x_offset
            err_z_m = tz_m - self.target_distance

            # Ưu tiên góc song song chính xác ±1° đã đo từ cặp 2 mã + IMU (nếu còn mới < 15s)
            has_imu_par = (
                self._shelf_parallel_odom_yaw is not None
                and self._odom_fresh(now)
                and (now - self._shelf_parallel_mono) < 15.0
            )
            if has_imu_par:
                yaw_m = math.degrees(wrap_angle(self._shelf_parallel_odom_yaw - self.odom_yaw))
                yaw_trusted = abs(yaw_m) <= 35.0

            # LƯỢT 2 (đã lùi 1 lần căn thẳng xong & vừa tiến thẳng vào tới cự ly 20cm):
            # Chốt ALIGNED luôn (tối đa 1 nhịp xoay vi chỉnh nếu tâm lệch > 3.2cm, tuyệt đối KHÔNG lùi lại lần 2!)
            if self._did_single_backup:
                if err_z_m <= (self.dist_tol + 0.010) and (abs(tx_m_eff) <= 0.032 or self._fine_center_attempts >= 1):
                    self.state = "ALIGNED"
                    self.aligned_tag_id = tid
                    self._aligned_drift_since = 0.0
                    self.get_logger().info(
                        f"[ALIGNED] Mã ID={tid} THẲNG VUÔNG GÓC SAU 1 LẦN LÙI! "
                        f"Cách={tz_m * 100:.1f}cm | Lệch tâm={tx_m_eff * 100:+.2f}cm | Góc={yaw_m:+.1f}° -> GẮP NGAY!"
                    )
                    self._publish_status(force=True)
                    return
                self._measure_cooldown_until = now + 0.25
                self._publish_status()
                return

            # LƯỢT 1 (vừa cua mượt thẳng vào 20cm lần đầu): kiểm tra chặt góc thẳng <= yaw_tol_deg (±5°) & tâm <= ±1.5cm
            dist_ok_1 = abs(err_z_m) <= max(self.dist_tol, 0.018)
            lat_ok_1 = abs(tx_m_eff) <= self.lat_tol
            yaw_ok_1 = (not self.align_parallel) or (not yaw_trusted) or (abs(yaw_m) <= self.yaw_tol_deg)

            if dist_ok_1 and lat_ok_1 and yaw_ok_1 and (not near_edge):
                self.state = "ALIGNED"
                self.aligned_tag_id = tid
                self._aligned_drift_since = 0.0
                self.get_logger().info(
                    f"[ALIGNED] Mã ID={tid} CUA 1 PHÁT THẲNG ĐẸP LUÔN (0 lần lùi)! "
                    f"Cách={tz_m * 100:.1f}cm | Lệch tâm={tx_m_eff * 100:+.2f}cm | Góc={yaw_m:+.1f}° -> GẮP NGAY!"
                )
                self._publish_status(force=True)
                return

            # Còn lệch góc (>5°) hoặc lệch tâm (>1.5cm) ở Lượt 1 -> LÙI ĐÚNG 1 LẦN DUY NHẤT để căn thẳng vuông góc rồi tiến thẳng vào!
            self._did_single_backup = True
            self._fine_center_attempts = 0
            lat_off_m = abs((tz_m + self.camera_forward_offset) * math.sin(math.radians(yaw_m)) + tx_m_eff * math.cos(math.radians(yaw_m)))
            if self.align_parallel and yaw_trusted and (abs(yaw_m) > self.yaw_tol_deg or lat_off_m > 0.022):
                self._start_square_up(now, tid, tx_m_eff, tz_m, yaw_m)
                self._publish_status(force=True)
                return

            # Góc đã thẳng (<=5°), chỉ hơi lệch tâm hoặc quá sát -> lùi thẳng 1 lần ra ~33cm rồi tiến thẳng vào!
            back_d = clamp((self.target_distance + 0.13) - tz_m, 0.12, 0.18)
            self.get_logger().info(
                f"[SINGLE_BACKUP 1/1] ID={tid} lệch nhẹ (z={tz_m*100:.1f}cm, x={tx_m_eff*100:+.1f}cm, yaw={yaw_m:+.1f}°) "
                f"-> lùi thẳng 1 lần {back_d*100:.0f}cm rồi tiến thẳng vào luôn!"
            )
            self._start_pulse(now, "SINGLE_BACKUP", -0.12, 0.0, dur=back_d / 0.10 + 0.25, settle=0.18, target_dist=back_d)
            self._publish_status(force=True)
            return

        # Điều kiện dừng đo & chốt ngay khi chạm cự ly mục tiêu (không cắt ngang lúc đang ở xa!)
        yaw_rel_now = bool(tag.get("yaw_reliable", True))
        eff_lat_tol = self.lat_tol + (0.007 if self._did_single_backup else 0.0)
        eff_dist_tol = self.dist_tol + (0.005 if self._did_single_backup else 0.0)
        brake_lead_pos = 0.010 if (self.state == "APPROACHING" and err_z > 0.0) else 0.0

        arrived_dist = (err_z <= eff_dist_tol + brake_lead_pos) and (now >= self._measure_cooldown_until)
        if arrived_dist:
            # Ở Lượt 2 (đã lùi 1 lần căn thẳng): KHÔNG xoay tại chỗ phá góc thẳng song song trừ khi lệch tâm > 3.2cm!
            if self._did_single_backup and abs(tx_eff) > 0.032 and self._fine_center_attempts < 1 and err_z >= -0.04:
                self._fine_center_attempts += 1
                base_bearing_c = -math.atan2(tx_eff, max(0.08, tz + self.camera_forward_offset))
                wz_dir = 1.0 if base_bearing_c > 0.0 else -1.0
                micro_dur = clamp(abs(base_bearing_c) / 0.85 + 0.06, 0.08, 0.15)
                self._start_pulse(now, "CENTERING", 0.0, wz_dir * self.min_wz, dur=micro_dur, settle=0.18, target_dtheta=abs(base_bearing_c) * 0.70)
                self._log_periodic(now, tid, tx_eff, tz, yaw_deg, 0.0, self._pulse_cmd[2])
                self._publish_status()
                return
            self._stop_if_active()
            self._measure_start_mono = now
            self._measure_samples = [(tx, tz, yaw_deg, yaw_rel_now)]
            self.state = "MEASURE_YAW"
            self._publish_status(force=True)
            return

        base_bearing = -math.atan2(tx_eff, max(0.08, tz + self.camera_forward_offset))

        # Bảo vệ chống đụng sát quá mức (<13cm) hoặc sát mép trên khi chưa lùi lần nào
        if (near_edge_y and tz < self.target_distance + 0.02 and not self._did_single_backup) or tz < 0.13:
            self._did_single_backup = True
            back_d = clamp((self.target_distance + 0.12) - tz, 0.10, 0.16)
            self.get_logger().info(
                f"[SINGLE_BACKUP 1/1] ID={tid} quá sát (z={tz*100:.1f}cm) -> lùi 1 lần {back_d*100:.0f}cm rồi tiến thẳng vào!"
            )
            self._start_pulse(now, "SINGLE_BACKUP", -0.12, 0.0, dur=back_d / 0.10 + 0.25, settle=0.18, target_dist=back_d)
            self._log_periodic(now, tid, tx_eff, tz, yaw_deg, self._pulse_cmd[0], 0.0)
            self._publish_status()
            return

        # Chỉ xoay tại chỗ bằng min_wz=0.90 (đủ lực vượt ma sát tĩnh L298N!) khi mã sắp rớt mép (>0.78) hoặc góc lệch >32°
        if abs(cx_norm) > 0.78 or (near_edge_x and abs(cx_norm) > 0.68) or abs(bearing) > 0.56:
            wz_dir = 1.0 if (cx_norm < 0.0 or tx_eff < 0.0) else -1.0
            dur = clamp(abs(base_bearing) / 0.75 + 0.12, 0.16, 0.30)
            self._start_pulse(now, "CENTERING", 0.0, wz_dir * self.min_wz, dur=dur, settle=0.18, target_dtheta=abs(base_bearing) * 0.85)
            self._log_periodic(now, tid, tx_eff, tz, yaw_deg, 0.0, self._pulse_cmd[2])
            self._publish_status()
            return

        # ĐI CUA MƯỢT THẲNG VÀO LIÊN TỤC (APPROACHING — vx + wz, vy = 0, hệ số lái 1.7 chống lạng rắn ở 8fps!)
        self._update_stiction_boost(now)
        self.state = "APPROACHING"
        has_imu_par_now = (
            self._shelf_parallel_odom_yaw is not None
            and self._odom_fresh(now)
            and (now - self._shelf_parallel_mono) < 15.0
        )
        eff_yaw_deg = math.degrees(wrap_angle(self._shelf_parallel_odom_yaw - self.odom_yaw)) if has_imu_par_now else yaw_deg

        target_par_yaw = None
        if self._did_single_backup and self._odom_fresh(now):
            if self.parallel_retries > 0:
                target_par_yaw = self._sq_final_yaw
            elif has_imu_par_now:
                target_par_yaw = self._shelf_parallel_odom_yaw

        if target_par_yaw is not None:
            # Lượt 2 sau khi đã lùi 1 lần (SQUARE_UP hoặc SINGLE_BACKUP):
            # Giữ chặt hướng thẳng song song mặt kệ + chỉnh tâm nhẹ; trong 6cm cuối ưu tiên khóa song song 0° ± 2°!
            yaw_hold_err = wrap_angle(target_par_yaw - self.odom_yaw)
            if err_z <= 0.06:
                vx_cmd = clamp(self.min_vx * self._stiction_boost, 0.075, 0.095)
                wz_cmd = clamp(2.2 * yaw_hold_err + 0.9 * base_bearing, -0.30, 0.30)
            elif err_z <= 0.09:
                vx_cmd = clamp(self.min_vx * self._stiction_boost, 0.075, 0.095)
                wz_cmd = clamp(1.9 * yaw_hold_err + 1.3 * base_bearing, -0.32, 0.32)
            else:
                vx_cmd = clamp((0.28 * err_z + 0.08) * self._stiction_boost, 0.08, 0.13)
                wz_cmd = clamp(1.8 * yaw_hold_err + 1.4 * base_bearing, -0.32, 0.32)
            self._send_cmd(vx_cmd, wz_cmd, 0.0)
            self._log_periodic(now, tid, tx_eff, tz, eff_yaw_deg, vx_cmd, wz_cmd)
            self._publish_status()
            return

        # Lượt 1: Cua bám trực tiếp tâm base_bearing với hệ số lái êm 1.7 (không bẻ ngược đầu Carrot khi ở cự ly ngắn <45cm!)
        # Khi ở xa >45cm và có góc stereo tin cậy -> mới nhẹ nhàng uốn theo pháp tuyến!
        if self.align_parallel and err_z > 0.25 and has_imu_par_now and 5.0 < abs(eff_yaw_deg) <= 22.0:
            eff_rad = math.radians(eff_yaw_deg)
            d_carrot = clamp(err_z * 0.45, 0.06, 0.18)
            sx = tx_eff + d_carrot * math.sin(eff_rad)
            sz = max(0.08, tz - d_carrot * math.cos(eff_rad))
            carrot_ang = -math.atan2(sx, sz)
            fov_margin = clamp(0.32 - abs(cx_norm) * 0.40, 0.04, 0.18)
            steer_ang = clamp(carrot_ang, bearing - fov_margin, bearing + fov_margin)
        else:
            steer_ang = base_bearing

        curve_slow = clamp(1.0 - 0.65 * abs(steer_ang), 0.65, 1.0)
        if err_z <= 0.08:
            vx_cmd = clamp(self.min_vx * self._stiction_boost, 0.075, 0.095)
            wz_cmd = clamp(1.7 * base_bearing, -0.38, 0.38)
        else:
            raw_vx = (0.32 * err_z + 0.08) * curve_slow * self._stiction_boost
            vx_cmd = clamp(raw_vx, self.min_vx * self._stiction_boost, min(0.15, self.max_vx * self._stiction_boost))
            wz_cmd = clamp(1.8 * steer_ang, -0.52, 0.52)
        self._send_cmd(vx_cmd, wz_cmd, 0.0)
        self._log_periodic(now, tid, tx_eff, tz, eff_yaw_deg, vx_cmd, wz_cmd)
        self._publish_status()

    def _log_periodic(self, now: float, tid: int, tx: float, tz: float, yaw_deg: float, vx: float = 0.0, wz: float = 0.0, vy: float = 0.0):
        if (now - self._last_log_mono) >= 0.8:
            self._last_log_mono = now
            self.get_logger().info(
                f"[{self.state}] ID={tid} | z={tz * 100:.1f}cm (mục tiêu {self.target_distance * 100:.0f}cm) | "
                f"x={tx * 100:+.1f}cm | yaw={yaw_deg:+.1f}° | cmd=(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f})"
            )

    def destroy_node(self):
        self._stop_if_active()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoAlignNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
