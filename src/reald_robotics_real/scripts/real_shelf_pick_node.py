#!/usr/bin/env python3
"""real_shelf_pick_node.py – Điều phối Robot thật đi tới các kệ thực tế (Nav2) & lấy hàng bằng T1/T2 (SCARA Mega 2560).

Đặc điểm:
  - DÙNG RIÊNG tọa độ kệ thực tế trong reald_robotics_real/config/tag_locations.yaml
    (bỏ qua hoàn toàn kệ trong mô phỏng reald_robotics_sim).
  - KHÔNG sử dụng Camera / ArUco: robot đi thẳng bằng Nav2 (/navigate_to_pose) đến đúng
    tọa độ kệ thực tế (x, y, yaw), dừng ổn định rồi gọi trực tiếp điểm T1 (Tầng 1) hoặc
    T2 (Tầng 2) đã cài sẵn trong Arduino Mega 2560 (datn.ino).
  - Hỗ trợ cả 2 chế độ:
      1) Chạy như ROS 2 Node thường trực (nhận lệnh qua topic /real_pick/command hoặc service /real_pick/*)
      2) Chạy trực tiếp 1 lệnh từ Terminal (CLI):
         ros2 run reald_robotics_real real_shelf_pick_node.py --shelf ke_in_1 --col 2 --tier 1
         ros2 run reald_robotics_real real_shelf_pick_node.py --shelf ke_in_2 --col 1 --tier 2 --no-home
         ros2 run reald_robotics_real real_shelf_pick_node.py --pose 1.17 0.40 -90 --tier 1

Định dạng lệnh gửi vào topic /real_pick/command (std_msgs/String):
  - "ke_in_1:c2:t1"                              -> Đến KỆ IN 1 Cột 2 -> gắp T1 -> về HOME
  - "ke_in_1:c2:t2:nohome"                       -> Đến KỆ IN 1 Cột 2 -> gắp T2 -> đứng tại chỗ
  - "ke_in_2:c1:t1"                              -> Đến KỆ IN 2 Cột 1 -> gắp T1 -> về HOME
  - "ke_out_1:c2:t1" / "ke_out_2:c2:t2"          -> Đến OUT 1 / OUT 2 -> gắp T1/T2 -> về HOME
  - "pick_and_place:ke_in_1:c2:t1->ke_out_1:c2:t1" -> Lấy tại KỆ IN 1 (T1) -> đặt tại OUT 1 (T1) -> về HOME
  - "pose:1.17,0.40,-90:t1"                      -> Đi tới tọa độ thực (x=1.17, y=0.40, yaw=-90°) -> gắp T1 -> về HOME
  - "tag:1:t2"                                   -> Đi theo Tag ID trong reald_robotics_real/config/tag_locations.yaml -> gắp T2
  - "home"                                       -> Đưa robot về HOME (0, 0, 0)
  - "stop" | "cancel"                            -> Hủy Nav2 + dừng khẩn cấp cánh tay SCARA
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
from typing import Any, Dict, Optional, Tuple

import yaml
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


# Bố cục 4 kệ thực tế (tổng 6 mã ArUco kệ, 10 ô chứa hàng):
#   1. ke_in    (KỆ IN)      : 1 kệ | 2 tầng x 2 cột | 2 mã ArUco dính dưới (#0, #1)
#   2. ke_1     (KỆ LƯU KHO) : 1 kệ | 2 tầng x 2 cột | 2 mã ArUco dính dưới (#3, #4)
#   3. ke_out_1 (KỆ OUT 1)   : 1 kệ | 1 tầng x 1 cột | 1 mã ArUco (#12)
#   4. ke_out_2 (KỆ OUT 2)   : 1 kệ | 1 tầng x 1 cột | 1 mã ArUco (#15)
REAL_SHELF_TAGS: Dict[str, Dict[int, int]] = {
    "ke_in": {1: 0, 2: 1},
    "ke_1": {1: 3, 2: 4},
    "ke_out_1": {1: 12},
    "ke_out_2": {1: 15},
    "home": {1: 45},
}

REAL_SHELF_MAX_TIERS: Dict[str, int] = {
    "ke_in": 2,
    "ke_1": 2,
    "ke_out_1": 1,
    "ke_out_2": 1,
    "home": 1,
}

SHELF_ALIASES: Dict[str, str] = {
    "in": "ke_in",
    "in1": "ke_in",
    "ke_in": "ke_in",
    "ke_in1": "ke_in",
    "ke_in_1": "ke_in",
    "ke_1": "ke_1",
    "ke1": "ke_1",
    "luu_kho": "ke_1",
    "ke_luu_kho": "ke_1",
    "storage": "ke_1",
    "in2": "ke_1",
    "ke_in2": "ke_1",
    "ke_in_2": "ke_1",
    "out1": "ke_out_1",
    "ke_out1": "ke_out_1",
    "ke_out_1": "ke_out_1",
    "out2": "ke_out_2",
    "ke_out2": "ke_out_2",
    "ke_out_2": "ke_out_2",
    "home": "home",
}


def _find_real_tag_locations_yaml() -> str:
    """Chỉ tìm file tọa độ kệ thực tế trong gói reald_robotics_real (bỏ qua mô phỏng)."""
    candidates = [
        f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(
            os.path.join(get_package_share_directory("reald_robotics_real"), "config", "tag_locations.yaml")
        )
    except Exception:
        pass
    for p in candidates:
        if os.path.isfile(p):
            return p
    return candidates[0]


class RealShelfPickNode(Node):
    """Node điều phối Nav2 + Cánh tay SCARA (T1/T2) cho robot thật không cần Camera/ArUco."""

    def __init__(self):
        super().__init__("real_shelf_pick_node")
        self.cbg = ReentrantCallbackGroup()

        self.declare_parameter("shelves_file", _find_real_tag_locations_yaml())
        self.declare_parameter("default_col", 1)
        self.declare_parameter("default_return_home", True)
        self.declare_parameter("nav_timeout_sec", 90.0)
        self.declare_parameter("arm_timeout_sec", 125.0)
        self.declare_parameter("settle_before_pick_sec", 0.6)
        self.declare_parameter("approach_distance_m", 0.10)   # Xe tiến vào 10cm -> gắp/thả -> lùi lại 10cm
        self.declare_parameter("approach_speed_mps", 0.08)    # Tốc độ chậm êm 0.08 m/s tránh đụng lệch phôi
        self.declare_parameter("home_arm_before_drive", True)
        self.declare_parameter("use_nav2", True)

        self.shelves_file = str(self.get_parameter("shelves_file").value)
        self.default_col = max(1, min(3, int(self.get_parameter("default_col").value)))
        self.default_return_home = bool(self.get_parameter("default_return_home").value)
        self.nav_timeout = float(self.get_parameter("nav_timeout_sec").value)
        self.arm_timeout = float(self.get_parameter("arm_timeout_sec").value)
        self.settle_sec = float(self.get_parameter("settle_before_pick_sec").value)
        self.approach_distance_m = max(0.0, min(0.25, float(self.get_parameter("approach_distance_m").value)))
        self.approach_speed_mps = max(0.06, float(self.get_parameter("approach_speed_mps").value))
        self.home_arm_before_drive = bool(self.get_parameter("home_arm_before_drive").value)
        self.use_nav2 = bool(self.get_parameter("use_nav2").value)

        self.tags_db: Dict[int, Dict[str, Any]] = self._load_real_shelves()

        # Trạng thái nhiệm vụ & Odometry cho tiến/lùi chính xác 5cm
        self.mission_lock = threading.Lock()
        self.cancel_event = threading.Event()
        self.is_busy = False
        self._active_nav_gh = None
        self.scara_state: Dict[str, Any] = {}
        self.odom_lock = threading.Lock()
        self.odom_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_odom_time: float = 0.0

        # Nav2 Action Client & dừng khẩn cấp
        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self.cbg
        )
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/real_pick/status", 10)

        # SCARA Service Clients (đầy đủ chuỗi tách rời: duỗi tay -> tiến 5cm -> gắp/thả -> lùi 5cm -> thu tay HOME)
        self.cli_scara_home = self.create_client(Trigger, "/scara/home", callback_group=self.cbg)
        self.cli_scara_pick_t1 = self.create_client(Trigger, "/scara/pick_t1", callback_group=self.cbg)
        self.cli_scara_pick_t2 = self.create_client(Trigger, "/scara/pick_t2", callback_group=self.cbg)
        self.cli_scara_place_t1 = self.create_client(Trigger, "/scara/place_t1", callback_group=self.cbg)
        self.cli_scara_place_t2 = self.create_client(Trigger, "/scara/place_t2", callback_group=self.cbg)
        self.cli_scara_extend_pick_t1 = self.create_client(Trigger, "/scara/extend_pick_t1", callback_group=self.cbg)
        self.cli_scara_extend_pick_t2 = self.create_client(Trigger, "/scara/extend_pick_t2", callback_group=self.cbg)
        self.cli_scara_grip_t1 = self.create_client(Trigger, "/scara/grip_t1", callback_group=self.cbg)
        self.cli_scara_grip_t2 = self.create_client(Trigger, "/scara/grip_t2", callback_group=self.cbg)
        self.cli_scara_extend_place_t1 = self.create_client(Trigger, "/scara/extend_place_t1", callback_group=self.cbg)
        self.cli_scara_extend_place_t2 = self.create_client(Trigger, "/scara/extend_place_t2", callback_group=self.cbg)
        self.cli_scara_release_t1 = self.create_client(Trigger, "/scara/release_t1", callback_group=self.cbg)
        self.cli_scara_release_t2 = self.create_client(Trigger, "/scara/release_t2", callback_group=self.cbg)
        self.cli_scara_retract_home = self.create_client(Trigger, "/scara/retract_home", callback_group=self.cbg)
        self.cli_scara_stop = self.create_client(Trigger, "/scara/stop", callback_group=self.cbg)

        # Subscribers
        self.sub_cmd = self.create_subscription(
            String, "/real_pick/command", self.cb_command, 10, callback_group=self.cbg
        )
        self.sub_scara_state = self.create_subscription(
            String, "/scara/state", self.cb_scara_state, 10, callback_group=self.cbg
        )
        self.sub_odom = self.create_subscription(
            Odometry, "/odom", self.cb_odom, 20, callback_group=self.cbg
        )

        # Services nhanh cho 4 kệ thực tế (Kệ IN & Kệ Lưu Kho: T1/T2; Kệ OUT 1 & OUT 2: chỉ 1 tầng T1)
        self._quick_services = []
        for shelf in ("ke_in", "ke_1", "ke_out_1", "ke_out_2"):
            max_t = REAL_SHELF_MAX_TIERS.get(shelf, 1)
            for tier in range(1, max_t + 1):
                srv_name = f"/real_pick/{shelf}_t{tier}"
                self._quick_services.append(
                    self.create_service(
                        Trigger,
                        srv_name,
                        self._make_quick_pick_cb(shelf, tier),
                        callback_group=self.cbg,
                    )
                )
        self.srv_home = self.create_service(
            Trigger, "/real_pick/go_home", self.srv_cb_go_home, callback_group=self.cbg
        )
        self.srv_cancel = self.create_service(
            Trigger, "/real_pick/cancel", self.srv_cb_cancel, callback_group=self.cbg
        )

        self._publish_status("IDLE", "Sẵn sàng nhận lệnh lấy hàng T1/T2 trên kệ thực tế (không dùng Camera/ArUco).")
        self.get_logger().info(
            f"RealShelfPickNode sẵn sàng! Đã nạp {len(self.tags_db)} tọa độ kệ thực tế từ {self.shelves_file}."
        )

    def _load_real_shelves(self) -> Dict[int, Dict[str, Any]]:
        if not os.path.isfile(self.shelves_file):
            self.get_logger().warn(f"Không tìm thấy {self.shelves_file}, dùng tọa độ mặc định.")
            return {}
        try:
            with open(self.shelves_file, "r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
            return {int(k): v for k, v in (raw.get("tags") or {}).items()}
        except Exception as e:
            self.get_logger().error(f"Lỗi đọc {self.shelves_file}: {e}")
            return {}

    def resolve_shelf_pose(self, shelf_key: str, col: int = 1) -> Tuple[Optional[float], Optional[float], Optional[float], str]:
        sk = SHELF_ALIASES.get(shelf_key.strip().lower())
        if not sk:
            return None, None, None, f"Kệ không hợp lệ: {shelf_key}"
        if sk == "home":
            tp = (self.tags_db.get(45) or self.tags_db.get(21) or {}).get("target_pose") or {}
            return float(tp.get("x", 0.0)), float(tp.get("y", 0.0)), float(tp.get("yaw", 0.0)), "Trạm HOME"
        cols_map = REAL_SHELF_TAGS[sk]
        col_c = max(1, min(len(cols_map), int(col)))
        tid = cols_map[col_c]
        return self.resolve_tag_pose(tid)

    def resolve_tag_pose(self, tag_id: int) -> Tuple[Optional[float], Optional[float], Optional[float], str]:
        entry = self.tags_db.get(int(tag_id))
        if not entry or "target_pose" not in entry:
            return None, None, None, f"Không tìm thấy Tag #{tag_id} trong {self.shelves_file}"
        tp = entry["target_pose"]
        name = str(entry.get("name", f"Tag #{tag_id}"))
        return float(tp["x"]), float(tp["y"]), float(tp["yaw"]), f"{name} (Tag #{tag_id})"

    def cb_scara_state(self, msg: String):
        try:
            self.scara_state = json.loads(msg.data)
        except Exception:
            pass

    def cb_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.odom_lock:
            self.odom_pose = (float(p.x), float(p.y), float(yaw))
            self.last_odom_time = time.monotonic()

    def _drive_straight_distance(self, dist_m: float, speed_mps: Optional[float] = None) -> Tuple[bool, str]:
        """Tiến thẳng (+dist_m) hoặc lùi thẳng (-dist_m) chính xác theo /odom (fallback theo thời gian nếu không có /odom)."""
        if not self.use_nav2 or abs(dist_m) < 0.002:
            return True, "Bỏ qua tiến/lùi"
        spd = max(0.06, abs(float(speed_mps if speed_mps is not None else self.approach_speed_mps)))
        sign = 1.0 if dist_m > 0.0 else -1.0
        target_abs = abs(dist_m)
        vx = sign * spd

        with self.odom_lock:
            has_odom = (time.monotonic() - self.last_odom_time) < 0.6
            ox0, oy0, oyaw0 = self.odom_pose

        tw = Twist()
        tw.linear.x = vx
        t0 = time.monotonic()
        max_dur = (target_abs / spd) + (2.5 if has_odom else 0.0)
        measured = 0.0

        while (time.monotonic() - t0) < max_dur:
            if self.cancel_event.is_set():
                for _ in range(4):
                    self.pub_cmd_vel.publish(Twist())
                    time.sleep(0.03)
                return False, "Đã hủy khi xe tiến/lùi"
            if has_odom:
                with self.odom_lock:
                    ox, oy, _ = self.odom_pose
                proj = (ox - ox0) * math.cos(oyaw0) + (oy - oy0) * math.sin(oyaw0)
                measured = sign * proj
                if measured >= max(0.0, target_abs - 0.004):
                    break
            else:
                measured = (time.monotonic() - t0) * spd
            self.pub_cmd_vel.publish(tw)
            time.sleep(0.04)

        for _ in range(5):
            self.pub_cmd_vel.publish(Twist())
            time.sleep(0.04)
        time.sleep(0.35)
        action_lbl = "tiến vào" if dist_m > 0 else "lùi ra"
        return True, f"Đã {action_lbl} {measured * 100.0:.1f}cm"

    def _publish_status(self, state: str, message: str, extra: Optional[Dict[str, Any]] = None):
        payload: Dict[str, Any] = {
            "state": state,
            "message": message,
            "busy": self.is_busy,
            "timestamp": round(time.time(), 2),
        }
        if extra:
            payload.update(extra)
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.pub_status.publish(out)
        self.get_logger().info(f"[{state}] {message}")

    def _call_trigger_client(self, cli, label: str, timeout_sec: float) -> Tuple[bool, str]:
        if not cli.wait_for_service(timeout_sec=3.0):
            return False, f"Không thấy service {label} (hãy chắc chắn scara_arm_node đang chạy!)."
        fut = cli.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout_sec
        while not fut.done() and time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False, f"Đã hủy khi đang chạy {label}"
            time.sleep(0.08)
        if not fut.done():
            return False, f"Quá thời gian chờ {label} ({timeout_sec:.0f}s)"
        res = fut.result()
        if res is None:
            return False, f"Service {label} không trả về kết quả"
        return bool(res.success), str(res.message)

    def _navigate_to_pose(self, x: float, y: float, yaw: float, desc: str) -> Tuple[bool, str]:
        if not self.use_nav2:
            self.get_logger().info(f"use_nav2=false -> Bỏ qua di chuyển Nav2 tới {desc} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°).")
            return True, "Bỏ qua Nav2 (chế độ test tay)"

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return False, "Nav2 /navigate_to_pose chưa sẵn sàng!"

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self._publish_status(
            "NAVIGATING",
            f"Nav2 đang di chuyển tới {desc} (x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.0f}°)...",
        )
        gh_fut = self.nav_client.send_goal_async(goal)
        t0 = time.monotonic()
        while not gh_fut.done() and (time.monotonic() - t0) < 8.0:
            if self.cancel_event.is_set():
                return False, "Đã hủy trước khi gửi goal Nav2"
            time.sleep(0.05)
        if not gh_fut.done():
            return False, "Timeout gửi goal tới /navigate_to_pose"
        gh = gh_fut.result()
        if not gh or not gh.accepted:
            return False, f"Nav2 từ chối điểm đến {desc}"
        self._active_nav_gh = gh

        res_fut = gh.get_result_async()
        while (time.monotonic() - t0) < self.nav_timeout:
            if self.cancel_event.is_set():
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                self._active_nav_gh = None
                self.pub_cmd_vel.publish(Twist())
                return False, "Đã hủy di chuyển Nav2"
            if res_fut.done():
                self._active_nav_gh = None
                res = res_fut.result()
                st = getattr(res, "status", -1)
                if st == GoalStatus.STATUS_SUCCEEDED:
                    self.pub_cmd_vel.publish(Twist())
                    return True, f"Đã tới {desc}"
                return False, f"Nav2 dừng với mã trạng thái {st}"
            time.sleep(0.1)

        try:
            gh.cancel_goal_async()
        except Exception:
            pass
        self._active_nav_gh = None
        self.pub_cmd_vel.publish(Twist())
        return False, f"Timeout di chuyển Nav2 tới {desc}"

    def _ensure_arm_homed_if_needed(self) -> Tuple[bool, str]:
        if not self.home_arm_before_drive:
            return True, "Bỏ qua kiểm tra HOME tay"
        homed_map = self.scara_state.get("homed") if isinstance(self.scara_state, dict) else None
        if isinstance(homed_map, dict) and homed_map.get("x") and homed_map.get("y") and homed_map.get("z"):
            return True, "Tay SCARA đã HOME sẵn"
        self._publish_status("HOMING_ARM", "Đưa cánh tay SCARA về HOME an toàn trước khi xe chạy...")
        return self._call_trigger_client(self.cli_scara_home, "/scara/home", self.arm_timeout)

    def cancel_active_mission(self) -> Tuple[bool, str]:
        self.cancel_event.set()
        if self._active_nav_gh is not None:
            try:
                self._active_nav_gh.cancel_goal_async()
            except Exception:
                pass
            self._active_nav_gh = None
        self.pub_cmd_vel.publish(Twist())
        if self.cli_scara_stop.wait_for_service(timeout_sec=0.5):
            self.cli_scara_stop.call_async(Trigger.Request())
        self._publish_status("CANCELLED", "🛑 Đã hủy điều hướng Nav2 và gửi dừng khẩn cấp tới SCARA.")
        return True, "Đã hủy nhiệm vụ và dừng khẩn cấp."

    def execute_pick_mission(
        self,
        target_x: float,
        target_y: float,
        target_yaw: float,
        target_desc: str,
        tier: int,
        return_home: bool = True,
        place_target: Optional[Tuple[float, float, float, str, int]] = None,
    ) -> Tuple[bool, str]:
        t_num = 2 if int(tier) == 2 else 1
        if not self.mission_lock.acquire(blocking=False):
            return False, "Đang có nhiệm vụ chạy! Gửi 'stop' hoặc gọi /real_pick/cancel để hủy trước."

        self.cancel_event.clear()
        self.is_busy = True
        try:
            # 1. Đảm bảo tay SCARA đã HOME gọn trước khi xe chạy
            ok_h, msg_h = self._ensure_arm_homed_if_needed()
            if not ok_h:
                self._publish_status("FAILED", f"Không thể HOME tay trước khi chạy: {msg_h}")
                return False, msg_h

            # 2. Nav2 chạy tới đúng kệ thực tế (KHÔNG dùng Camera/ArUco)
            ok_nav, msg_nav = self._navigate_to_pose(target_x, target_y, target_yaw, target_desc)
            if not ok_nav:
                self._publish_status("FAILED", msg_nav)
                return False, msg_nav

            # 3. Chu trình GẮP HÀNG: Duỗi tay -> Xe tiến vào 5cm -> Gắp vật -> Xe lùi lại 5cm -> Thu tay về HOME
            if self.settle_sec > 0.0:
                time.sleep(self.settle_sec)
            if self.cancel_event.is_set():
                return False, "Đã hủy trước khi gắp."

            ext_pick_cli = self.cli_scara_extend_pick_t2 if t_num == 2 else self.cli_scara_extend_pick_t1
            grip_cli = self.cli_scara_grip_t2 if t_num == 2 else self.cli_scara_grip_t1
            app_cm = self.approach_distance_m * 100.0

            self._publish_status(f"EXTENDING_PICK_T{t_num}", f"Đã tới {target_desc} -> Bước 1: Duỗi tay ra (T{t_num}, mở kẹp sẵn)...")
            ok_ep, msg_ep = self._call_trigger_client(ext_pick_cli, f"/scara/extend_pick_t{t_num}", self.arm_timeout)
            if not ok_ep:
                self._publish_status("FAILED", f"Duỗi tay lấy T{t_num} thất bại: {msg_ep}")
                return False, msg_ep

            if self.approach_distance_m >= 0.002 and self.use_nav2:
                self._publish_status("APPROACHING_SRC", f"Bước 2: Xe tiến thẳng vào {app_cm:.1f}cm để đưa vật vào kẹp...")
                ok_in, msg_in = self._drive_straight_distance(+self.approach_distance_m)
                if not ok_in:
                    self._publish_status("FAILED", msg_in)
                    return False, msg_in

            self._publish_status(f"GRIPPING_T{t_num}", f"Bước 3: Đóng kẹp gắp vật tại {target_desc} (T{t_num})...")
            ok_gr, msg_gr = self._call_trigger_client(grip_cli, f"/scara/grip_t{t_num}", self.arm_timeout)
            if not ok_gr:
                self._publish_status("FAILED", f"Gắp vật T{t_num} thất bại: {msg_gr}")
                return False, msg_gr

            if self.approach_distance_m >= 0.002 and self.use_nav2:
                self._publish_status("RETREATING_SRC", f"Bước 4: Xe lùi thẳng ra {app_cm:.1f}cm rút hàng khỏi kệ...")
                ok_out, msg_out = self._drive_straight_distance(-self.approach_distance_m)
                if not ok_out:
                    self._publish_status("FAILED", msg_out)
                    return False, msg_out

            self._publish_status("RETRACTING_HOME", "Bước 5: Thu tay SCARA về HOME an toàn (giữ chặt hàng)...")
            ok_ret, msg_ret = self._call_trigger_client(self.cli_scara_retract_home, "/scara/retract_home", self.arm_timeout)
            if not ok_ret:
                self._publish_status("FAILED", f"Thu tay về HOME thất bại: {msg_ret}")
                return False, msg_ret

            # 4. Nếu có kệ đích (trả hàng): Chạy tới kệ đích -> Lùi ra 10cm -> Duỗi tay -> Tiến lên 20cm -> Thả vật -> Lùi thoát 15cm -> Thu tay HOME
            if place_target is not None:
                dx, dy, dyaw, ddesc, dtier = place_target
                dt_num = 2 if int(dtier) == 2 else 1
                ok_dnav, msg_dnav = self._navigate_to_pose(dx, dy, dyaw, ddesc)
                if not ok_dnav:
                    self._publish_status("FAILED", f"Lỗi mang hàng tới {ddesc}: {msg_dnav}")
                    return False, msg_dnav
                if self.settle_sec > 0.0:
                    time.sleep(self.settle_sec)

                ext_place_cli = self.cli_scara_extend_place_t2 if dt_num == 2 else self.cli_scara_extend_place_t1
                rel_cli = self.cli_scara_release_t2 if dt_num == 2 else self.cli_scara_release_t1

                if self.use_nav2:
                    self._publish_status("PRE_RETREATING_DST", f"Đã tới {ddesc} -> Xe lùi ra 10.0cm trước khi duỗi cánh tay...")
                    ok_pre, msg_pre = self._drive_straight_distance(-0.10)
                    if not ok_pre:
                        self._publish_status("FAILED", msg_pre)
                        return False, msg_pre

                self._publish_status(f"EXTENDING_PLACE_T{dt_num}", f"Duỗi cánh tay mang hàng ra tại {ddesc} (T{dt_num})...")
                ok_epl, msg_epl = self._call_trigger_client(ext_place_cli, f"/scara/extend_place_t{dt_num}", self.arm_timeout)
                if not ok_epl:
                    self._publish_status("FAILED", f"Duỗi tay đặt T{dt_num} thất bại: {msg_epl}")
                    return False, msg_epl

                if self.use_nav2:
                    place_adv_m = 0.10 + max(0.0, self.approach_distance_m - 0.015)
                    self._publish_status("APPROACHING_DST", f"Xe tiến chậm {place_adv_m*100:.1f}cm đặt hàng gọn vào kệ đích...")
                    ok_din, msg_din = self._drive_straight_distance(+place_adv_m)
                    if not ok_din:
                        self._publish_status("FAILED", msg_din)
                        return False, msg_din

                self._publish_status(f"RELEASING_T{dt_num}", f"Đặt & mở kẹp thả vật vào {ddesc} (T{dt_num})...")
                ok_rl, msg_rl = self._call_trigger_client(rel_cli, f"/scara/release_t{dt_num}", self.arm_timeout)
                if not ok_rl:
                    self._publish_status("FAILED", f"Thả vật T{dt_num} thất bại: {msg_rl}")
                    return False, msg_rl

                if self.use_nav2:
                    place_ret_m = max(0.14, 0.10 + max(0.0, self.approach_distance_m - 0.015))
                    self._publish_status("RETREATING_DST", f"Xe lùi thẳng ra {place_ret_m*100:.1f}cm rút kẹp thoát khỏi hàng & kệ...")
                    ok_dout, msg_dout = self._drive_straight_distance(-place_ret_m)
                    if not ok_dout:
                        self._publish_status("FAILED", msg_dout)
                        return False, msg_dout

                self._publish_status("RETRACTING_HOME", "Thu tay SCARA về HOME an toàn sau khi trả hàng...")
                ok_ret2, msg_ret2 = self._call_trigger_client(self.cli_scara_retract_home, "/scara/retract_home", self.arm_timeout)
                if not ok_ret2:
                    self._publish_status("FAILED", f"Thu tay về HOME sau đặt thất bại: {msg_ret2}")
                    return False, msg_ret2

            # 5. Quay về HOME (0, 0, 0) nếu yêu cầu
            if return_home and not self.cancel_event.is_set():
                hx, hy, hyaw, hdesc = self.resolve_shelf_pose("home", 2)
                ok_home, msg_home = self._navigate_to_pose(hx or 0.0, hy or 0.0, hyaw or 0.0, hdesc)
                if not ok_home:
                    self._publish_status("FAILED", f"Đã lấy hàng xong nhưng về HOME lỗi: {msg_home}")
                    return False, msg_home

            done_msg = f"✅ Hoàn tất lấy hàng T{t_num} tại {target_desc}" + (
                f" -> đặt tại {place_target[3]}" if place_target else ""
            ) + (" & đã về HOME!" if return_home else "!")
            self._publish_status("DONE", done_msg)
            return True, done_msg
        finally:
            self.is_busy = False
            self.mission_lock.release()

    def _parse_single_spec(self, spec: str) -> Tuple[Optional[float], Optional[float], Optional[float], str, int]:
        """Parse 'ke_in_1:c2:t1' | 'tag:1:t2' | 'pose:1.17,0.40,-90:t1' -> (x, y, yaw, desc, tier)."""
        parts = [p.strip() for p in spec.replace(" ", ":").split(":") if p.strip()]
        if not parts:
            return None, None, None, "Lệnh rỗng", 1
        head = parts[0].lower()
        tier = 1
        for p in parts[1:]:
            pl = p.lower()
            if pl in ("t1", "1") and pl.startswith("t"):
                tier = 1
            elif pl in ("t2", "2") and pl.startswith("t"):
                tier = 2

        if head == "pose" and len(parts) >= 2:
            coords = [float(v) for v in parts[1].split(",")]
            if len(coords) < 2:
                return None, None, None, "Sai định dạng pose:x,y,yaw_deg:t1", 1
            x, y = coords[0], coords[1]
            yaw_deg = coords[2] if len(coords) >= 3 else 0.0
            yaw = math.radians(yaw_deg)
            return x, y, yaw, f"Tọa độ ({x:.2f}, {y:.2f}, {yaw_deg:.0f}°)", tier

        if head == "tag" and len(parts) >= 2:
            tid = int(parts[1])
            x, y, yaw, desc = self.resolve_tag_pose(tid)
            return x, y, yaw, desc, tier

        col = self.default_col
        for p in parts[1:]:
            pl = p.lower()
            if pl.startswith("c") and pl[1:].isdigit():
                col = int(pl[1:])
            elif pl.isdigit() and len(parts) == 3:
                pass
        if len(parts) == 3 and parts[1].isdigit() and parts[2].isdigit():
            col = int(parts[1])
            tier = int(parts[2])

        x, y, yaw, desc = self.resolve_shelf_pose(head, col)
        return x, y, yaw, desc, tier

    def cb_command(self, msg: String):
        raw = str(msg.data or "").strip()
        if not raw:
            return
        low = raw.lower()
        if low in ("stop", "cancel", "!"):
            self.cancel_active_mission()
            return
        if low == "home":
            def _go_home():
                if not self.mission_lock.acquire(blocking=False):
                    return
                self.cancel_event.clear()
                self.is_busy = True
                try:
                    hx, hy, hyaw, hdesc = self.resolve_shelf_pose("home", 2)
                    ok, info = self._navigate_to_pose(hx or 0.0, hy or 0.0, hyaw or 0.0, hdesc)
                    self._publish_status("DONE" if ok else "FAILED", info)
                finally:
                    self.is_busy = False
                    self.mission_lock.release()
            threading.Thread(target=_go_home, daemon=True).start()
            return

        return_home = self.default_return_home
        clean = raw
        if ":nohome" in low or " nohome" in low:
            return_home = False
            clean = clean.replace(":nohome", "").replace(":NOHOME", "").replace(" nohome", "").strip()

        place_target = None
        if clean.lower().startswith("pick_and_place:"):
            body = clean.split(":", 1)[1].strip()
            if "->" not in body:
                self._publish_status("FAILED", "Sai định dạng pick_and_place:src->dst")
                return
            src_s, dst_s = [s.strip() for s in body.split("->", 1)]
            sx, sy, syaw, sdesc, stier = self._parse_single_spec(src_s)
            dx, dy, dyaw, ddesc, dtier = self._parse_single_spec(dst_s)
            if sx is None or dx is None:
                self._publish_status("FAILED", f"Không giải mã được kệ: {sdesc} / {ddesc}")
                return
            place_target = (dx, dy, dyaw, ddesc, dtier)
        else:
            sx, sy, syaw, sdesc, stier = self._parse_single_spec(clean)
            if sx is None:
                self._publish_status("FAILED", f"Lệnh không hợp lệ '{raw}': {sdesc}")
                return

        threading.Thread(
            target=self.execute_pick_mission,
            args=(sx, sy, syaw, sdesc, stier, return_home, place_target),
            daemon=True,
        ).start()

    def _make_quick_pick_cb(self, shelf: str, tier: int):
        def _cb(_req, res):
            x, y, yaw, desc = self.resolve_shelf_pose(shelf, self.default_col)
            if x is None:
                res.success = False
                res.message = desc
                return res
            ok, msg = self.execute_pick_mission(x, y, yaw, desc, tier, return_home=self.default_return_home)
            res.success = ok
            res.message = msg
            return res
        return _cb

    def srv_cb_go_home(self, _req, res):
        if not self.mission_lock.acquire(blocking=False):
            res.success = False
            res.message = "Đang có nhiệm vụ khác chạy."
            return res
        self.cancel_event.clear()
        self.is_busy = True
        try:
            hx, hy, hyaw, hdesc = self.resolve_shelf_pose("home", 2)
            ok, info = self._navigate_to_pose(hx or 0.0, hy or 0.0, hyaw or 0.0, hdesc)
            res.success = ok
            res.message = info
            return res
        finally:
            self.is_busy = False
            self.mission_lock.release()

    def srv_cb_cancel(self, _req, res):
        ok, msg = self.cancel_active_mission()
        res.success = ok
        res.message = msg
        return res


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--shelf", type=str, default="")
    parser.add_argument("--col", type=int, default=2)
    parser.add_argument("--tier", type=int, default=1, choices=[1, 2])
    parser.add_argument("--tag", type=int, default=-1)
    parser.add_argument("--pose", nargs=3, type=float, default=None, metavar=("X", "Y", "YAW_DEG"))
    parser.add_argument("--no-home", action="store_true")
    parser.add_argument("--no-nav", action="store_true")
    cli_args, ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])

    rclpy.init(args=ros_args)
    node = RealShelfPickNode()
    if cli_args.no_nav:
        node.use_nav2 = False

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    is_oneshot = bool(cli_args.shelf or cli_args.tag >= 0 or cli_args.pose is not None)
    if is_oneshot:
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            time.sleep(0.5)
            if cli_args.pose is not None:
                x, y, yaw_deg = cli_args.pose
                yaw = math.radians(yaw_deg)
                desc = f"Tọa độ thực ({x:.2f}, {y:.2f}, {yaw_deg:.0f}°)"
            elif cli_args.tag >= 0:
                x, y, yaw, desc = node.resolve_tag_pose(cli_args.tag)
            else:
                x, y, yaw, desc = node.resolve_shelf_pose(cli_args.shelf, cli_args.col)

            if x is None:
                node.get_logger().error(desc)
                sys.exit(2)

            ok, msg = node.execute_pick_mission(
                x, y, yaw, desc, cli_args.tier, return_home=(not cli_args.no_home)
            )
            print(msg)
            sys.exit(0 if ok else 1)
        except KeyboardInterrupt:
            node.cancel_active_mission()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()

