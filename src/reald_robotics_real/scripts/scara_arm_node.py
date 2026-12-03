#!/usr/bin/env python3
"""scara_arm_node.py – ROS 2 Node điều khiển cánh tay SCARA 3 trục (Arduino Mega 2560 + RAMPS 1.6).

Tương thích 100% giao thức Serial 115200 baud của firmware datn.ino:
  - Gắp hàng : t1 (Tầng 1: Z=120mm, GAP_X=108.39°, GAP_Y=53.13°, nhấc 8mm, tự homing X->Y->Z -> OK GAP XONG)
               t2 (Tầng 2: Z lên Z-MAX, GAP_X=108.39°, GAP_Y=53.13°, gắp, tự homing X->Y->Z -> OK GAP XONG)
  - Homing   : h (Z -> X -> Y) | hx | hy | hz
  - Khớp     : x45 y30 z10 | r x5 y-3 z2        (X, Y: độ; Z: mm)
  - Descartes: m x120 y60 z10 | mr x10 y-5 | f | k
  - Servo kẹp: go (mở = 70°) | gc (đóng = 160°) | g<góc>
  - An toàn  : ! (dừng khẩn cấp + hủy chuỗi T1/T2 & homing) | e / d | p | l

LƯU Ý AN TOÀN QUAN TRỌNG VỚI datn.ino:
  Trong hàm runAxis() của datn.ino (dùng cho homing và zLenMax ở T2), BẤT KỲ ký tự nào khác
  '\\r'/'\\n' gửi qua Serial đều hủy hành trình ngay lập tức. Vì vậy node TUYỆT ĐỐI tạm dừng
  poll p/l trong suốt lúc homing / T1 / T2 / di chuyển cho tới khi nhận OK HOME ALL / OK GAP XONG / DONE.

ROS 2 Services (std_srvs/srv/Trigger):
  - /scara/home         : Về HOME cả 3 trục (Z -> X -> Y)
  - /scara/home_x       : Về HOME trục X
  - /scara/home_y       : Về HOME trục Y
  - /scara/home_z       : Về HOME trục Z
  - /scara/pick_t1      : Chạy chuỗi T1 lấy hàng Tầng 1 (tự HOME trước nếu chưa HOME)
  - /scara/pick_t2      : Chạy chuỗi T2 lấy hàng Tầng 2 (tự HOME trước nếu chưa HOME)
  - /scara/place_t1     : Đặt hàng lên Tầng 1 theo đúng tọa độ T1 trong datn.ino
  - /scara/place_t2     : Đặt hàng lên Tầng 2 theo đúng tọa độ T2 trong datn.ino
  - /scara/stop         : Dừng khẩn cấp ngay lập tức
  - /scara/get_limits   : Đọc 4 công tắc hành trình (X, Y, Z, ZMAX)
  - /scara/get_position : Đọc vị trí khớp & Descartes (p, f)
  - /scara/enable       : Bật driver stepper (e)
  - /scara/disable      : Tắt driver stepper (d)
  - /scara/gripper_open : Mở kẹp (go)
  - /scara/gripper_close: Đóng kẹp (gc)

ROS 2 Topics:
  - Sub /arm/command      (std_msgs/String)       : t1 | t2 | pick_t1 | pick_t2 | pick_slot:<tag>:<tier> |
                                                    place_t1 | place_t2 | place:<tag>:<tier> |
                                                    home | h | hx | hy | hz | stop | ! | open | close | lệnh gốc
  - Sub /scara/raw_cmd    (std_msgs/String)       : Gửi thẳng chuỗi lệnh xuống Arduino Mega 2560
  - Pub /arm/status       (std_msgs/String)       : READY | HOMING:* | HOMED | PICKING:T1/T2 | PICKED:T1/T2 |
                                                    PLACING:T1/T2 | PLACED:T1/T2 | MOVING | IDLE | STOPPED | ERROR:*
  - Pub /scara/serial_rx  (std_msgs/String)       : Mọi dòng phản hồi trực tiếp từ Arduino
  - Pub /scara/state      (std_msgs/String, JSON) : Trạng thái đầy đủ (kết nối, khớp, homed, công tắc, giữ hộp)
  - Pub /scara/joint_states (sensor_msgs/JointState): elevator_joint (m), shoulder_joint (rad), elbow_joint (rad)
"""

import glob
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
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

try:
    import serial
except ImportError:
    serial = None


RE_POS = re.compile(
    r"POS\s+X=([-\d.]+)\s+Y=([-\d.]+)\s+Z=([-\d.]+)\s*\|\s*"
    r"STEPS\s+X=([-\d]+)\s+Y=([-\d]+)\s+Z=([-\d]+)\s*\|\s*"
    r"HOMED\s+X=(\d+)\s+Y=(\d+)\s+Z=(\d+)(?:\s*\|\s*COUPLING\s+([-\d]+))?"
)
RE_LIM = re.compile(r"LIM\s+X=(\d+)\s+Y=(\d+)\s+Z=(\d+)\s+ZMAX=(\d+)")
RE_CART = re.compile(r"CART\s+X=([-\d.]+)\s+Y=([-\d.]+)\s+Z=([-\d.]+)")
RE_ZMAX = re.compile(r"OK\s+Z-MAX,\s*Z=([-\d.]+)")
RE_BUOC = re.compile(r"^BUOC\s+(\d+)")


def _find_datn_ino_path(requested: str = "") -> str:
    candidates = []
    if requested:
        candidates.append(requested)
    candidates.extend([
        os.path.expanduser("~/RB_warehouse_ws/datn.ino"),
        f"{_WS_ROOT}/src/reald_robotics_real/config/datn.ino",
    ])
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
    """Đọc chính xác tọa độ T1, T2, THU_X/Y, GAP_X/Y, Z_T1, NHAC, HOME_MAX_TRAVEL[2], GRIP từ datn.ino."""
    cfg: Dict[str, Any] = {
        "source_file": "",
        "thu_x_deg": 0.0,
        "thu_y_deg": 0.0,
        "gap_x_deg": 93.39,
        "gap_y_deg": 61.36,
        "z_t1_mm": 120.0,
        "z_t1_lift_mm": 8.0,
        "t2_uses_zmax": True,
        "z_t2_mm": 250.0,
        "z_max_travel_mm": 1500.0,
        "grip_open_deg": 70,
        "grip_close_deg": 160,
        "grip_step_ms": 5,
    }
    if not ino_path or not os.path.isfile(ino_path):
        return cfg

    try:
        raw = open(ino_path, "r", encoding="utf-8", errors="ignore").read()
    except Exception:
        return cfg

    # Bỏ comment // và /* ... */ để tránh bắt nhầm số trong chú thích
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
        elif m_zt2:
            cfg["t2_uses_zmax"] = False
            cfg["z_t2_mm"] = float(m_zt2.group(1))
    elif m_zt2:
        cfg["t2_uses_zmax"] = False
        cfg["z_t2_mm"] = float(m_zt2.group(1))

    return cfg


class ScaraArmNode(Node):
    """Node cầu nối ROS 2 <-> Arduino Mega 2560 SCARA Arm (hỗ trợ đầy đủ T1, T2 trong datn.ino)."""

    def __init__(self):
        super().__init__("scara_arm_node")
        self.cbg = ReentrantCallbackGroup()

        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("exclude_ports", "")
        self.declare_parameter("auto_home", False)
        self.declare_parameter("auto_home_before_pick", True)
        self.declare_parameter("home_timeout_sec", 90.0)
        self.declare_parameter("pick_timeout_sec", 120.0)
        self.declare_parameter("move_timeout_sec", 45.0)
        self.declare_parameter("poll_rate_hz", 1.0)
        self.declare_parameter("boot_wait_sec", 2.3)

        # Tự động nạp tọa độ chuẩn T1/T2 trực tiếp từ file Arduino datn.ino (có thể ghi đè qua ROS param)
        self.declare_parameter("datn_ino_path", "")
        ino_path = _find_datn_ino_path(str(self.get_parameter("datn_ino_path").value).strip())
        ino_cfg = _parse_datn_ino_constants(ino_path)
        self.datn_ino_source = ino_cfg["source_file"]
        self.t2_uses_zmax = bool(ino_cfg["t2_uses_zmax"])
        self.grip_open_deg = int(ino_cfg["grip_open_deg"])
        self.grip_close_deg = int(ino_cfg["grip_close_deg"])
        self.grip_step_ms = int(ino_cfg["grip_step_ms"])
        grip_move_sec = abs(self.grip_close_deg - self.grip_open_deg) * max(1, self.grip_step_ms) / 1000.0
        self.grip_settle_sec = max(0.65, grip_move_sec + 0.30)

        self.declare_parameter("gap_x_deg", float(ino_cfg["gap_x_deg"]))
        self.declare_parameter("gap_y_deg", float(ino_cfg["gap_y_deg"]))
        self.declare_parameter("thu_x_deg", float(ino_cfg["thu_x_deg"]))
        self.declare_parameter("thu_y_deg", float(ino_cfg["thu_y_deg"]))
        self.declare_parameter("z_t1_mm", float(ino_cfg["z_t1_mm"]))
        self.declare_parameter("z_t1_lift_mm", float(ino_cfg["z_t1_lift_mm"]))
        self.declare_parameter("z_t1_place_lift_mm", 20.0)  # Nâng cao +20mm (+2cm) khi trả hàng T1 tránh đáy hộp chạm mép kệ
        self.declare_parameter("z_t2_mm", float(ino_cfg["z_t2_mm"]))
        self.declare_parameter("z_max_travel_mm", float(ino_cfg["z_max_travel_mm"]))

        self.req_port = str(self.get_parameter("serial_port").value).strip()
        self.baud = int(self.get_parameter("baud_rate").value)
        excl_raw = str(self.get_parameter("exclude_ports").value).strip()
        self.exclude_ports = {
            os.path.realpath(p.strip())
            for p in excl_raw.split(",")
            if p.strip() and os.path.exists(p.strip())
        }
        self.auto_home = bool(self.get_parameter("auto_home").value)
        self.auto_home_before_pick = bool(self.get_parameter("auto_home_before_pick").value)
        self.home_timeout = float(self.get_parameter("home_timeout_sec").value)
        self.pick_timeout = float(self.get_parameter("pick_timeout_sec").value)
        self.move_timeout = float(self.get_parameter("move_timeout_sec").value)
        self.poll_rate_hz = max(0.0, float(self.get_parameter("poll_rate_hz").value))
        self.boot_wait_sec = float(self.get_parameter("boot_wait_sec").value)

        self.gap_x_deg = float(self.get_parameter("gap_x_deg").value)
        self.gap_y_deg = float(self.get_parameter("gap_y_deg").value)
        self.thu_x_deg = float(self.get_parameter("thu_x_deg").value)
        self.thu_y_deg = float(self.get_parameter("thu_y_deg").value)
        self.z_t1_mm = float(self.get_parameter("z_t1_mm").value)
        self.z_t1_lift_mm = float(self.get_parameter("z_t1_lift_mm").value)
        self.z_t1_place_lift_mm = max(0.0, float(self.get_parameter("z_t1_place_lift_mm").value))
        self.z_t2_mm = float(self.get_parameter("z_t2_mm").value)
        self.z_max_travel_mm = float(self.get_parameter("z_max_travel_mm").value)
        self.last_zmax_mm: Optional[float] = None

        # Trạng thái phần cứng
        self.ser: Optional[Any] = None
        self.active_port: str = ""
        self.serial_lock = threading.Lock()
        self.op_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.rx_cond = threading.Condition()
        self.rx_lines: List[Tuple[int, str]] = []
        self.rx_seq = 0

        self.is_connected = False
        self.is_homing = False
        self.is_picking = False
        self.is_moving = False
        self.holding_box = False
        self.active_tier = 0
        self.status_text = "DISCONNECTED"
        self.joint_deg_mm = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.steps = {"x": 0, "y": 0, "z": 0}
        self.homed = {"x": False, "y": False, "z": False}
        self.limits = {"x": 0, "y": 0, "z": 0, "zmax": 0}
        self.cart_mm = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.coupling_yx = 0
        self.last_error = ""

        # Publishers
        self.pub_status = self.create_publisher(String, "/arm/status", 10)
        self.pub_rx = self.create_publisher(String, "/scara/serial_rx", 50)
        self.pub_state = self.create_publisher(String, "/scara/state", 10)
        self.pub_joints = self.create_publisher(JointState, "/scara/joint_states", 10)

        # Subscribers
        self.sub_arm_cmd = self.create_subscription(
            String, "/arm/command", self.cb_arm_command, 10, callback_group=self.cbg
        )
        self.sub_raw_cmd = self.create_subscription(
            String, "/scara/raw_cmd", self.cb_raw_command, 10, callback_group=self.cbg
        )

        # Services
        self.srv_home = self.create_service(
            Trigger, "/scara/home", self.srv_cb_home_all, callback_group=self.cbg
        )
        self.srv_home_x = self.create_service(
            Trigger, "/scara/home_x", lambda req, res: self._srv_home_axis("X", res), callback_group=self.cbg
        )
        self.srv_home_y = self.create_service(
            Trigger, "/scara/home_y", lambda req, res: self._srv_home_axis("Y", res), callback_group=self.cbg
        )
        self.srv_home_z = self.create_service(
            Trigger, "/scara/home_z", lambda req, res: self._srv_home_axis("Z", res), callback_group=self.cbg
        )
        self.srv_pick_t1 = self.create_service(
            Trigger, "/scara/pick_t1", lambda req, res: self._srv_pick_tier(1, res), callback_group=self.cbg
        )
        self.srv_pick_t2 = self.create_service(
            Trigger, "/scara/pick_t2", lambda req, res: self._srv_pick_tier(2, res), callback_group=self.cbg
        )
        self.srv_place_t1 = self.create_service(
            Trigger, "/scara/place_t1", lambda req, res: self._srv_place_tier(1, res), callback_group=self.cbg
        )
        self.srv_place_t2 = self.create_service(
            Trigger, "/scara/place_t2", lambda req, res: self._srv_place_tier(2, res), callback_group=self.cbg
        )
        # Các bước tách rời cho chu trình: Duỗi tay -> Xe tiến 5cm -> Gắp/Thả -> Xe lùi 5cm -> Thu tay HOME
        self.srv_extend_pick_t1 = self.create_service(
            Trigger, "/scara/extend_pick_t1", lambda req, res: self._srv_extend_pick_tier(1, res), callback_group=self.cbg
        )
        self.srv_extend_pick_t2 = self.create_service(
            Trigger, "/scara/extend_pick_t2", lambda req, res: self._srv_extend_pick_tier(2, res), callback_group=self.cbg
        )
        self.srv_grip_t1 = self.create_service(
            Trigger, "/scara/grip_t1", lambda req, res: self._srv_grip_tier(1, res), callback_group=self.cbg
        )
        self.srv_grip_t2 = self.create_service(
            Trigger, "/scara/grip_t2", lambda req, res: self._srv_grip_tier(2, res), callback_group=self.cbg
        )
        self.srv_extend_place_t1 = self.create_service(
            Trigger, "/scara/extend_place_t1", lambda req, res: self._srv_extend_place_tier(1, res), callback_group=self.cbg
        )
        self.srv_extend_place_t2 = self.create_service(
            Trigger, "/scara/extend_place_t2", lambda req, res: self._srv_extend_place_tier(2, res), callback_group=self.cbg
        )
        self.srv_release_t1 = self.create_service(
            Trigger, "/scara/release_t1", lambda req, res: self._srv_release_tier(1, res), callback_group=self.cbg
        )
        self.srv_release_t2 = self.create_service(
            Trigger, "/scara/release_t2", lambda req, res: self._srv_release_tier(2, res), callback_group=self.cbg
        )
        self.srv_retract_home = self.create_service(
            Trigger, "/scara/retract_home", self.srv_cb_retract_home, callback_group=self.cbg
        )
        self.srv_stop = self.create_service(
            Trigger, "/scara/stop", self.srv_cb_stop, callback_group=self.cbg
        )
        self.srv_limits = self.create_service(
            Trigger, "/scara/get_limits", self.srv_cb_get_limits, callback_group=self.cbg
        )
        self.srv_pos = self.create_service(
            Trigger, "/scara/get_position", self.srv_cb_get_position, callback_group=self.cbg
        )
        self.srv_enable = self.create_service(
            Trigger, "/scara/enable", lambda req, res: self._srv_simple_cmd("e", "OK EN", res), callback_group=self.cbg
        )
        self.srv_disable = self.create_service(
            Trigger, "/scara/disable", lambda req, res: self._srv_simple_cmd("d", "OK DIS", res), callback_group=self.cbg
        )
        self.srv_grip_open = self.create_service(
            Trigger, "/scara/gripper_open", lambda req, res: self._srv_simple_cmd("go", "OK MO", res), callback_group=self.cbg
        )
        self.srv_grip_close = self.create_service(
            Trigger, "/scara/gripper_close", lambda req, res: self._srv_simple_cmd("gc", "OK DONG", res), callback_group=self.cbg
        )

        # Kết nối Serial & luồng đọc nền
        self._stop_event = threading.Event()
        self._connect_serial()

        self._reader_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
        self._reader_thread.start()

        if self.poll_rate_hz > 0.0:
            self.poll_timer = self.create_timer(
                1.0 / self.poll_rate_hz, self._poll_timer_cb, callback_group=self.cbg
            )

        if self.auto_home and self.is_connected:
            self.get_logger().info("auto_home=true -> Tự động đưa cánh tay SCARA về HOME (Z -> X -> Y)...")
            threading.Thread(target=self.execute_home, args=("ALL",), daemon=True).start()

        t2_desc = f"Z-MAX (max {self.z_max_travel_mm:.0f}mm)" if self.t2_uses_zmax else f"Z={self.z_t2_mm:.1f}mm"
        self.get_logger().info(
            f"ScaraArmNode sẵn sàng! Port='{self.active_port or self.req_port}', baud={self.baud} | "
            f"Nguồn tọa độ: '{self.datn_ino_source or 'mặc định'}' | "
            f"T1: X={self.gap_x_deg:.2f}°, Y={self.gap_y_deg:.2f}°, Z={self.z_t1_mm:.1f}mm (+{self.z_t1_lift_mm:.1f}mm) | "
            f"T2: X={self.gap_x_deg:.2f}°, Y={self.gap_y_deg:.2f}°, {t2_desc}."
        )

    # ── Quản lý kết nối Serial ───────────────────────────────────────────────
    @staticmethod
    def _get_tty_driver(port: str) -> str:
        try:
            real_tty = os.path.basename(os.path.realpath(port))
            drv_link = f"/sys/class/tty/{real_tty}/device/driver"
            if os.path.exists(drv_link):
                return os.path.basename(os.path.realpath(drv_link)).lower()
        except Exception:
            pass
        return ""

    def _candidate_ports(self) -> List[str]:
        if self.req_port and self.req_port.lower() != "auto":
            return [self.req_port] if os.path.exists(self.req_port) else []
        found = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
        preferred = []
        fallback = []
        for p in found:
            rp = os.path.realpath(p)
            if rp in self.exclude_ports:
                continue
            drv = self._get_tty_driver(rp)
            if "cp210" in drv:
                continue
            if "acm" in drv or "ch34" in drv or "ftdi" in drv:
                preferred.append(p)
            else:
                fallback.append(p)
        return preferred + fallback

    def _connect_serial(self) -> bool:
        if serial is None:
            self.get_logger().error("Chưa cài pyserial! Chạy: pip install pyserial")
            return False

        candidates = self._candidate_ports()
        if not candidates:
            self.get_logger().warn(f"Không tìm thấy cổng Serial Arduino Mega (yêu cầu: {self.req_port}).")
            self._set_status("DISCONNECTED")
            return False

        for port in candidates:
            try:
                ser = serial.Serial(port, self.baud, timeout=0.1)
                self.get_logger().info(
                    f"Đang mở cổng {port} @ {self.baud} baud (chờ Arduino Mega 2560 khởi động {self.boot_wait_sec:.1f}s)..."
                )
                time.sleep(self.boot_wait_sec)
                boot_raw = ser.read(ser.in_waiting or 1024).decode("ascii", errors="ignore")
                for ln in boot_raw.splitlines():
                    ln = ln.strip()
                    if ln:
                        self.get_logger().info(f"[Mega Boot] {ln}")

                ser.reset_input_buffer()
                ser.write(b"l\n")
                time.sleep(0.18)
                ser.write(b"p\n")
                time.sleep(0.22)
                probe = ser.read(ser.in_waiting or 1024).decode("ascii", errors="ignore")
                for ln in probe.splitlines():
                    self._handle_rx_line(ln.strip(), publish=False)

                if "LIM " in probe or "POS " in probe or "SCARA" in boot_raw:
                    with self.serial_lock:
                        self.ser = ser
                        self.active_port = port
                        self.is_connected = True
                    self._set_status("READY")
                    self._publish_state()
                    self.get_logger().info(
                        f"✅ Đã kết nối Arduino Mega 2560 SCARA tại {port} | "
                        f"LIM={self.limits} | HOMED={self.homed}"
                    )
                    return True

                if self.req_port.lower() != "auto":
                    with self.serial_lock:
                        self.ser = ser
                        self.active_port = port
                        self.is_connected = True
                    self._set_status("READY")
                    self.get_logger().warn(
                        f"Đã mở {port} nhưng chưa thấy chuỗi POS/LIM. Kiểm tra firmware datn.ino đã nạp lên Mega 2560 chưa!"
                    )
                    return True

                ser.close()
            except Exception as e:
                self.get_logger().warn(f"Không mở được cổng {port}: {e}")

        self._set_status("DISCONNECTED")
        return False

    def _send_raw_line(self, text: str) -> bool:
        with self.serial_lock:
            if not self.ser or not self.ser.is_open:
                self.is_connected = False
                return False
            try:
                payload = (text.rstrip("\r\n") + "\n").encode("ascii")
                self.ser.write(payload)
                self.ser.flush()
                return True
            except Exception as e:
                self.get_logger().error(f"Lỗi ghi Serial ({self.active_port}): {e}")
                self.is_connected = False
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                return False

    def _serial_reader_loop(self):
        buf = bytearray()
        while not self._stop_event.is_set() and rclpy.ok():
            with self.serial_lock:
                ser_ref = self.ser if (self.ser and self.ser.is_open) else None

            if ser_ref is None:
                time.sleep(1.5)
                if not self._stop_event.is_set():
                    self._connect_serial()
                continue

            try:
                waiting = ser_ref.in_waiting
                chunk = ser_ref.read(waiting if waiting > 0 else 1)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw_line.decode("ascii", errors="ignore").strip()
                    if line:
                        self._handle_rx_line(line, publish=True)
                if len(buf) > 1024:
                    buf.clear()
            except Exception as e:
                self.get_logger().warn(f"Mất kết nối Serial ({self.active_port}): {e}")
                with self.serial_lock:
                    try:
                        if self.ser:
                            self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                    self.is_connected = False
                self._set_status("DISCONNECTED")
                buf.clear()
                time.sleep(1.0)

    def _handle_rx_line(self, line: str, publish: bool = True):
        if not line:
            return

        m_pos = RE_POS.search(line)
        if m_pos:
            with self.state_lock:
                self.joint_deg_mm["x"] = float(m_pos.group(1))
                self.joint_deg_mm["y"] = float(m_pos.group(2))
                self.joint_deg_mm["z"] = float(m_pos.group(3))
                self.steps["x"] = int(m_pos.group(4))
                self.steps["y"] = int(m_pos.group(5))
                self.steps["z"] = int(m_pos.group(6))
                self.homed["x"] = m_pos.group(7) == "1"
                self.homed["y"] = m_pos.group(8) == "1"
                self.homed["z"] = m_pos.group(9) == "1"
                if m_pos.group(10) is not None:
                    self.coupling_yx = int(m_pos.group(10))
        else:
            m_lim = RE_LIM.search(line)
            if m_lim:
                with self.state_lock:
                    self.limits["x"] = int(m_lim.group(1))
                    self.limits["y"] = int(m_lim.group(2))
                    self.limits["z"] = int(m_lim.group(3))
                    self.limits["zmax"] = int(m_lim.group(4))
            else:
                m_cart = RE_CART.search(line)
                if m_cart:
                    with self.state_lock:
                        self.cart_mm["x"] = float(m_cart.group(1))
                        self.cart_mm["y"] = float(m_cart.group(2))
                        self.cart_mm["z"] = float(m_cart.group(3))
                else:
                    m_zmax = RE_ZMAX.search(line)
                    if m_zmax:
                        with self.state_lock:
                            self.last_zmax_mm = float(m_zmax.group(1))
                            self.joint_deg_mm["z"] = self.last_zmax_mm
                    elif line.startswith("HOMING "):
                        if not self.is_picking:
                            self._set_status(f"HOMING:{line.split()[-1]}")
                    elif line == "OK HOME ALL":
                        with self.state_lock:
                            self.homed = {"x": True, "y": True, "z": True}
                            self.joint_deg_mm = {"x": 0.0, "y": 0.0, "z": 0.0}
                            self.is_homing = False
                        if not self.is_picking:
                            self._set_status("HOMED")
                    elif line.startswith("OK HOME "):
                        ax = line.split()[-1].lower()
                        if ax in self.homed:
                            with self.state_lock:
                                self.homed[ax] = True
                                self.joint_deg_mm[ax] = 0.0
                    elif line == "OK GAP XONG":
                        with self.state_lock:
                            self.homed = {"x": True, "y": True, "z": True}
                            self.joint_deg_mm = {"x": 0.0, "y": 0.0, "z": 0.0}
                            self.is_picking = False
                            self.is_moving = False
                            self.holding_box = True
                    elif line == "DONE":
                        with self.state_lock:
                            self.is_moving = False
                            in_seq = self.is_picking
                        if not in_seq:
                            self._set_status("IDLE")
                    elif line == "STOPPED" or line.startswith("ABORT HOME"):
                        with self.state_lock:
                            self.is_homing = False
                            self.is_picking = False
                            self.is_moving = False
                        self._set_status("STOPPED")
                    elif line.startswith("ERR") or "THAT BAI" in line:
                        with self.state_lock:
                            self.last_error = line
                            self.is_homing = False
                            self.is_picking = False
                            self.is_moving = False
                        self._set_status(f"ERROR:{line}")

        with self.rx_cond:
            self.rx_seq += 1
            self.rx_lines.append((self.rx_seq, line))
            if len(self.rx_lines) > 300:
                self.rx_lines = self.rx_lines[-200:]
            self.rx_cond.notify_all()

        if publish:
            rx_msg = String()
            rx_msg.data = line
            self.pub_rx.publish(rx_msg)
            if not (line.startswith("POS ") or line.startswith("LIM ")):
                self.get_logger().info(f"[Arduino] {line}")
            self._publish_state()

    def _wait_for_patterns(
        self,
        start_seq: int,
        success_patterns: Tuple[str, ...],
        fail_patterns: Tuple[str, ...],
        timeout_sec: float,
    ) -> Tuple[bool, List[str]]:
        deadline = time.monotonic() + timeout_sec
        collected: List[str] = []
        seen_seq = start_seq

        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False, collected + [f"TIMEOUT sau {timeout_sec:.1f}s"]
            with self.rx_cond:
                new_items = [(seq, txt) for (seq, txt) in self.rx_lines if seq > seen_seq]
                if not new_items:
                    self.rx_cond.wait(timeout=min(0.25, remaining))
                    continue
                for seq, txt in new_items:
                    seen_seq = seq
                    collected.append(txt)
                    for fp in fail_patterns:
                        if fp in txt:
                            return False, collected
                    for sp in success_patterns:
                        if sp in txt:
                            return True, collected

    def _set_status(self, status: str):
        with self.state_lock:
            self.status_text = status
        msg = String()
        msg.data = status
        self.pub_status.publish(msg)

    def _publish_state(self):
        with self.state_lock:
            payload = {
                "connected": self.is_connected,
                "port": self.active_port,
                "status": self.status_text,
                "is_homing": self.is_homing,
                "is_picking": self.is_picking,
                "is_moving": self.is_moving,
                "holding_box": self.holding_box,
                "active_tier": self.active_tier,
                "homed": dict(self.homed),
                "pos_deg_mm": dict(self.joint_deg_mm),
                "steps": dict(self.steps),
                "cart_mm": dict(self.cart_mm),
                "limits": dict(self.limits),
                "last_zmax_mm": self.last_zmax_mm,
                "coupling_yx": self.coupling_yx,
                "last_error": self.last_error,
                "datn_ino": {
                    "source": os.path.basename(self.datn_ino_source) if self.datn_ino_source else "defaults",
                    "thu_x_deg": self.thu_x_deg,
                    "thu_y_deg": self.thu_y_deg,
                    "gap_x_deg": self.gap_x_deg,
                    "gap_y_deg": self.gap_y_deg,
                    "z_t1_mm": self.z_t1_mm,
                    "nhac_mm": self.z_t1_lift_mm,
                    "t2_uses_zmax": self.t2_uses_zmax,
                    "z_t2_mm": self.last_zmax_mm if self.t2_uses_zmax else self.z_t2_mm,
                    "z_max_travel_mm": self.z_max_travel_mm,
                },
            }
            z_m = self.joint_deg_mm["z"] / 1000.0
            # Quy đổi từ góc motor datn.ino (HOME X=0°, Y=0°; GAP X=108.39°, Y=53.13°, dây đai đồng trục 34T/62T)
            # sang góc khớp URDF: HOME đúng Hình 2 (sh=-108.39°=-1.8918rad, el=+112.57°=+1.9647rad), GAP=(0°, 0°)
            x_deg = float(self.joint_deg_mm["x"])
            y_deg = float(self.joint_deg_mm["y"])
            x_rad = math.radians(x_deg - self.gap_x_deg)
            y_rad = math.radians(
                (self.gap_y_deg - y_deg) + (34.0 / 62.0) * (self.gap_x_deg - x_deg)
            )
            grip_rad = 0.21 if self.holding_box else 0.48

        st_msg = String()
        st_msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub_state.publish(st_msg)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [
            "elevator_joint",
            "shoulder_joint",
            "elbow_joint",
            "gripper_left_joint",
            "gripper_right_joint",
        ]
        js.position = [z_m, x_rad, y_rad, grip_rad, -grip_rad]
        self.pub_joints.publish(js)

    def _poll_timer_cb(self):
        # TUYỆT ĐỐI KHÔNG gửi poll khi đang homing / T1 / T2 / di chuyển
        # Vì trong datn.ino hàm runAxis() hủy ngay khi nhận bất kỳ ký tự nào!
        with self.state_lock:
            connected = self.is_connected
            busy = self.is_homing or self.is_picking or self.is_moving
        if not connected:
            self._publish_state()
            return
        if busy or self.op_lock.locked():
            return
        if self.op_lock.acquire(blocking=False):
            try:
                self._send_raw_line("p")
                time.sleep(0.05)
                self._send_raw_line("l")
            finally:
                self.op_lock.release()

    def _refresh_pos_limits_locked(self):
        if not self.is_connected:
            return
        time.sleep(0.1)
        self._send_raw_line("p")
        time.sleep(0.1)
        self._send_raw_line("l")
        time.sleep(0.1)
        self._send_raw_line("f")
        time.sleep(0.1)

    def _home_locked(self, axis: str = "ALL") -> Tuple[bool, str]:
        ax = axis.strip().upper()
        with self.state_lock:
            self.is_homing = True
            self.is_moving = False
            self.last_error = ""
        self._set_status(f"HOMING:{ax}")
        self._publish_state()

        with self.rx_cond:
            start_seq = self.rx_seq

        cmd = "h" if ax == "ALL" else f"h{ax.lower()}"
        expected_ok = ("OK HOME ALL",) if ax == "ALL" else (f"OK HOME {ax}",)
        fail_keys = ("HOME ALL THAT BAI", "ABORT HOME", "ERR ")

        self.get_logger().info(f"▶ Bắt đầu về HOME ({ax}) -> gửi '{cmd}' tới {self.active_port}...")
        if not self._send_raw_line(cmd):
            with self.state_lock:
                self.is_homing = False
            return False, "Gửi lệnh homing thất bại (mất kết nối Serial)."

        ok, lines = self._wait_for_patterns(start_seq, expected_ok, fail_keys, self.home_timeout)
        with self.state_lock:
            self.is_homing = False

        self._refresh_pos_limits_locked()
        summary = " | ".join(lines[-4:]) if lines else "Không có phản hồi"
        if ok:
            self._set_status("HOMED")
            self._publish_state()
            msg = f"✅ Về HOME ({ax}) thành công! [{summary}]"
            self.get_logger().info(msg)
            return True, msg

        self._set_status(f"ERROR:{summary}")
        self._publish_state()
        msg = f"❌ Về HOME ({ax}) thất bại: {summary}"
        self.get_logger().error(msg)
        return False, msg

    # ── Các thao tác điều khiển cánh tay ────────────────────────────────────
    def execute_home(self, axis: str = "ALL") -> Tuple[bool, str]:
        """Đưa cánh tay về HOME ('ALL' = Z->X->Y, hoặc 'X'/'Y'/'Z')."""
        ax = axis.strip().upper()
        if ax not in ("ALL", "X", "Y", "Z"):
            return False, f"Trục homing không hợp lệ: {axis}"

        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"

        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác (gọi /scara/stop để hủy nếu cần)."

        try:
            return self._home_locked(ax)
        finally:
            with self.state_lock:
                self.is_homing = False
            self.op_lock.release()

    def execute_pick_tier(self, tier: int, label: str = "") -> Tuple[bool, str]:
        """Chạy chuỗi lấy hàng thực tế T1 hoặc T2 đã cài sẵn trong datn.ino."""
        t_num = 2 if int(tier) == 2 else 1
        cmd = "t2" if t_num == 2 else "t1"
        tag_lbl = label or f"T{t_num}"

        if not self.is_connected and not self._connect_serial():
            self._set_status("EMPTY:NO_SERIAL")
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"

        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác (gọi /scara/stop để hủy)."

        try:
            with self.state_lock:
                all_homed = all(self.homed.values())
            if not all_homed:
                if self.auto_home_before_pick:
                    self.get_logger().info(f"Chưa HOME đủ 3 trục -> tự chạy HOME trước khi gắp {cmd.upper()}...")
                    ok_h, msg_h = self._home_locked("ALL")
                    if not ok_h:
                        self._set_status(f"EMPTY:HOME_FAIL")
                        return False, f"Tự HOME trước khi gắp thất bại: {msg_h}"
                    time.sleep(0.3)
                else:
                    self._set_status("EMPTY:NOT_HOMED")
                    return False, "Chưa HOME đủ 3 trục! Hãy gọi /scara/home trước."

            with self.state_lock:
                self.is_picking = True
                self.is_moving = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"PICKING:T{t_num}")
            self._publish_state()

            with self.rx_cond:
                start_seq = self.rx_seq

            self.get_logger().info(f"▶ Bắt đầu gắp hàng Tầng {t_num} -> gửi lệnh '{cmd}' tới Arduino Mega 2560...")
            if not self._send_raw_line(cmd):
                self._set_status("EMPTY:SERIAL_WRITE_FAIL")
                return False, f"Lỗi gửi lệnh '{cmd}' qua Serial."

            ok, lines = self._wait_for_patterns(
                start_seq,
                success_patterns=("OK GAP XONG",),
                fail_patterns=("ERR ", "ABORT HOME", "STOPPED", "HOME ALL THAT BAI"),
                timeout_sec=self.pick_timeout,
            )

            with self.state_lock:
                self.is_picking = False
                self.is_moving = False

            self._refresh_pos_limits_locked()
            summary = " | ".join(lines[-4:]) if lines else "Không có phản hồi"
            if ok:
                with self.state_lock:
                    self.holding_box = True
                self._set_status(f"PICKED:{tag_lbl}")
                self._publish_state()
                msg = f"✅ Gắp hàng Tầng {t_num} ({cmd.upper()}) hoàn tất & đã thu tay về HOME! [{summary}]"
                self.get_logger().info(msg)
                return True, msg

            self._set_status(f"EMPTY:PICK_T{t_num}_FAIL")
            self._publish_state()
            msg = f"❌ Gắp hàng Tầng {t_num} ({cmd.upper()}) thất bại: {summary}"
            self.get_logger().error(msg)
            return False, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def _move_and_wait_locked(self, wire_cmd: str, timeout_sec: Optional[float] = None) -> Tuple[bool, str]:
        with self.rx_cond:
            start_seq = self.rx_seq
        with self.state_lock:
            self.is_moving = True
        if not self._send_raw_line(wire_cmd):
            with self.state_lock:
                self.is_moving = False
            return False, f"Lỗi gửi '{wire_cmd}'"
        ok, lines = self._wait_for_patterns(
            start_seq,
            success_patterns=("DONE",),
            fail_patterns=("ERR ", "STOPPED"),
            timeout_sec=timeout_sec or self.move_timeout,
        )
        with self.state_lock:
            self.is_moving = False
        return ok, (" | ".join(lines[-3:]) if lines else "Không phản hồi")

    def _move_z_to_max_locked(self) -> Tuple[bool, str]:
        """Nâng trục Z đúng theo TANG2 trong datn.ino:
        - Nếu TANG2 dùng Z_LEN_MAX: chạy lên tới công tắc Z-MAX (hành trình tối đa HOME_MAX_TRAVEL[2] = 1500mm).
        - Nếu TANG2 khai báo Z_T2 cố định: chạy tới đúng Z_T2.
        """
        if not self.t2_uses_zmax:
            return self._move_and_wait_locked(f"z{self.z_t2_mm:.2f}", timeout_sec=max(60.0, self.move_timeout))

        # Kiểm tra xem trục Z có đang chạm sẵn công tắc Z-MAX không
        with self.rx_cond:
            lim_seq = self.rx_seq
        self._send_raw_line("l")
        self._wait_for_patterns(lim_seq, ("LIM ",), ("ERR ",), 1.5)
        with self.state_lock:
            already_zmax = bool(self.limits.get("zmax", 0))
            cur_z = float(self.joint_deg_mm.get("z", 0.0))
        if already_zmax:
            if cur_z > 10.0:
                self.last_zmax_mm = cur_z
            return True, f"Z đã ở sẵn Z-MAX ({cur_z:.1f}mm)"

        # Gửi z<HOME_MAX_TRAVEL[2]> (1500.00mm theo datn.ino) -> datn.ino tự động dừng êm khi chạm công tắc PIN_ZMAX
        # (giữ nguyên homed[2]=true và tọa độ Z thực tế, giống hệt zLenMax() trong TANG2!)
        z_cmd = f"z{self.z_max_travel_mm:.2f}"
        with self.rx_cond:
            start_seq = self.rx_seq
        with self.state_lock:
            self.is_moving = True
        if not self._send_raw_line(z_cmd):
            with self.state_lock:
                self.is_moving = False
            return False, f"Lỗi gửi lệnh {z_cmd} nâng Z lên Z-MAX"

        ok, lines = self._wait_for_patterns(
            start_seq,
            success_patterns=("Z cham Z-MAX", "OK Z-MAX", "DONE"),
            fail_patterns=("ERR chua HOME", "ERR cham cong tac MIN", "STOPPED"),
            timeout_sec=max(90.0, self.home_timeout),
        )
        with self.state_lock:
            self.is_moving = False
        if ok:
            self._refresh_pos_limits_locked()
            with self.state_lock:
                z_now = float(self.joint_deg_mm.get("z", 0.0))
            if z_now > 10.0:
                self.last_zmax_mm = z_now
            return True, f"Đã nâng Z chạm công tắc Z-MAX ({z_now:.1f}mm)"
        return False, (" | ".join(lines[-3:]) if lines else "Không nâng được Z lên Z-MAX")

    def _ensure_xy_at_thu_locked(self) -> Tuple[bool, str]:
        """Đảm bảo khớp X, Y đang ở đúng vị trí thu (THU_X, THU_Y) giống bước 1 của TANG1/TANG2 trong datn.ino."""
        with self.state_lock:
            cx = float(self.joint_deg_mm.get("x", 0.0))
            cy = float(self.joint_deg_mm.get("y", 0.0))
        if abs(cx - self.thu_x_deg) <= 0.1 and abs(cy - self.thu_y_deg) <= 0.1:
            return True, "X/Y đã ở vị trí THU"
        return self._move_and_wait_locked(f"x{self.thu_x_deg:.2f} y{self.thu_y_deg:.2f}")

    def _gripper_cmd_locked(self, open_grip: bool, settle_sec: Optional[float] = None) -> Tuple[bool, str]:
        wire = "go" if open_grip else "gc"
        expect = "OK MO" if open_grip else "OK DONG"
        wait_s = self.grip_settle_sec if settle_sec is None else settle_sec
        with self.rx_cond:
            start_seq = self.rx_seq
        if not self._send_raw_line(wire):
            return False, f"Lỗi gửi lệnh kẹp '{wire}'"
        ok, lines = self._wait_for_patterns(start_seq, (expect, "OK"), ("ERR ", "STOPPED"), 3.0)
        if ok and wait_s > 0.0:
            time.sleep(wait_s)
        return ok, (" | ".join(lines[-2:]) if lines else f"Đã gửi {wire}")

    def execute_extend_pick_tier(self, tier: int) -> Tuple[bool, str]:
        """Bước 1 (Lấy hàng — khớp 100% TANG1/TANG2 trong datn.ino):
        - T1: Mở kẹp (go) -> {THU_X, THU_Y, Z_T1} -> đợi 0.3s -> {GAP_X, GAP_Y, Z_T1}
        - T2: Mở kẹp (go) -> {THU_X, THU_Y} -> đợi 0.3s -> nâng Z lên Z-MAX -> đợi 0.3s -> {GAP_X, GAP_Y}
        """
        t_num = 2 if int(tier) == 2 else 1
        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"
        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác (gọi /scara/stop để hủy)."

        try:
            with self.state_lock:
                all_homed = all(self.homed.values())
            if not all_homed:
                if self.auto_home_before_pick:
                    ok_h, msg_h = self._home_locked("ALL")
                    if not ok_h:
                        return False, f"Tự HOME trước khi duỗi tay thất bại: {msg_h}"
                    time.sleep(0.25)
                else:
                    return False, "Chưa HOME đủ 3 trục! Hãy gọi /scara/home trước."

            with self.state_lock:
                self.is_picking = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"EXTENDING_PICK:T{t_num}")
            self._publish_state()

            # 1. Mở kẹp sẵn (GRIP_OPEN = 70°) & đảm bảo tay đang ở vị trí thu (THU_X, THU_Y)
            ok_g, msg_g = self._gripper_cmd_locked(open_grip=True)
            if not ok_g:
                return False, f"Mở kẹp thất bại: {msg_g}"
            ok_thu, msg_thu = self._ensure_xy_at_thu_locked()
            if not ok_thu:
                return False, f"Đưa X/Y về THU thất bại: {msg_thu}"

            # 2. Nâng trục Z đúng tầng theo TANG1 / TANG2 trong datn.ino
            if t_num == 1:
                ok_z, msg_z = self._move_and_wait_locked(f"z{self.z_t1_mm:.2f}")
            else:
                ok_z, msg_z = self._move_z_to_max_locked()
            if not ok_z:
                return False, f"Nâng Z Tầng {t_num} thất bại: {msg_z}"
            time.sleep(0.3)

            # 3. Duỗi tay ra đúng điểm (GAP_X, GAP_Y) trong datn.ino
            ok_xy, msg_xy = self._move_and_wait_locked(f"x{self.gap_x_deg:.2f} y{self.gap_y_deg:.2f}")
            if not ok_xy:
                return False, f"Duỗi tay X/Y thất bại: {msg_xy}"

            self._refresh_pos_limits_locked()
            self._set_status(f"EXTENDED_PICK:T{t_num}")
            self._publish_state()
            z_desc = f"Z={self.z_t1_mm:.1f}mm" if t_num == 1 else f"Z=Z-MAX({self.joint_deg_mm.get('z', 0.0):.1f}mm)"
            msg = f"✅ Đã duỗi tay lấy T{t_num} (X={self.gap_x_deg:.2f}°, Y={self.gap_y_deg:.2f}°, {z_desc}, mở kẹp sẵn) — sẵn sàng cho xe tiến vào!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_grip_tier(self, tier: int) -> Tuple[bool, str]:
        """Bước 2 (Sau khi xe tiến vào 5cm): Đóng kẹp giữ vật + Nhấc nhẹ 8mm (T1)."""
        t_num = 2 if int(tier) == 2 else 1
        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"
        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác."

        try:
            with self.state_lock:
                self.is_picking = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"GRIPPING:T{t_num}")
            self._publish_state()

            # 1. Đóng kẹp giữ chặt vật
            ok_g, msg_g = self._gripper_cmd_locked(open_grip=False, settle_sec=0.8)
            if not ok_g:
                return False, f"Đóng kẹp thất bại: {msg_g}"

            # 2. Tầng 1: nhấc nhẹ vật lên NHAC (8mm) để tách mặt kệ trước khi xe lùi ra
            if t_num == 1 and self.z_t1_lift_mm > 0.0:
                z_lift = self.z_t1_mm + self.z_t1_lift_mm
                ok_l, msg_l = self._move_and_wait_locked(f"z{z_lift:.2f}")
                if not ok_l:
                    return False, f"Nhấc nhẹ vật T1 thất bại: {msg_l}"
                time.sleep(0.25)

            with self.state_lock:
                self.holding_box = True
            self._refresh_pos_limits_locked()
            self._set_status(f"GRIPPED:T{t_num}")
            self._publish_state()
            msg = f"✅ Đã kẹp chặt vật T{t_num}" + (f" & nhấc +{self.z_t1_lift_mm:.0f}mm" if t_num == 1 else " (Z-MAX)") + " — sẵn sàng cho xe lùi ra!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_extend_place_tier(self, tier: int) -> Tuple[bool, str]:
        """Bước 1 (Đặt hàng — đang kẹp vật): Nâng Z đúng tầng (T1=Z_T1+20mm=140mm / T2=Z-MAX) -> Duỗi tay ra (GAP_X, GAP_Y)."""
        t_num = 2 if int(tier) == 2 else 1
        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"
        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác."

        try:
            with self.state_lock:
                all_homed = all(self.homed.values())
            if not all_homed:
                return False, "Chưa HOME đủ 3 trục để đặt hàng! Hãy gọi /scara/home trước."

            with self.state_lock:
                self.is_picking = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"EXTENDING_PLACE:T{t_num}")
            self._publish_state()

            # 0. Đảm bảo X/Y ở THU_X, THU_Y trước khi nâng Z (tránh va kệ khi nâng)
            ok_thu, msg_thu = self._ensure_xy_at_thu_locked()
            if not ok_thu:
                return False, f"Đưa X/Y về THU trước khi đặt thất bại: {msg_thu}"

            # 1. Nâng trục Z lên độ cao đặt (T1: Z_T1 + 20mm = 140mm để đáy hộp vượt hẳn mép kệ không đẩy dịch kệ!)
            if t_num == 1:
                z_high = self.z_t1_mm + self.z_t1_place_lift_mm
                ok_z, msg_z = self._move_and_wait_locked(f"z{z_high:.2f}")
            else:
                ok_z, msg_z = self._move_z_to_max_locked()
            if not ok_z:
                return False, f"Nâng Z đặt T{t_num} thất bại: {msg_z}"
            time.sleep(0.3)

            # 2. Duỗi tay mang vật ra phía trước (GAP_X, GAP_Y)
            ok_xy, msg_xy = self._move_and_wait_locked(f"x{self.gap_x_deg:.2f} y{self.gap_y_deg:.2f}")
            if not ok_xy:
                return False, f"Duỗi tay đặt X/Y thất bại: {msg_xy}"

            self._refresh_pos_limits_locked()
            self._set_status(f"EXTENDED_PLACE:T{t_num}")
            self._publish_state()
            z_note = f" (Z={self.z_t1_mm + self.z_t1_place_lift_mm:.0f}mm, +{self.z_t1_place_lift_mm:.0f}mm)" if t_num == 1 else " (Z-MAX)"
            msg = f"✅ Đã duỗi tay mang hàng ra T{t_num}{z_note} — sẵn sàng cho xe tiến vào đặt!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_release_tier(self, tier: int) -> Tuple[bool, str]:
        """Bước 2 (Đặt hàng — sau khi xe tiến vào kệ): Hạ êm Z từ +20mm về Z_T1 (120mm) -> Mở kẹp thả vật."""
        t_num = 2 if int(tier) == 2 else 1
        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"
        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác."

        try:
            with self.state_lock:
                self.is_picking = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"RELEASING:T{t_num}")
            self._publish_state()

            # 1. Tầng 1: hạ êm từ Z_T1+20mm (140mm) về Z_T1 (120mm) đặt khẽ hộp lên mặt kệ trước khi mở kẹp
            if t_num == 1:
                ok_z, msg_z = self._move_and_wait_locked(f"z{self.z_t1_mm:.2f}")
                if not ok_z:
                    return False, f"Hạ nhẹ Z đặt T1 thất bại: {msg_z}"
                time.sleep(0.2)

            # 2. Mở kẹp thả vật
            ok_g, msg_g = self._gripper_cmd_locked(open_grip=True, settle_sec=0.75)
            if not ok_g:
                return False, f"Mở kẹp thả vật thất bại: {msg_g}"

            with self.state_lock:
                self.holding_box = False
            self._refresh_pos_limits_locked()
            self._set_status(f"RELEASED:T{t_num}")
            self._publish_state()
            msg = f"✅ Đã đặt và mở kẹp nhả vật tại T{t_num} — sẵn sàng cho xe lùi ra!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_retract_home(self) -> Tuple[bool, str]:
        """Bước 3 (Sau khi xe lùi ra 5cm): Thu tay về HOME theo thứ tự an toàn X -> Y -> Z (giữ nguyên trạng thái kẹp!)."""
        if not self.is_connected and not self._connect_serial():
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"
        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác."

        try:
            with self.state_lock:
                self.is_homing = True
                self.is_picking = True
                self.is_moving = True
                self.last_error = ""
                holding = self.holding_box
                tier = self.active_tier or 1
            self._set_status("RETRACTING_HOME")
            self._publish_state()

            # Homing từng trục theo đúng thứ tự an toàn trong datn.ino line 695: X -> Y -> Z (KHÔNG đổi trạng thái kẹp!)
            for ax in ("X", "Y", "Z"):
                ok_ax, msg_ax = self._home_locked(ax)
                if not ok_ax:
                    self._set_status(f"ERROR:RETRACT_{ax}_FAIL")
                    return False, f"Thu tay về HOME lỗi ở trục {ax}: {msg_ax}"
                time.sleep(0.15)

            final_st = f"PICKED:T{tier}" if holding else f"PLACED:T{tier}"
            self._set_status(final_st)
            self._publish_state()
            msg = f"✅ Đã thu tay về HOME an toàn (X→Y→Z, {'đang giữ hàng' if holding else 'tay rỗng'})!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_homing = False
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_place_tier(self, tier: int, label: str = "") -> Tuple[bool, str]:
        """Đặt hàng tại chỗ lên kệ Tầng 1 hoặc Tầng 2 theo đúng tọa độ TANG1/TANG2 trong datn.ino."""
        t_num = 2 if int(tier) == 2 else 1
        tag_lbl = label or f"T{t_num}"

        if not self.is_connected and not self._connect_serial():
            self._set_status("EMPTY:NO_SERIAL")
            return False, f"Chưa kết nối được Arduino Mega 2560 ({self.req_port})"

        if not self.op_lock.acquire(timeout=0.4):
            return False, "Cánh tay đang bận thực hiện lệnh khác (gọi /scara/stop để hủy)."

        try:
            with self.state_lock:
                all_homed = all(self.homed.values())
            if not all_homed:
                self._set_status("EMPTY:NOT_HOMED")
                return False, "Chưa HOME đủ 3 trục để đặt hàng! Hãy gọi /scara/home trước."

            with self.state_lock:
                self.is_picking = True
                self.active_tier = t_num
                self.last_error = ""
            self._set_status(f"PLACING:T{t_num}")
            self._publish_state()

            # 1. Đảm bảo X/Y đang ở THU_X, THU_Y trước khi nâng Z
            ok_thu, msg_thu = self._ensure_xy_at_thu_locked()
            if not ok_thu:
                self._set_status(f"EMPTY:PLACE_T{t_num}_FAIL")
                return False, f"Đặt hàng T{t_num} lỗi đưa X/Y về THU: {msg_thu}"

            # 2. Nâng Z đúng độ cao tầng (T1: Z_T1 + 20mm = 140mm tránh chạm mép kệ; T2: chạm Z-MAX)
            if t_num == 1:
                z_high = self.z_t1_mm + self.z_t1_place_lift_mm
                ok_z, info = self._move_and_wait_locked(f"z{z_high:.2f}")
            else:
                ok_z, info = self._move_z_to_max_locked()
            if not ok_z:
                self._set_status(f"EMPTY:PLACE_T{t_num}_FAIL")
                return False, f"Đặt hàng Tầng {t_num} lỗi nâng Z: {info}"
            time.sleep(0.3)

            # 3. Duỗi tay ra đúng GAP_X, GAP_Y trong datn.ino
            ok_xy, info_xy = self._move_and_wait_locked(f"x{self.gap_x_deg:.2f} y{self.gap_y_deg:.2f}")
            if not ok_xy:
                self._set_status(f"EMPTY:PLACE_T{t_num}_FAIL")
                return False, f"Đặt hàng Tầng {t_num} lỗi duỗi tay: {info_xy}"
            time.sleep(0.25)

            # 4. Nếu T1: hạ êm từ Z_T1+20mm về Z_T1 đặt lên mặt kệ trước khi mở kẹp
            if t_num == 1 and self.z_t1_place_lift_mm > 0.0:
                ok_d, info_d = self._move_and_wait_locked(f"z{self.z_t1_mm:.2f}")
                if not ok_d:
                    self._set_status(f"EMPTY:PLACE_T{t_num}_FAIL")
                    return False, f"Đặt hàng T1 lỗi hạ Z: {info_d}"
                time.sleep(0.2)

            # 5. Mở kẹp thả hàng
            ok_g, info_g = self._gripper_cmd_locked(open_grip=True)
            if not ok_g:
                self._set_status(f"EMPTY:PLACE_T{t_num}_FAIL")
                return False, f"Mở kẹp thả hàng lỗi: {info_g}"

            # 6. Thu tay về HOME theo đúng thứ tự an toàn X -> Y -> Z trong datn.ino line 695
            for ax in ("X", "Y", "Z"):
                ok_ax, info_ax = self._home_locked(ax)
                if not ok_ax:
                    self._set_status("EMPTY:PLACE_RETRACT_FAIL")
                    return False, f"Thu tay sau khi đặt T{t_num} lỗi ở trục {ax}: {info_ax}"
                time.sleep(0.15)

            with self.state_lock:
                self.holding_box = False
                self.is_picking = False
                self.is_moving = False
            self._refresh_pos_limits_locked()
            self._set_status(f"PLACED:{tag_lbl}")
            self._publish_state()
            msg = f"✅ Đã đặt hàng Tầng {t_num} (đúng tọa độ datn.ino) và thu tay về HOME an toàn!"
            self.get_logger().info(msg)
            return True, msg
        finally:
            with self.state_lock:
                self.is_picking = False
                self.is_moving = False
            self.op_lock.release()

    def execute_stop(self) -> Tuple[bool, str]:
        """Dừng khẩn cấp ngay lập tức (ưu tiên cao nhất, hủy cả runAxis lẫn seqActive trong datn.ino)."""
        with self.state_lock:
            self.is_homing = False
            self.is_picking = False
            self.is_moving = False

        if not self.is_connected:
            return False, "Chưa kết nối Arduino Mega 2560."

        # Trong datn.ino: '!' vừa hủy runAxis() (vì khác \r/\n) vừa dừng seqActive & moving ở handleLine()
        ok1 = self._send_raw_line("!")
        time.sleep(0.06)
        ok2 = self._send_raw_line("!")
        self._set_status("STOPPED")
        self._publish_state()
        ok = ok1 or ok2
        msg = "🛑 Đã gửi lệnh DỪNG KHẨN CẤP (!) tới Arduino Mega 2560." if ok else "Lỗi gửi lệnh dừng."
        self.get_logger().warn(msg)
        return ok, msg

    def execute_raw_command(self, raw_cmd: str, wait_done: bool = False) -> Tuple[bool, str]:
        cmd = raw_cmd.strip()
        if not cmd:
            return False, "Lệnh rỗng."
        low = cmd.lower()

        if low in ("!", "stop", "estop"):
            return self.execute_stop()
        if low in ("h", "home", "home_all"):
            return self.execute_home("ALL")
        if low in ("hx", "home_x"):
            return self.execute_home("X")
        if low in ("hy", "home_y"):
            return self.execute_home("Y")
        if low in ("hz", "home_z"):
            return self.execute_home("Z")

        # Hỗ trợ lệnh T1 / T2 và định dạng /arm/command từ Web & RealShelfPickNode
        if low in ("t1", "pick_t1", "pick:t1", "pick:1", "pick"):
            return self.execute_pick_tier(1)
        if low in ("t2", "pick_t2", "pick:t2", "pick:2"):
            return self.execute_pick_tier(2)
        if low.startswith("pick_slot:"):
            # Định dạng từ Web Dashboard: pick_slot:<tag_id>:<tier>
            parts = low.split(":")
            tier = int(parts[2]) if len(parts) >= 3 and parts[2].isdigit() else 1
            tag_lbl = f"TAG{parts[1]}_T{tier}" if len(parts) >= 2 else f"T{tier}"
            return self.execute_pick_tier(tier, label=tag_lbl)
        if low in ("place_t1", "place:t1", "place:1", "place"):
            return self.execute_place_tier(1)
        if low in ("place_t2", "place:t2", "place:2"):
            return self.execute_place_tier(2)
        if low.startswith("place:"):
            # Định dạng từ Web Dashboard: place:<tag_id>:<tier>
            parts = low.split(":")
            tier = int(parts[2]) if len(parts) >= 3 and parts[2].isdigit() else 1
            tag_lbl = f"TAG{parts[1]}_T{tier}" if len(parts) >= 2 else f"T{tier}"
            return self.execute_place_tier(tier, label=tag_lbl)

        alias_map = {
            "open": "go",
            "close": "gc",
            "enable": "e",
            "disable": "d",
            "pos": "p",
            "limits": "l",
            "cart": "f",
        }
        wire_cmd = alias_map.get(low, cmd)

        if not self.is_connected and not self._connect_serial():
            return False, "Chưa kết nối Arduino Mega 2560."

        with self.op_lock:
            with self.rx_cond:
                start_seq = self.rx_seq

            is_motion = bool(re.match(r"^(x|y|z|r\s|m\s|mr\s|s\s)", wire_cmd.lower()))
            if is_motion:
                with self.state_lock:
                    self.is_moving = True
                self._set_status("MOVING")

            if not self._send_raw_line(wire_cmd):
                with self.state_lock:
                    self.is_moving = False
                return False, f"Lỗi gửi lệnh '{wire_cmd}'."

            if wait_done and is_motion:
                ok, lines = self._wait_for_patterns(start_seq, ("DONE",), ("ERR ", "STOPPED"), self.move_timeout)
                with self.state_lock:
                    self.is_moving = False
                return ok, " | ".join(lines[-3:]) if lines else "Không phản hồi"

            time.sleep(0.15)
            with self.rx_cond:
                recent = [txt for (seq, txt) in self.rx_lines if seq > start_seq]
            return True, (" | ".join(recent[-3:]) if recent else f"Đã gửi: {wire_cmd}")

    # ── Callbacks Services & Topics ──────────────────────────────────────────
    def srv_cb_home_all(self, _req, res):
        ok, msg = self.execute_home("ALL")
        res.success = ok
        res.message = msg
        return res

    def _srv_home_axis(self, axis: str, res):
        ok, msg = self.execute_home(axis)
        res.success = ok
        res.message = msg
        return res

    def _srv_pick_tier(self, tier: int, res):
        ok, msg = self.execute_pick_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def _srv_place_tier(self, tier: int, res):
        ok, msg = self.execute_place_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def _srv_extend_pick_tier(self, tier: int, res):
        ok, msg = self.execute_extend_pick_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def _srv_grip_tier(self, tier: int, res):
        ok, msg = self.execute_grip_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def _srv_extend_place_tier(self, tier: int, res):
        ok, msg = self.execute_extend_place_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def _srv_release_tier(self, tier: int, res):
        ok, msg = self.execute_release_tier(tier)
        res.success = ok
        res.message = msg
        return res

    def srv_cb_retract_home(self, _req, res):
        ok, msg = self.execute_retract_home()
        res.success = ok
        res.message = msg
        return res

    def srv_cb_stop(self, _req, res):
        ok, msg = self.execute_stop()
        res.success = ok
        res.message = msg
        return res

    def srv_cb_get_limits(self, _req, res):
        if not self.is_connected and not self._connect_serial():
            res.success = False
            res.message = "Chưa kết nối Arduino Mega 2560."
            return res
        with self.op_lock:
            with self.rx_cond:
                start_seq = self.rx_seq
            self._send_raw_line("l")
            ok, lines = self._wait_for_patterns(start_seq, ("LIM ",), ("ERR ",), 2.0)
        res.success = ok
        res.message = lines[-1] if lines else f"LIM={self.limits}"
        return res

    def srv_cb_get_position(self, _req, res):
        if not self.is_connected and not self._connect_serial():
            res.success = False
            res.message = "Chưa kết nối Arduino Mega 2560."
            return res
        with self.op_lock:
            with self.rx_cond:
                start_seq = self.rx_seq
            self._send_raw_line("p")
            ok_p, lines_p = self._wait_for_patterns(start_seq, ("POS ",), ("ERR ",), 2.0)
            with self.rx_cond:
                s2 = self.rx_seq
            self._send_raw_line("f")
            _, lines_f = self._wait_for_patterns(s2, ("CART ",), ("ERR ",), 1.5)
        parts = []
        if lines_p:
            parts.append(lines_p[-1])
        if lines_f:
            parts.append(lines_f[-1])
        res.success = ok_p
        res.message = " | ".join(parts) if parts else "Không đọc được vị trí."
        return res

    def _srv_simple_cmd(self, wire_cmd: str, expect: str, res):
        if not self.is_connected and not self._connect_serial():
            res.success = False
            res.message = "Chưa kết nối Arduino Mega 2560."
            return res
        with self.op_lock:
            with self.rx_cond:
                start_seq = self.rx_seq
            self._send_raw_line(wire_cmd)
            ok, lines = self._wait_for_patterns(start_seq, (expect, "OK"), ("ERR ",), 2.5)
        res.success = ok
        res.message = lines[-1] if lines else f"Đã gửi {wire_cmd}"
        return res

    def cb_arm_command(self, msg: String):
        cmd = str(msg.data or "").strip()
        if not cmd:
            return
        self.get_logger().info(f"[/arm/command] Nhận lệnh: '{cmd}'")
        threading.Thread(target=self.execute_raw_command, args=(cmd, True), daemon=True).start()

    def cb_raw_command(self, msg: String):
        cmd = str(msg.data or "").strip()
        if not cmd:
            return
        self.get_logger().info(f"[/scara/raw_cmd] Nhận lệnh: '{cmd}'")
        threading.Thread(target=self.execute_raw_command, args=(cmd, False), daemon=True).start()

    def destroy_node(self):
        self._stop_event.set()
        try:
            self._send_raw_line("!")
        except Exception:
            pass
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ScaraArmNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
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
