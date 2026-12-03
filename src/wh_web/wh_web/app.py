#!/usr/bin/env python3
"""app.py – FastAPI Web Server quản lý kho và điều phối robot (Bài 8.1 - 8.3 & 8b).

Cung cấp:
- REST API (JSON, Pydantic validation): Quản lý tồn kho, mặt hàng, nhiệm vụ, E-Stop, bản đồ.
- Bổ sung Bài 8b: Chế độ vận hành (navigation|mapping), bản đồ SLAM sống, điểm LiDAR, teleop, lưu map.
- WebSocket /ws: Phát sóng trạng thái thời gian thực (robot pose 5-10 Hz, scan 5 Hz, map_update, trail, path, inventory).
- Tích hợp rclpy (WebBridge) trong background thread với MultiThreadedExecutor.
- Phục vụ Static files (HTML, CSS, JS) cho thiết bị di động trong cùng mạng LAN.
"""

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

import io
import json
import math
import time
import socket
import atexit
import asyncio
import threading
import subprocess
from typing import Optional, Set, List, Dict, Any, Tuple
import yaml

# Đảm bảo cấu hình DDS và ROS_DOMAIN_ID đồng bộ
if "ROS_DOMAIN_ID" not in os.environ:
    os.environ["ROS_DOMAIN_ID"] = "0"
os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")

from PIL import Image
from pydantic import BaseModel, field_validator
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, Query, Response
from fastapi.staticfiles import StaticFiles
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, StreamingResponse
import rclpy
from rclpy.executors import MultiThreadedExecutor

from wh_task_manager.inventory_db import InventoryDB
from wh_task_manager.task_manager_node import find_config_path
from wh_web.web_bridge import WebBridge, make_placeholder_frame


# ── Pydantic Request Models ──────────────────────────────────────────────────
class OrderIn(BaseModel):
    item_code: str
    quantity: int = 1
    slot_id: Optional[str] = None
    rack: Optional[str] = None

    @field_validator("quantity")
    @classmethod
    def validate_quantity(cls, v: int) -> int:
        if v < 1 or v > 10:
            raise ValueError("Số lượng (quantity) phải nằm trong khoảng từ 1 đến 10.")
        return v


class TeleopIn(BaseModel):
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


class RobotEnableIn(BaseModel):
    enabled: bool


class SlamSaveIn(BaseModel):
    name: str = "warehouse_map"


class SlamSerializeIn(BaseModel):
    name: str = "slam_pose_graph"


class ArmCommandIn(BaseModel):
    command: str


class BoxPickIn(BaseModel):
    box_id: Optional[int] = None
    tag_id: Optional[int] = None
    return_home: bool = True


class BoxDeliverIn(BaseModel):
    box_id: int
    dest_tag: int
    return_home: bool = True


class RandomizeBoxesIn(BaseModel):
    count: int = 5
    seed: Optional[int] = None
    tiers: Optional[List[str]] = None


class MapResetIn(BaseModel):
    map_type: str = "real"  # "sim" (Map Mô Phỏng) | "real" (Map Phần Cứng)
    reset_pose: bool = True
    clear_costmap: bool = True


class BoxesResetIn(BaseModel):
    preset: str = "default"  # default (3 kiện Kệ IN) | full_in (4 kiện) | storage_3 (3 kiện Lưu Kho) | empty (0 kiện)


class ManualSlotEditIn(BaseModel):
    action: str = "toggle"  # toggle | add | remove | move
    rack: str
    tier: int = 1
    col: int = 1
    dst_rack: Optional[str] = None
    dst_tier: Optional[int] = 1
    dst_col: Optional[int] = 1
    box_id: Optional[int] = None


class ScaraActionIn(BaseModel):
    action: str  # home | home_x | home_y | home_z | pick_t1 | pick_t2 | place_t1 | place_t2 | gripper_open | gripper_close | enable | disable | stop
    allow_virtual_arm: bool = True  # True: tự mô phỏng động tác tay trên Web khi chưa cắm Arduino Mega 2560


class RealPickTransferIn(BaseModel):
    src_shelf: str = "ke_in"     # ke_in | ke_1 | ke_out_1 | ke_out_2
    src_col: int = 1             # ke_in/ke_1: 1..2 | ke_out_1/ke_out_2: 1
    src_tier: int = 1            # ke_in/ke_1: 1..2 (T1/T2) | ke_out_1/ke_out_2: 1 (T1)
    dst_shelf: str = "ke_1"      # none | home | ke_in | ke_1 | ke_out_1 | ke_out_2
    dst_col: int = 1             # ke_in/ke_1: 1..2 | ke_out_1/ke_out_2: 1
    dst_tier: int = 1            # ke_in/ke_1: 1..2 (T1/T2) | ke_out_1/ke_out_2: 1 (T1)
    approach_cm: float = 10.0    # Quãng đường xe tiến vào gắp/thả rồi lùi ra (cm, mặc định 10.0 cm cho cự ly ArUco 20cm)
    return_home: bool = True
    skip_nav: bool = False       # True: chỉ test tay gắp tại chỗ (không chạy xe)
    allow_virtual_arm: bool = True  # True: cho phép chạy xe Nav2 + mô phỏng tay trên Web khi chưa cắm Mega 2560
    use_aruco_align: bool = True    # True: tự động khóa & căn ArUco đúng mã Tag trước khi gắp/đặt
    align_distance_cm: float = 20.0 # Khoảng cách căn ArUco trước mặt kệ (cm, mặc định 20.0 cm)


class SaveShelfPoseIn(BaseModel):
    shelf_key: str               # ke_in | ke_1 | ke_out_1 | ke_out_2
    col: int = 1                 # 1 | 2


# ── Khởi tạo FastAPI App ─────────────────────────────────────────────────────
app = FastAPI(
    title="Warehouse Management System",
    description="Hệ thống Điều phối Nhiệm vụ và Quản lý Tồn kho Tự động",
    version="1.0.0",
)

# Cho phép CORS để dễ dàng debug
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Biến toàn cục
ws_clients: Set[WebSocket] = set()
loop: Optional[asyncio.AbstractEventLoop] = None
bridge: Optional[WebBridge] = None
db: Optional[InventoryDB] = None
ros_thread_handle: Optional[threading.Thread] = None
auto_mapper_proc: Optional[subprocess.Popen] = None
AUTO_RETURN_HOME: bool = True
ACTIVE_MISSION_LOCK = threading.Lock()
ACTIVE_MISSION_CANCEL: Optional[threading.Event] = None


def _start_new_mission_cancel() -> threading.Event:
    global ACTIVE_MISSION_CANCEL
    with ACTIVE_MISSION_LOCK:
        if ACTIVE_MISSION_CANCEL is not None:
            ACTIVE_MISSION_CANCEL.set()
        ev = threading.Event()
        ACTIVE_MISSION_CANCEL = ev
        return ev


def _cancel_active_mission():
    global ACTIVE_MISSION_CANCEL
    with ACTIVE_MISSION_LOCK:
        if ACTIVE_MISSION_CANCEL is not None:
            ACTIVE_MISSION_CANCEL.set()
            ACTIVE_MISSION_CANCEL = None


def _emit_ws_from_thread(payload: Dict[str, Any]):
    if loop is not None and not loop.is_closed():
        try:
            asyncio.run_coroutine_threadsafe(broadcast(payload), loop)
        except Exception:
            pass

# Chế độ robot thật (USE_SIM_TIME=false hoặc truyền MAP_YAML_PATH trỏ vào reald_robotics_real)
_env_use_sim = os.environ.get("USE_SIM_TIME", "true").strip().lower() in ("1", "true", "yes")
_env_map_path = os.environ.get("MAP_YAML_PATH", "").strip()
REAL_ROBOT_MODE: bool = (not _env_use_sim) or ("reald_robotics_real" in _env_map_path)

# 4 Hồ sơ Bản đồ & Chế độ: 2 Chế độ (Thực Tế / Mô Phỏng) × 2 Bản đồ (Phòng Lab / Phòng Riêng)
MAP_PROFILES_ORDER = ("real_lab", "real_room", "sim_lab", "sim_room")

MAP_PROFILES_INFO: Dict[str, Dict[str, Any]] = {
    "real_lab": {
        "id": "real_lab",
        "mode": "real",
        "mode_label": "Chạy Thực",
        "map_key": "lab",
        "map_title": "Map Phòng Lab",
        "label": "Thực Tế • Map Phòng Lab",
        "short_label": "Thực • Phòng Lab",
        "package": "reald_robotics_real",
        "map_file": "map_kho_that.yaml",
        "layout_file": "real_map_layout.yaml",
        "tag_file": "tag_locations.yaml",
        "description": "Robot thật • Phòng Lab (7.6×5.3m) • 4 kệ đã hiệu chuẩn",
    },
    "real_room": {
        "id": "real_room",
        "mode": "real",
        "mode_label": "Chạy Thực",
        "map_key": "room",
        "map_title": "Map Phòng Riêng",
        "label": "Thực Tế • Map Phòng Riêng",
        "short_label": "Thực • Phòng Riêng",
        "package": "reald_robotics_real",
        "map_file": "map_phong_rieng.yaml",
        "layout_file": "real_map_layout_map_phong_rieng.yaml",
        "tag_file": "tag_locations_map_phong_rieng.yaml",
        "description": "Robot thật • Phòng Riêng (3.8×3.8m) • 4 kệ bố trí riêng",
    },
    "sim_lab": {
        "id": "sim_lab",
        "mode": "sim",
        "mode_label": "Mô Phỏng",
        "map_key": "lab",
        "map_title": "Map Phòng Lab",
        "label": "Mô Phỏng • Map Phòng Lab",
        "short_label": "Mô phỏng • Lab",
        "package": "reald_robotics_sim",
        "map_file": "map_kho_that.yaml",
        "layout_file": "real_map_layout.yaml",
        "tag_file": "tag_locations.yaml",
        "description": "Gazebo 3D / Giả lập • Phòng Lab (7.0×2.9m) • 4 kệ mô phỏng",
    },
    "sim_room": {
        "id": "sim_room",
        "mode": "sim",
        "mode_label": "Mô Phỏng",
        "map_key": "room",
        "map_title": "Map Phòng Riêng",
        "label": "Mô Phỏng • Map Phòng Riêng",
        "short_label": "Mô phỏng • Phòng Riêng",
        "package": "reald_robotics_sim",
        "map_file": "map_phong_rieng.yaml",
        "layout_file": "real_map_layout_map_phong_rieng.yaml",
        "tag_file": "tag_locations_map_phong_rieng.yaml",
        "description": "Gazebo 3D • Phòng Riêng (3.8×3.8m quay ngang) • 4 kệ mô phỏng",
    },
}
# Alias tương thích ngược
MAP_PROFILES_INFO["real"] = MAP_PROFILES_INFO["real_lab"]
MAP_PROFILES_INFO["sim"] = MAP_PROFILES_INFO["sim_lab"]

if "map_phong_rieng" in _env_map_path:
    ACTIVE_MAP_PROFILE: str = "real_room" if REAL_ROBOT_MODE else "sim_room"
else:
    ACTIVE_MAP_PROFILE: str = "real_lab" if REAL_ROBOT_MODE else "sim_lab"
ACTIVE_MAP_PROFILE_EXPLICIT: bool = False

# Thông số bản đồ tĩnh (đồng bộ 1:1 map_kho_that.yaml cho cả robot thật và mô phỏng Gazebo)
MAP_METADATA: Dict[str, Any] = {
    "resolution": 0.03,
    "origin": [-0.943, -2.517, 0.0],
    "width": 255,
    "height": 177,
    "image_url": "/api/map/image",
    "map_name": "map_kho_that.yaml",
    "is_real_map": True,
    "map_profile": ACTIVE_MAP_PROFILE,
    "map_profile_label": MAP_PROFILES_INFO[ACTIVE_MAP_PROFILE]["label"],
}
MAP_IMAGE_PATH: Optional[str] = None
cached_map_png: Optional[bytes] = None
_cached_map_source_key: Optional[Tuple[str, float]] = None
MAP_NO_CACHE_HEADERS = {
    "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
    "Pragma": "no-cache",
    "Expires": "0",
}


def get_local_ip() -> str:
    """Lấy IP mạng LAN thực tế của máy tính."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def _resolve_asset(rel_path: str) -> str:
    """Ưu tiên tìm tài nguyên ngay bên trong workspace Real_robotics trước, tránh rơi về workspace cũ."""
    fname = os.path.basename(rel_path)

    # 1. File trong chính wh_task_manager / wh_web của Real_robotics
    if rel_path.endswith("slots.yaml"):
        local_slots = os.path.join(os.path.dirname(__file__), "config", "slots.yaml")
        if os.path.exists(local_slots):
            return local_slots

    for pkg_name in ("reald_robotics_sim", "reald_robotics_real"):
        sub = os.path.join("maps" if fname.startswith("warehouse_map") else "config", fname)
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(get_package_share_directory(pkg_name), sub)
            if os.path.exists(cand):
                return cand
        except Exception:
            pass
        src_cand = os.path.join(f"{_WS_ROOT}/src", pkg_name, sub)
        if os.path.exists(src_cand):
            return src_cand

    ws_cand = os.path.join(f"{_WS_ROOT}/src", rel_path)
    if os.path.exists(ws_cand):
        return ws_cand

    try:
        from ament_index_python.packages import get_package_share_directory
        pkg = rel_path.split("/")[0]
        sub = "/".join(rel_path.split("/")[1:])
        cand = os.path.join(get_package_share_directory(pkg), sub)
        if os.path.exists(cand):
            return cand
    except Exception:
        pass

    p = find_config_path(rel_path)
    return p


def _normalize_map_profile(raw: str) -> str:
    val = str(raw or "").strip().lower()
    if val in ("real_lab", "real", "hardware", "hw", "phancung", "phan_cung", "lab"):
        return "real_lab"
    if val in ("real_room", "room", "phong_rieng", "phongrieng", "map_phong_rieng"):
        return "real_room"
    if val in ("sim_lab", "sim", "simulation", "gazebo", "mophong", "mo_phong"):
        return "sim_lab"
    if val in ("sim_room", "sim_phong_rieng", "mophong_phong"):
        return "sim_room"
    raise HTTPException(
        status_code=400,
        detail="map_type không hợp lệ. Hỗ trợ: 'real_lab', 'real_room', 'sim_lab', 'sim_room'.",
    )


def _resolve_profile_file(profile_id: str, subdir: str, filename: str) -> str:
    info = MAP_PROFILES_INFO.get(profile_id) or MAP_PROFILES_INFO["real_lab"]
    pkg = info["package"]
    other_pkg = "reald_robotics_real" if pkg == "reald_robotics_sim" else "reald_robotics_sim"
    candidates = [
        f"{_WS_ROOT}/src/{pkg}/{subdir}/{filename}",
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        try:
            candidates.append(os.path.join(get_package_share_directory(pkg), subdir, filename))
        except Exception:
            pass
    except Exception:
        pass
    candidates.append(f"{_WS_ROOT}/src/{other_pkg}/{subdir}/{filename}")
    for cand in candidates:
        if os.path.exists(cand):
            return cand
    return ""


def _resolve_map_yaml_path(profile_override: Optional[str] = None) -> str:
    """Tìm file bản đồ .yaml theo hồ sơ đang chọn ('real_lab', 'real_room', 'sim_lab', 'sim_room') hoặc MAP_YAML_PATH."""
    if profile_override and profile_override in MAP_PROFILES_INFO:
        info = MAP_PROFILES_INFO[profile_override]
        p = _resolve_profile_file(profile_override, "maps", info["map_file"])
        if p:
            return p

    if not ACTIVE_MAP_PROFILE_EXPLICIT:
        env_map = os.environ.get("MAP_YAML_PATH", "").strip()
        if env_map and os.path.exists(env_map):
            return env_map

    info = MAP_PROFILES_INFO.get(ACTIVE_MAP_PROFILE, MAP_PROFILES_INFO["real_lab"])
    p = _resolve_profile_file(ACTIVE_MAP_PROFILE, "maps", info["map_file"])
    if p:
        return p

    return _resolve_asset("wh_navigation/maps/warehouse_map.yaml")


def init_map_image():
    """Chuyển đổi file bản đồ PGM sang PNG để trình duyệt hiển thị.

    PNG chỉ là cache: luôn dựng lại khi file PGM nguồn đổi đường dẫn hoặc mới hơn
    để bản đồ web không bao giờ lệch so với bản đồ Nav2 / robot thật hiện tại.
    """
    global cached_map_png, MAP_IMAGE_PATH, MAP_METADATA, _cached_map_source_key
    map_dir = os.path.dirname(__file__)
    png_path = os.path.join(map_dir, "map.png")
    MAP_IMAGE_PATH = png_path

    yaml_path = _resolve_map_yaml_path()
    pgm_path = ""
    if yaml_path and os.path.exists(yaml_path):
        try:
            with open(yaml_path, "r", encoding="utf-8") as yf:
                ydata = yaml.safe_load(yf)
            if ydata:
                MAP_METADATA["resolution"] = float(ydata.get("resolution", 0.025))
                orig = ydata.get("origin", [-4.3, -2.5, 0.0])
                MAP_METADATA["origin"] = [float(orig[0]), float(orig[1]), float(orig[2])]
                img_rel = str(ydata.get("image", "")).strip()
                if img_rel:
                    cand_pgm = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(yaml_path), img_rel)
                    if os.path.exists(cand_pgm):
                        pgm_path = cand_pgm
            MAP_METADATA["map_name"] = os.path.basename(yaml_path)
            MAP_METADATA["is_real_map"] = True
            MAP_METADATA["map_profile"] = ACTIVE_MAP_PROFILE
            MAP_METADATA["map_profile_label"] = MAP_PROFILES_INFO.get(ACTIVE_MAP_PROFILE, MAP_PROFILES_INFO["real"])["label"]
        except Exception as e:
            print(f"Lỗi đọc {yaml_path}: {e}")

    if not pgm_path and yaml_path:
        stem_pgm = os.path.splitext(yaml_path)[0] + ".pgm"
        if os.path.exists(stem_pgm):
            pgm_path = stem_pgm
    if not pgm_path:
        pgm_path = _resolve_asset("wh_navigation/maps/warehouse_map.pgm")

    pgm_ok = bool(pgm_path and os.path.exists(pgm_path))
    if pgm_ok:
        real_pgm = os.path.realpath(pgm_path)
        src_key = (real_pgm, os.path.getmtime(real_pgm))
        if _cached_map_source_key == src_key and cached_map_png is not None:
            return
        try:
            im = Image.open(real_pgm)
            MAP_METADATA["width"] = im.width
            MAP_METADATA["height"] = im.height
            buf = io.BytesIO()
            im.save(buf, format="PNG")
            cached_map_png = buf.getvalue()
            _cached_map_source_key = src_key
            try:
                with open(png_path, "wb") as f:
                    f.write(cached_map_png)
            except Exception:
                pass
            return
        except Exception as e:
            print(f"Lỗi chuyển đổi PGM -> PNG ({real_pgm}): {e}")

    if cached_map_png is None and os.path.exists(png_path):
        with open(png_path, "rb") as f:
            cached_map_png = f.read()


async def broadcast(message: dict):
    """Gửi thông điệp tới tất cả các client WebSocket đang kết nối (có timeout chống treo)."""
    if not ws_clients:
        return
    text = json.dumps(message)
    dead_clients = []
    clients = list(ws_clients)

    async def _send_safe(client: WebSocket):
        return await asyncio.wait_for(client.send_text(text), timeout=0.25)

    results = await asyncio.gather(*(_send_safe(c) for c in clients), return_exceptions=True)
    for client, r in zip(clients, results):
        if isinstance(r, Exception):
            dead_clients.append(client)
    for dc in dead_clients:
        ws_clients.discard(dc)


ros_executor: Optional[MultiThreadedExecutor] = None


def _cleanup_ros_on_exit():
    global bridge, ros_executor
    _cancel_active_mission()
    try:
        if bridge is not None:
            bridge.is_navigating_home = False
        if ros_executor is not None:
            ros_executor.shutdown(timeout_sec=0.8)
    except Exception:
        pass
    try:
        if ros_thread_handle is not None and ros_thread_handle.is_alive():
            ros_thread_handle.join(timeout=1.5)
    except Exception:
        pass
    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass


atexit.register(_cleanup_ros_on_exit)


def run_ros_bridge():
    """Hàm chạy trong luồng ROS 2 độc lập."""
    global bridge, ros_executor
    try:
        if not rclpy.ok():
            rclpy.init()

        COALESCED_TYPES = {
            "robot_status",
            "scan",
            "vision_tags",
            "local_plan",
            "trail",
            "costmap_update",
            "map_update",
        }
        _pending_lock = threading.Lock()
        _pending: Dict[str, dict] = {}
        _events: List[dict] = []
        _flush_scheduled = [False]

        async def _flush_latest():
            while True:
                msg_to_send = None
                with _pending_lock:
                    # Luôn ưu tiên gửi gói robot_status mới nhất trước tiên
                    if "robot_status" in _pending:
                        msg_to_send = _pending.pop("robot_status")
                    elif _events:
                        msg_to_send = _events.pop(0)
                    elif _pending:
                        first_key = next(iter(_pending))
                        msg_to_send = _pending.pop(first_key)
                    else:
                        _flush_scheduled[0] = False
                        break
                if msg_to_send is not None:
                    await broadcast(msg_to_send)

        def _schedule_flush():
            if not _flush_scheduled[0]:
                _flush_scheduled[0] = True
                asyncio.create_task(_flush_latest())

        def push_handler(msg_dict: dict):
            if not (loop and loop.is_running()):
                return
            mtype = msg_dict.get("type", "")
            with _pending_lock:
                if mtype in COALESCED_TYPES:
                    _pending[mtype] = msg_dict
                else:
                    _events.append(msg_dict)
            loop.call_soon_threadsafe(_schedule_flush)

        bridge = WebBridge(db=db, push_callback=push_handler)
        ros_executor = MultiThreadedExecutor(num_threads=4)
        ros_executor.add_node(bridge)
        ros_executor.spin()
    except Exception as e:
        print(f"Lỗi trong ros_thread: {e}")
    finally:
        if ros_executor is not None:
            try:
                ros_executor.shutdown()
            except Exception:
                pass
            ros_executor = None
        if bridge:
            try:
                bridge.destroy_node()
            except Exception:
                pass


# ── Vòng đời FastAPI (Startup / Shutdown) ───────────────────────────────────
@app.on_event("startup")
async def on_startup():
    global loop, db, ros_thread_handle, bridge
    loop = asyncio.get_running_loop()

    # 1. Khởi tạo CSDL SQLite chung với task_manager (nếu chưa được cấu hình trước bởi test)
    if db is None:
        db_dir = os.path.expanduser("~/.warehouse")
        os.makedirs(db_dir, exist_ok=True)
        db_path = os.path.join(db_dir, "inventory.db")
        db = InventoryDB(db_path)
        db._owned_by_app = True
        schema_file = _resolve_asset("wh_task_manager/config/schema.sql")
        db.init_schema(schema_file)
        if not db.get_all_slots():
            slots_file = _resolve_asset("wh_navigation/config/slots.yaml")
            items_file = _resolve_asset("wh_task_manager/config/items_seed.yaml")
            seed_inv_file = _resolve_asset("wh_gazebo/config/inventory_seed.yaml")
            db.load_seed_data(slots_file, items_file, seed_inv_file)

        # Dọn dẹp các task bị treo từ phiên chạy cũ và reset các ô RESERVED treo
        with db.lock:
            with db.conn:
                db.conn.execute("UPDATE tasks SET status = 'CANCELLED' WHERE status IN ('QUEUED', 'RUNNING');")
                db.conn.execute("UPDATE slots SET state = 'EMPTY', item_code = NULL, quantity = 0, reserved_by_task = NULL WHERE state = 'RESERVED';")

    # 2. Cache ảnh bản đồ PNG
    init_map_image()

    # 3. Khởi chạy luồng ROS 2 (chỉ chạy duy nhất 1 luồng)
    if ros_thread_handle is None or not ros_thread_handle.is_alive():
        bridge = None
        ros_thread_handle = threading.Thread(target=run_ros_bridge, daemon=True)
        ros_thread_handle.start()

    # Chờ bridge khởi tạo xong (tối đa 2.0s)
    for _ in range(40):
        if bridge is not None:
            break
        await asyncio.sleep(0.05)

    lan_ip = get_local_ip()
    print("=" * 65)
    print("  🚀 HỆ THỐNG QUẢN LÝ KHO (WAREHOUSE WEB PORTAL) ĐÃ KHỞI ĐỘNG")
    print(f"  🌐 Truy cập cục bộ: http://127.0.0.1:8000")
    print(f"  📱 Truy cập từ điện thoại (Cùng Wi-Fi): http://{lan_ip}:8000")
    print("=" * 65)


@app.on_event("shutdown")
async def on_shutdown():
    global db, auto_mapper_proc
    if auto_mapper_proc and auto_mapper_proc.poll() is None:
        try:
            auto_mapper_proc.terminate()
        except Exception:
            pass
        auto_mapper_proc = None

    if db and getattr(db, "_owned_by_app", False):
        try:
            db.close()
        except Exception:
            pass
        db = None


# ── REST API Endpoints (Mục 8.2 & 8b.3, 8b.5) ───────────────────────────────

@app.get("/api/mode")
async def get_system_mode():
    """Lấy chế độ vận hành hiện tại (navigation | mapping) (Bài 8b.1)."""
    current = bridge.current_mode if bridge else "navigation"
    return {"mode": current}


@app.get("/api/inventory")
async def get_inventory():
    """Tồn kho theo ô + tổng theo mã hàng + cờ sắp hết."""
    inv = db.get_inventory()
    inv["slots_detail"] = db.get_all_slots()
    inv["station_info"] = {
        "inbound_capacity": 6,
        "outbound_capacity": 12,
        "stations": [
            {"id": "station_in_1", "name": "Trạm IN 1", "tag": 30, "type": "IN", "center": [-2.40, 1.25], "items": ["ITEM_28", "ITEM_29"]},
            {"id": "station_in_2", "name": "Trạm IN 2", "tag": 34, "type": "IN", "center": [-3.20, 1.25], "items": ["ITEM_26", "ITEM_27"]},
            {"id": "station_in_3", "name": "Trạm IN 3", "tag": 35, "type": "IN", "center": [-1.60, 1.25], "items": ["ITEM_32", "ITEM_33"]},
            {"id": "station_out_1", "name": "Trạm OUT 1", "tag": 31, "type": "OUT", "center": [-2.40, -1.25], "capacity": 4},
            {"id": "station_out_2", "name": "Trạm OUT 2", "tag": 36, "type": "OUT", "center": [-3.20, -1.25], "capacity": 4},
            {"id": "station_out_3", "name": "Trạm OUT 3", "tag": 37, "type": "OUT", "center": [-1.60, -1.25], "capacity": 4},
        ],
    }
    return inv


@app.post("/api/station/outbound/clear")
async def api_clear_station_outbound():
    """Dọn sạch bàn trả hàng trạm OUT."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if not bridge.is_robot_enabled:
        raise HTTPException(status_code=403, detail="Hệ thống đang ở trạng thái KHÓA (Enable OFF). Vui lòng bật Enable!")
    ok, msg = bridge.clear_station_out()
    return {"success": ok, "message": msg}


@app.post("/api/station/inbound/replenish")
async def api_replenish_station_inbound():
    """Tiếp thêm phôi vào trạm IN."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if not bridge.is_robot_enabled:
        raise HTTPException(status_code=403, detail="Hệ thống đang ở trạng thái KHÓA (Enable OFF). Vui lòng bật Enable!")
    ok, msg = bridge.replenish_station_in()
    return {"success": ok, "message": msg}



@app.get("/api/items")
async def get_items():
    """Danh mục mặt hàng và ngưỡng cảnh báo."""
    items = db.get_all_items()
    for item in items:
        item["current_stock"] = db.get_item_stock(item["item_code"])
        item["is_low_stock"] = bool(item["current_stock"] <= item["low_stock_threshold"])
    return items


@app.post("/api/tasks/inbound")
async def create_inbound_task(order: OrderIn):
    """Tạo nhiệm vụ nhập hàng (Inbound)."""
    if bridge and not bridge.is_robot_enabled:
        raise HTTPException(
            status_code=403,
            detail="Hệ thống đang ở trạng thái KHÓA (Enable OFF). Vui lòng bật Enable để điều phối!",
        )

    if bridge and bridge.current_mode == "mapping":
        raise HTTPException(
            status_code=400,
            detail="Hệ thống đang ở chế độ Dựng bản đồ (mapping). Không tiếp nhận nhiệm vụ kho!",
        )

    item_info = db.get_item_by_code(order.item_code)
    if not item_info:
        raise HTTPException(
            status_code=404,
            detail=f"Mã hàng '{order.item_code}' không tồn tại trong danh mục!",
        )

    # Quy tắc: Hàng nào có hàng rồi thì không được nhập nữa, chưa có hàng mới được nhập
    current_stock = db.get_item_stock(order.item_code)
    if current_stock > 0:
        raise HTTPException(
            status_code=409,
            detail=f"Mặt hàng '{order.item_code}' đã có {current_stock} hộp trong kho (ALREADY_IN_STOCK)! Hệ thống chỉ cho phép nhập mặt hàng chưa có hàng (tồn kho = 0).",
        )

    # Phân tích và chuẩn hóa dãy kệ nếu có yêu cầu
    target_rack = None
    if order.rack:
        r = order.rack.strip().lower()
        if "b" in r:
            target_rack = "rack_b"
        elif "a" in r:
            target_rack = "rack_a"

    free_slots = db.get_free_slots_count(rack=target_rack)
    if free_slots < order.quantity:
        rack_label = f" trên Kệ {target_rack[-1].upper()}" if target_rack else " trên kệ"
        raise HTTPException(
            status_code=409,
            detail=f"Hết ô trống{rack_label} (NO_FREE_SLOT): Yêu cầu {order.quantity} ô, hiện chỉ còn {free_slots} ô trống!",
        )

    if order.slot_id:
        target_slot = db.get_slot(order.slot_id)
        if not target_slot:
            raise HTTPException(status_code=404, detail=f"Ô kệ '{order.slot_id}' không tồn tại!")
        if target_slot["state"] != "EMPTY":
            raise HTTPException(
                status_code=409,
                detail=f"Ô kệ '{order.slot_id}' hiện không trống (Trạng thái: {target_slot['state']})!",
            )
        if target_rack and target_slot["rack"].lower() != target_rack:
            raise HTTPException(
                status_code=400,
                detail=f"Ô kệ '{order.slot_id}' thuộc {target_slot['rack'].upper()}, không khớp với kệ đã chọn ({target_rack.upper()})!",
            )

    # Xác định slot_param gửi sang bridge / DB
    slot_param = order.slot_id
    if not slot_param and target_rack:
        slot_param = f"RACK_{target_rack[-1].upper()}"

    # Gọi tạo nhiệm vụ qua WebBridge (hoặc DB trực tiếp nếu bridge chưa sẵn sàng)
    if bridge is not None:
        success, task_id, msg = bridge.submit_task("INBOUND", order.item_code, order.quantity, slot_id=slot_param)
        if not success:
            raise HTTPException(status_code=400, detail=msg)
    else:
        task_id = db.create_task("INBOUND", order.item_code, slot_id=slot_param)
        msg = f"Đã tiếp nhận nhiệm vụ INBOUND #{task_id}"

    # Broadcast cập nhật ngay
    await broadcast({"type": "inventory", "data": db.get_inventory()})
    await broadcast({"type": "task", "data": {"task_id": task_id, "action": "created"}})
    slot_notice = f" vào ô {order.slot_id}" if order.slot_id else (f" lên Kệ {target_rack[-1].upper()}" if target_rack else "")
    await broadcast({
        "type": "notification",
        "data": {
            "level": "info",
            "text": f"Đã tiếp nhận lệnh NHẬP {order.quantity} hộp '{order.item_code}'{slot_notice} (Đơn #{task_id})",
        },
    })
    return {"success": True, "task_id": task_id, "message": msg}


@app.post("/api/tasks/outbound")
async def create_outbound_task(order: OrderIn):
    """Tạo nhiệm vụ xuất hàng (Outbound)."""
    if bridge and not bridge.is_robot_enabled:
        raise HTTPException(
            status_code=403,
            detail="Hệ thống đang ở trạng thái KHÓA (Enable OFF). Vui lòng bật Enable để điều phối!",
        )

    if bridge and bridge.current_mode == "mapping":
        raise HTTPException(
            status_code=400,
            detail="Hệ thống đang ở chế độ Dựng bản đồ (mapping). Không tiếp nhận nhiệm vụ kho!",
        )

    item_info = db.get_item_by_code(order.item_code)
    if not item_info:
        raise HTTPException(
            status_code=404,
            detail=f"Mã hàng '{order.item_code}' không tồn tại trong danh mục!",
        )

    current_stock = db.get_item_stock(order.item_code)
    if current_stock < order.quantity:
        raise HTTPException(
            status_code=409,
            detail=f"Hết hàng mã '{order.item_code}' (OUT_OF_STOCK): Yêu cầu xuất {order.quantity} hộp, hiện chỉ có {current_stock} hộp trong kho!",
        )

    # Gọi tạo nhiệm vụ qua WebBridge (hoặc DB trực tiếp nếu bridge chưa sẵn sàng)
    if bridge is not None:
        success, task_id, msg = bridge.submit_task("OUTBOUND", order.item_code, order.quantity)
        if not success:
            raise HTTPException(status_code=400, detail=msg)
    else:
        task_id = db.create_task("OUTBOUND", order.item_code, quantity=order.quantity)
        msg = f"Đã tiếp nhận nhiệm vụ OUTBOUND #{task_id}"

    # Broadcast cập nhật ngay
    await broadcast({"type": "inventory", "data": db.get_inventory()})
    await broadcast({"type": "task", "data": {"task_id": task_id, "action": "created"}})
    await broadcast({
        "type": "notification",
        "data": {
            "level": "info",
            "text": f"Đã tiếp nhận lệnh XUẤT {order.quantity} hộp '{order.item_code}' (Đơn #{task_id})",
        },
    })
    return {"success": True, "task_id": task_id, "message": msg}


@app.get("/api/tasks")
async def list_tasks(status: Optional[str] = Query(None), limit: int = 50):
    """Danh sách nhiệm vụ theo trạng thái và thời gian."""
    return db.get_tasks(status=status, limit=limit)


@app.post("/api/tasks/{task_id}/cancel")
async def cancel_task(task_id: int):
    """Hủy nhiệm vụ đang chạy hoặc đang trong hàng đợi."""
    task = db.get_task(task_id)
    if not task:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy nhiệm vụ #{task_id}")

    if bridge is not None:
        ok, msg = bridge.cancel_task(task_id)
    else:
        ok = db.cancel_task(task_id)
        msg = f"Đã hủy nhiệm vụ #{task_id}" if ok else f"Không thể hủy nhiệm vụ #{task_id}"

    if ok:
        await broadcast({"type": "inventory", "data": db.get_inventory()})
        await broadcast({"type": "task", "data": {"task_id": task_id, "action": "cancelled"}})
        await broadcast({
            "type": "notification",
            "data": {"level": "warn", "text": f"Đã hủy nhiệm vụ #{task_id}"},
        })
    return {"success": ok, "message": msg}


@app.get("/api/robot")
@app.get("/api/robot/status")
async def get_robot():
    """Trạng thái robot hiện tại (pose, state, task_id, battery)."""
    if bridge is not None:
        return bridge.get_robot_status()
    return {
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
        "state": "IDLE",
        "task_id": 0,
        "holding_box": False,
        "battery_pct": 100,
        "is_estopped": False,
    }


@app.get("/api/transactions")
async def get_transactions(limit: int = 50):
    """Lịch sử biến động kho và giao dịch."""
    return db.get_transactions(limit=limit)


@app.get("/api/events")
async def get_events(limit: int = 50):
    """Lịch sử thông báo và sự kiện kho thời gian thực."""
    return db.get_events(limit=limit)


@app.post("/api/estop")
async def trigger_estop():
    """Kích hoạt Dừng khẩn cấp robot."""
    _cancel_active_mission()
    CURRENT_MISSION["active"] = False
    CURRENT_MISSION["step_name"] = "ĐÃ KÍCH HOẠT E-STOP"
    CURRENT_MISSION["status_text"] = "Lệnh dừng khẩn cấp đã dừng mọi nhiệm vụ và khóa chuyển động."
    if bridge is not None:
        bridge.trigger_estop()
    return {"status": "ESTOP_TRIGGERED", "message": "Đã kích hoạt dừng khẩn cấp"}


@app.post("/api/estop/reset")
async def reset_estop():
    """Khôi phục sau dừng khẩn cấp: giải phóng E-Stop và tự động điều hướng robot về trạm HOME rồi mới hoạt động tiếp."""
    if bridge is not None:
        bridge.reset_estop()
    return {"status": "ESTOP_RESET", "message": "Đã giải phóng E-Stop. Robot đang tự động di chuyển về trạm HOME để sẵn sàng hoạt động tiếp."}


_map_layout_cache: Optional[Tuple[str, float, Dict[str, Any]]] = None

DEFAULT_SIM_MAP_LAYOUT: Dict[str, Any] = {
    "map_name": "map_kho_that.yaml",
    "home": {"x": 0.0, "y": 0.0, "yaw": 0.0, "size_m": 0.46, "label": "⚡ HOME (Tag 45)"},
    "shelves": [
        {"key": "ke_in", "name": "KỆ IN", "center": [3.00, -0.46], "width_m": 0.48, "depth_m": 0.22, "is_vertical": False, "label_side": "top", "theme_color": "#22c55e", "tiers": 2, "cols": 2, "tag_ids": [0, 1]},
        {"key": "ke_1", "name": "KỆ LƯU KHO", "center": [4.37, -0.46], "width_m": 0.48, "depth_m": 0.22, "is_vertical": False, "label_side": "top", "theme_color": "#2563eb", "tiers": 2, "cols": 2, "tag_ids": [3, 4]},
        {"key": "ke_out_1", "name": "KỆ OUT 1", "center": [2.05, 1.24], "width_m": 0.28, "depth_m": 0.22, "is_vertical": False, "label_side": "bottom", "theme_color": "#f97316", "tiers": 1, "cols": 1, "tag_ids": [12]},
        {"key": "ke_out_2", "name": "KỆ OUT 2", "center": [5.56, 0.86], "width_m": 0.22, "depth_m": 0.28, "is_vertical": True, "label_side": "left", "theme_color": "#f97316", "tiers": 1, "cols": 1, "tag_ids": [15]},
    ],
}


def _get_real_config_paths(ensure_exists: bool = False, profile_override: Optional[str] = None) -> Tuple[str, str]:
    """Trả về (tag_locations_path, layout_path) riêng biệt theo hồ sơ bản đồ đang chọn:
    - real_lab: reald_robotics_real/config/{tag_locations.yaml, real_map_layout.yaml}
    - real_room / sim_room: reald_robotics_real/config/{tag_locations_map_phong_rieng.yaml, real_map_layout_map_phong_rieng.yaml}
    - sim_lab: reald_robotics_sim/config/{tag_locations.yaml, real_map_layout.yaml}
    """
    prof = profile_override if (profile_override and profile_override in MAP_PROFILES_INFO) else ACTIVE_MAP_PROFILE
    info = MAP_PROFILES_INFO.get(prof, MAP_PROFILES_INFO["real_lab"])
    pkg = info["package"]
    cfg_dir = f"{_WS_ROOT}/src/{pkg}/config"
    tag_file = info.get("tag_file", "tag_locations.yaml")
    lay_file = info.get("layout_file", "real_map_layout.yaml")
    tag_p = os.path.join(cfg_dir, tag_file)
    lay_p = os.path.join(cfg_dir, lay_file)

    # Nếu chưa chọn explicit mà truyền MAP_YAML_PATH tùy chỉnh khác (vd map_nha.yaml)
    env_map = os.environ.get("MAP_YAML_PATH", "").strip()
    if env_map and not ACTIVE_MAP_PROFILE_EXPLICIT and profile_override is None:
        base = os.path.basename(env_map)
        if base and base not in ("map_kho_that.yaml", "warehouse_map.yaml", "map_phong_rieng.yaml"):
            stem = os.path.splitext(base)[0]
            real_cfg = f"{_WS_ROOT}/src/reald_robotics_real/config"
            tag_p = os.path.join(real_cfg, f"tag_locations_{stem}.yaml")
            lay_p = os.path.join(real_cfg, f"real_map_layout_{stem}.yaml")

    if ensure_exists:
        import shutil
        def_tag = f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml"
        def_lay = f"{_WS_ROOT}/src/reald_robotics_real/config/real_map_layout.yaml"
        if not os.path.exists(tag_p) and os.path.exists(def_tag):
            shutil.copy2(def_tag, tag_p)
        if not os.path.exists(lay_p) and os.path.exists(def_lay):
            shutil.copy2(def_lay, lay_p)
    return tag_p, lay_p


def _sync_bridge_map_profile(profile_id: Optional[str] = None):
    """Đồng bộ đường dẫn tag_locations & chế độ thực/mô phỏng xuống WebBridge."""
    if bridge is None:
        return
    prof = profile_id if (profile_id and profile_id in MAP_PROFILES_INFO) else ACTIVE_MAP_PROFILE
    info = MAP_PROFILES_INFO.get(prof, MAP_PROFILES_INFO["real_lab"])
    tag_p, _ = _get_real_config_paths(ensure_exists=False, profile_override=prof)
    bridge.active_tag_yaml_path = tag_p
    bridge.active_run_mode = info.get("mode", "real")
    bridge._real_shelf_dir_cache = None
    bridge._tag_dir_cache = None


def _load_map_layout(profile_override: Optional[str] = None) -> Dict[str, Any]:
    """Đọc bố trí kệ & HOME theo hồ sơ bản đồ đang chọn (Lab / Phòng Riêng / Mô phỏng)."""
    global _map_layout_cache
    prof = profile_override if (profile_override and profile_override in MAP_PROFILES_INFO) else ACTIVE_MAP_PROFILE
    info = MAP_PROFILES_INFO.get(prof, MAP_PROFILES_INFO["real_lab"])
    _, p = _get_real_config_paths(ensure_exists=False, profile_override=prof)
    if not p or not os.path.exists(p):
        p = _resolve_profile_file(prof, "config", info["layout_file"])
    if p and os.path.exists(p):
        try:
            rp = os.path.realpath(p)
            mt = os.path.getmtime(rp)
            if _map_layout_cache and _map_layout_cache[0] == rp and _map_layout_cache[1] == mt:
                return _map_layout_cache[2]
            with open(rp, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            if data.get("shelves"):
                _map_layout_cache = (rp, mt, data)
                return data
        except Exception as e:
            print(f"Lỗi đọc layout {p}: {e}")

    return DEFAULT_SIM_MAP_LAYOUT


@app.get("/api/map/profiles")
async def get_map_profiles():
    """Trả về danh sách 4 hồ sơ bản đồ (2 Chế độ Thực/Mô phỏng × 2 Map Phòng Lab/Phòng Riêng)."""
    cur_id = _normalize_map_profile(ACTIVE_MAP_PROFILE)
    cur_info = MAP_PROFILES_INFO.get(cur_id, MAP_PROFILES_INFO["real_lab"])
    profiles = []
    for pid in MAP_PROFILES_ORDER:
        info = MAP_PROFILES_INFO[pid]
        mp = _resolve_profile_file(pid, "maps", info["map_file"])
        lp = _resolve_profile_file(pid, "config", info["layout_file"])
        tp = _resolve_profile_file(pid, "config", info.get("tag_file", "tag_locations.yaml"))
        profiles.append({
            "id": pid,
            "mode": info["mode"],
            "mode_label": info["mode_label"],
            "map_key": info["map_key"],
            "map_title": info["map_title"],
            "label": info["label"],
            "short_label": info["short_label"],
            "description": info["description"],
            "map_file": info["map_file"],
            "map_yaml": mp,
            "layout_yaml": lp,
            "tag_yaml": tp,
            "available": bool(mp and os.path.exists(mp)),
            "active": pid == cur_id,
        })
    return {
        "active_profile": cur_id,
        "active_mode": cur_info["mode"],
        "active_map_key": cur_info["map_key"],
        "active_label": cur_info["label"],
        "profiles": profiles,
    }


@app.post("/api/map/reset")
async def reset_map_endpoint(data: MapResetIn):
    """Chuyển đổi & Reset bản đồ theo hồ sơ chọn:
    - 'real_lab'  : Thực Tế • Map Phòng Lab (map_kho_that.yaml)
    - 'real_room' : Thực Tế • Map Phòng Riêng (map_phong_rieng.yaml)
    - 'sim_lab'   : Mô Phỏng • Map Phòng Lab (map_kho_that.yaml)
    - 'sim_room'  : Mô Phỏng • Map Phòng Riêng (map_phong_rieng.yaml)
    """
    global ACTIVE_MAP_PROFILE, ACTIVE_MAP_PROFILE_EXPLICIT, REAL_ROBOT_MODE
    global cached_map_png, _cached_map_source_key, _map_layout_cache

    profile_id = _normalize_map_profile(data.map_type)
    info = MAP_PROFILES_INFO[profile_id]

    _cancel_active_mission()
    CURRENT_MISSION["active"] = False
    CURRENT_MISSION["step"] = 0
    CURRENT_MISSION["progress"] = 0
    CURRENT_MISSION["step_name"] = "Đã Đổi & Reset Bản Đồ"
    CURRENT_MISSION["status_text"] = f"Đã chuyển sang {info['label']} và đưa trạng thái về HOME (0.00, 0.00)."

    ACTIVE_MAP_PROFILE = profile_id
    ACTIVE_MAP_PROFILE_EXPLICIT = True
    REAL_ROBOT_MODE = (info.get("mode") == "real")
    cached_map_png = None
    _cached_map_source_key = None
    _map_layout_cache = None

    _sync_bridge_map_profile(profile_id)
    map_yaml = _resolve_map_yaml_path(profile_id)
    init_map_image()
    layout = _load_map_layout(profile_id)
    shelves_cat = _build_real_shelves_catalog()
    home_cfg = layout.get("home") or {}
    hx = float(home_cfg.get("x", 0.0))
    hy = float(home_cfg.get("y", 0.0))
    hyaw = float(home_cfg.get("yaw", 0.0))

    ros_res: Dict[str, Any] = {
        "map_loaded": False,
        "global_costmap_cleared": False,
        "local_costmap_cleared": False,
        "relocalized": False,
    }
    if bridge is not None:
        ros_res = await asyncio.to_thread(
            bridge.reset_map,
            map_yaml,
            hx,
            hy,
            hyaw,
            data.reset_pose,
            data.clear_costmap,
        )

    meta = dict(MAP_METADATA)
    meta["map_profile"] = profile_id
    meta["map_mode"] = info["mode"]
    meta["map_key"] = info["map_key"]
    meta["map_profile_label"] = info["label"]
    meta["map_short_label"] = info["short_label"]
    meta["layout"] = layout
    meta["real_shelves"] = shelves_cat
    meta["image_url"] = f"/api/map/image?v={int(time.time() * 1000)}"
    if bridge:
        live = bridge.get_live_map_meta()
        if live.get("version", 0) > 0 and live.get("width", 0) > 0:
            meta["live_version"] = live["version"]

    details = []
    if ros_res.get("gazebo_swapped"):
        details.append("đã đồng bộ Gazebo 3D")
    if ros_res.get("map_loaded"):
        details.append("đã nạp lại map_server")
    if ros_res.get("global_costmap_cleared") or ros_res.get("local_costmap_cleared"):
        details.append("đã xóa Costmap")
    if ros_res.get("relocalized"):
        details.append("đã chốt AMCL tại HOME")
    suffix = f" ({', '.join(details)})" if details else " (đã cập nhật bản đồ & bố trí kệ trên Web)"
    msg_text = f"🔄 Đã chuyển sang {info['label']}{suffix}"

    boxes_now = bridge.get_boxes_state() if bridge else []
    _record_notif("map", msg_text)
    await broadcast({
        "type": "map_reset",
        "data": {
            "profile": profile_id,
            "mode": info["mode"],
            "map_key": info["map_key"],
            "profile_label": info["label"],
            "short_label": info["short_label"],
            "meta": meta,
            "real_shelves": shelves_cat,
            "boxes": boxes_now,
            "ros": ros_res,
            "message": msg_text,
        },
    })
    await broadcast({"type": "boxes_update", "data": _boxes_and_racks_payload(boxes_now)})
    return {
        "success": True,
        "profile": profile_id,
        "mode": info["mode"],
        "map_key": info["map_key"],
        "profile_label": info["label"],
        "short_label": info["short_label"],
        "map_yaml": map_yaml,
        "meta": meta,
        "real_shelves": shelves_cat,
        "boxes": boxes_now,
        "ros": ros_res,
        "message": msg_text,
    }


@app.post("/api/boxes/reset")
async def reset_boxes_endpoint(data: BoxesResetIn):
    """Reset toàn bộ tồn kho hộp hàng trên kệ về cấu hình mẫu (đồng bộ YAML, giao diện & Gazebo)."""
    if CURRENT_MISSION.get("active") or REAL_PICK_STATUS.get("running"):
        raise HTTPException(
            status_code=409,
            detail="Robot đang thực hiện nhiệm vụ! Vui lòng bấm Dừng trước khi Reset hàng.",
        )

    preset = str(data.preset or "default").strip().lower()
    if bridge is not None:
        ok, msg_text, boxes_now = await asyncio.to_thread(bridge.reset_boxes, preset)
        if not ok:
            raise HTTPException(status_code=500, detail=msg_text)
    else:
        boxes_now = []
        if preset == "default":
            boxes_now = [
                {"model_name": "box_id22", "aruco_id": 22, "shelf_tag_id": 0, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id23", "aruco_id": 23, "shelf_tag_id": 1, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id24", "aruco_id": 24, "shelf_tag_id": 0, "tier": "t2", "tier_num": 2, "held": False},
            ]
        elif preset == "full_in":
            boxes_now = [
                {"model_name": "box_id22", "aruco_id": 22, "shelf_tag_id": 0, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id23", "aruco_id": 23, "shelf_tag_id": 1, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id24", "aruco_id": 24, "shelf_tag_id": 0, "tier": "t2", "tier_num": 2, "held": False},
                {"model_name": "box_id25", "aruco_id": 25, "shelf_tag_id": 1, "tier": "t2", "tier_num": 2, "held": False},
            ]
        elif preset == "storage_3":
            boxes_now = [
                {"model_name": "box_id22", "aruco_id": 22, "shelf_tag_id": 3, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id23", "aruco_id": 23, "shelf_tag_id": 4, "tier": "t1", "tier_num": 1, "held": False},
                {"model_name": "box_id24", "aruco_id": 24, "shelf_tag_id": 3, "tier": "t2", "tier_num": 2, "held": False},
            ]
        msg_text = f"🔄 Đã reset danh sách hàng (chế độ {preset})."

    WAREHOUSE_ALERTS.clear()
    payload = _boxes_and_racks_payload(boxes_now)
    _record_notif("inventory", msg_text)
    await broadcast({"type": "boxes_update", "data": payload})
    await broadcast({"type": "notification", "data": {"level": "success", "text": msg_text}})
    return {
        "success": True,
        "preset": preset,
        "message": msg_text,
        **payload,
    }


@app.post("/api/boxes/manual_edit")
async def manual_edit_boxes_endpoint(data: ManualSlotEditIn):
    """Sắp xếp hàng thủ công trực tiếp trên sơ đồ kệ (Thêm / Gỡ / Chuyển giữa 2 ô) không kích hoạt robot."""
    if CURRENT_MISSION.get("active") or REAL_PICK_STATUS.get("running"):
        raise HTTPException(
            status_code=409,
            detail="Robot đang thực hiện nhiệm vụ! Vui lòng bấm Dừng trước khi sắp hàng thủ công.",
        )

    src_rk = _normalize_rack_key(data.rack, data.rack)
    src_t = 1 if src_rk.startswith("ke_out") else (2 if int(data.tier or 1) == 2 else 1)
    src_cols_map = RACK_SLOT_TAGS.get(src_rk, {})
    src_c = max(1, min(max(src_cols_map.keys()) if src_cols_map else 1, int(data.col or 1)))
    src_tid = src_cols_map.get(src_c)
    if src_tid is None:
        raise HTTPException(status_code=400, detail=f"Không tìm thấy ô nguồn ({src_rk}, T{src_t}, C{src_c}).")

    dst_tid = None
    dst_t = 1
    dst_rk = None
    dst_c = 1
    act = str(data.action or "toggle").strip().lower()
    if act == "move":
        if not data.dst_rack:
            raise HTTPException(status_code=400, detail="Thiếu kệ đích để chuyển hàng thủ công.")
        dst_rk = _normalize_rack_key(data.dst_rack, data.dst_rack)
        dst_t = 1 if dst_rk.startswith("ke_out") else (2 if int(data.dst_tier or 1) == 2 else 1)
        dst_cols_map = RACK_SLOT_TAGS.get(dst_rk, {})
        dst_c = max(1, min(max(dst_cols_map.keys()) if dst_cols_map else 1, int(data.dst_col or 1)))
        dst_tid = dst_cols_map.get(dst_c)
        if dst_tid is None:
            raise HTTPException(status_code=400, detail=f"Không tìm thấy ô đích ({dst_rk}, T{dst_t}, C{dst_c}).")

    if bridge is not None:
        ok, msg_text, boxes_now = await asyncio.to_thread(
            bridge.manual_edit_slot,
            act,
            int(src_tid),
            src_t,
            int(dst_tid) if dst_tid is not None else None,
            dst_t,
            data.box_id,
        )
        if not ok:
            raise HTTPException(status_code=400, detail=msg_text)
        _clear_slot_error(src_rk, src_t, src_c)
        if dst_rk is not None:
            _clear_slot_error(dst_rk, dst_t, dst_c)
        payload = _boxes_and_racks_payload(boxes_now)
    else:
        slot = _get_tier_slot_obj(src_rk, src_t, src_c)
        if not slot:
            raise HTTPException(status_code=404, detail="Không tìm thấy ô chỉ định.")
        if act == "move" and dst_rk is not None:
            dst_slot = _get_tier_slot_obj(dst_rk, dst_t, dst_c)
            if not dst_slot or not slot["occupied"] or dst_slot["occupied"]:
                raise HTTPException(status_code=400, detail="Không thể chuyển hàng: kiểm tra ô nguồn/đích.")
            dst_slot["occupied"] = True
            dst_slot["item"] = slot["item"]
            dst_slot["box_id"] = slot["box_id"]
            dst_slot["status"] = "occupied"
            slot["occupied"] = False
            slot["item"] = ""
            slot["box_id"] = None
            slot["status"] = "empty"
            msg_text = f"↔️ Đã chuyển thủ công sang {_format_slot_label(dst_rk, dst_t, dst_c, dst_slot['tag_id'])}."
        else:
            slot["occupied"] = not slot["occupied"]
            slot["status"] = "occupied" if slot["occupied"] else "empty"
            slot["item"] = f"Kiện #{slot['tag_id']}" if slot["occupied"] else ""
            msg_text = f"{'➕ Đã đặt hàng vào' if slot['occupied'] else '➖ Đã gỡ hàng khỏi'} {_format_slot_label(src_rk, src_t, src_c, slot['tag_id'])}."
        _sync_rack_states_from_boxes([], force_reset=False)
        payload = _boxes_and_racks_payload([])

    _record_notif("inventory", msg_text)
    await broadcast({"type": "boxes_update", "data": payload})
    await broadcast({"type": "notification", "data": {"level": "success", "text": msg_text}})
    return {
        "success": True,
        "action": act,
        "message": msg_text,
        **payload,
    }


@app.get("/api/map")
async def get_map_metadata():
    """Thông số bản đồ 2D cho Canvas web (resolution, origin, dimensions, layout kệ)."""
    _sync_bridge_map_profile()
    init_map_image()
    cur_id = _normalize_map_profile(ACTIVE_MAP_PROFILE)
    cur_info = MAP_PROFILES_INFO.get(cur_id, MAP_PROFILES_INFO["real_lab"])
    meta = dict(MAP_METADATA)
    meta["map_profile"] = cur_id
    meta["map_mode"] = cur_info["mode"]
    meta["map_key"] = cur_info["map_key"]
    meta["map_profile_label"] = cur_info["label"]
    meta["map_short_label"] = cur_info["short_label"]
    if bridge:
        live = bridge.get_live_map_meta()
        if live.get("version", 0) > 0 and live.get("width", 0) > 0:
            if not ACTIVE_MAP_PROFILE_EXPLICIT or (live["width"] == meta.get("width") and live["height"] == meta.get("height")):
                meta["width"] = live["width"]
                meta["height"] = live["height"]
                meta["resolution"] = live["resolution"]
                meta["origin"] = [live["origin_x"], live["origin_y"], 0.0]
                meta["live_version"] = live["version"]
    meta["layout"] = _load_map_layout()
    meta["real_shelves"] = _build_real_shelves_catalog()
    return meta


@app.get("/api/map/layout")
async def get_map_layout():
    """Bố trí các kệ hàng & trạm HOME trên bản đồ hiện tại."""
    init_map_image()
    return _load_map_layout()


@app.get("/api/map/image")
async def get_map_image():
    """Trả về file ảnh bản đồ PNG phục vụ vẽ lên canvas."""
    init_map_image()  # tự dựng lại nếu PGM nguồn mới hơn cache
    if cached_map_png:
        return Response(content=cached_map_png, media_type="image/png", headers=MAP_NO_CACHE_HEADERS)
    raise HTTPException(status_code=404, detail="Không tìm thấy ảnh bản đồ")


# ── Bổ sung Bài 8b: Bản Đồ SLAM Sống & Điều Khiển Dựng Map ─────────────────

@app.get("/api/map/live.png")
async def get_live_map_image():
    """Trả về ảnh PNG phiên bản mới nhất của bản đồ SLAM đang dựng (Bài 8b.3)."""
    if bridge:
        png_data = bridge.get_live_map_png()
        if png_data:
            return Response(content=png_data, media_type="image/png", headers=MAP_NO_CACHE_HEADERS)
    # Fallback bản đồ tĩnh
    init_map_image()
    if cached_map_png:
        return Response(content=cached_map_png, media_type="image/png", headers=MAP_NO_CACHE_HEADERS)
    raise HTTPException(status_code=404, detail="Chưa có dữ liệu bản đồ trực tiếp")


@app.get("/api/map/live/meta")
async def get_live_map_metadata():
    """Metadata phiên bản bản đồ trực tiếp kèm version (Bài 8b.3)."""
    init_map_image()
    if bridge:
        meta = bridge.get_live_map_meta()
        if meta.get("version", 0) > 0:
            m = dict(meta)
            m["image_url"] = f"/api/map/live.png?v={m['version']}&t={int(time.time() * 1000)}"
            m["map_name"] = MAP_METADATA.get("map_name", "map_kho_that.yaml")
            m["is_real_map"] = bool(MAP_METADATA.get("is_real_map", REAL_ROBOT_MODE))
            return m
    # Fallback metadata bản đồ tĩnh
    return {
        "version": 0,
        "width": MAP_METADATA["width"],
        "height": MAP_METADATA["height"],
        "resolution": MAP_METADATA["resolution"],
        "origin_x": MAP_METADATA["origin"][0],
        "origin_y": MAP_METADATA["origin"][1],
        "image_url": "/api/map/image",
        "map_name": MAP_METADATA.get("map_name", "warehouse_map.yaml"),
        "is_real_map": bool(MAP_METADATA.get("is_real_map", REAL_ROBOT_MODE)),
    }


@app.get("/api/map/costmap.png")
async def get_costmap_image():
    """Trả về ảnh PNG RGBA của Global Costmap từ Nav2 để hiển thị chuẩn RViz2."""
    if bridge:
        png_data = bridge.get_costmap_png()
        if png_data:
            return Response(content=png_data, media_type="image/png", headers=MAP_NO_CACHE_HEADERS)
    # 1x1 transparent PNG fallback so <img> never 404s when costmap isn't published yet
    empty_png = (
        b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01"
        b"\x08\x06\x00\x00\x00\x1f\x15c4\x00\x00\x00\rIDATx\x9cc`\x00\x00\x00"
        b"\x02\x00\x01H\xaf\xa4q\x00\x00\x00\x00IEND\xaeB`\x82"
    )
    return Response(content=empty_png, media_type="image/png", headers=MAP_NO_CACHE_HEADERS)


@app.get("/api/map/costmap/meta")
async def get_costmap_metadata():
    """Metadata Global Costmap kèm version."""
    if bridge:
        meta = bridge.get_costmap_meta()
        if meta.get("version", 0) > 0:
            m = dict(meta)
            m["image_url"] = f"/api/map/costmap.png?v={m['version']}"
            return m
    return {"version": 0, "width": 0, "height": 0, "resolution": 0.05, "origin_x": -4.0, "origin_y": -2.5, "image_url": ""}


def reset_warehouse_history_and_inventory():
    """Reset toàn bộ lịch sử kho hàng (tasks, transactions, events) về 0 theo yêu cầu người dùng."""
    global db, bridge
    if db is None:
        return
    try:
        with db.lock:
            with db.conn:
                db.conn.execute("DELETE FROM transactions;")
                db.conn.execute("DELETE FROM tasks;")
                db.conn.execute("DELETE FROM events;")
                try:
                    db.conn.execute("DELETE FROM sqlite_sequence WHERE name IN ('tasks', 'transactions', 'events');")
                except Exception:
                    pass
                db.conn.execute("UPDATE slots SET state = 'EMPTY', quantity = 0, item_code = NULL, stored_at = NULL, reserved_by_task = NULL WHERE state = 'RESERVED';")
                
                # Nạp lại seed data
                slots_file = _resolve_asset("wh_navigation/config/slots.yaml")
                items_file = _resolve_asset("wh_task_manager/config/items_seed.yaml")
                seed_inv_file = _resolve_asset("wh_gazebo/config/inventory_seed.yaml")
                db.load_seed_data(slots_file, items_file, seed_inv_file)
    except Exception as e:
        print(f"[Reset] Lỗi khi reset lịch sử kho hàng: {e}")

    if bridge:
        bridge.active_task_id = 0
        with bridge.lock:
            bridge.latest_status["task_id"] = 0
            bridge.latest_status["slot_id"] = ""
            bridge.latest_status["holding_box"] = False
            bridge.latest_status["held_box_tag"] = 0
            bridge.latest_status["last_error"] = ""
            bridge.trail = []
            bridge.path_points = []


@app.post("/api/robot/enable")
async def robot_enable_endpoint(data: RobotEnableIn):
    """Bật/tắt công tắc kích hoạt di chuyển của robot (Enable switch)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    
    # RÀNG BUỘC AN TOÀN: Không được phép tắt Enable khi robot đang chạy hoặc đang về HOME
    if not data.enabled and bridge.is_robot_enabled:
        is_running, reason = bridge.is_robot_running()
        if is_running:
            raise HTTPException(
                status_code=400,
                detail=f"Không được phép tắt ENABLE khi robot đang hoạt động! ({reason}). Vui lòng chờ robot dừng hẳn hoặc về trạm HOME an toàn."
            )

    was_enabled = bridge.is_robot_enabled
    try:
        enabled = bridge.set_robot_enabled(data.enabled)
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

    # Nếu bật lên từ OFF sang ON: reset toàn bộ lịch sử kho hàng về 0 (Bài 8b/Yêu cầu)
    if enabled and not was_enabled:
        reset_warehouse_history_and_inventory()
        await broadcast({"type": "history_reset", "data": {}})
        await broadcast({"type": "inventory", "data": db.get_inventory()})
        await broadcast({"type": "task", "data": {"action": "reset"}})
        await broadcast({
            "type": "notification",
            "data": {
                "level": "success",
                "text": "⚡ ĐÃ BẬT ENABLE: Mở khóa toàn diện hệ thống & reset lịch sử kho hàng về 0!",
            },
        })

    await broadcast({
        "type": "robot_enable",
        "data": {"enabled": enabled}
    })
    return {"success": True, "is_enabled": enabled}


@app.post("/api/teleop")
async def teleop_command(cmd: TeleopIn):
    """Điều khiển robot thủ công (Bài 8b.5)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if not bridge.is_robot_enabled and (abs(cmd.vx) > 0.001 or abs(cmd.vy) > 0.001 or abs(cmd.wz) > 0.001):
        raise HTTPException(status_code=403, detail="Robot chưa được bật công tắc Enable. Vui lòng bật Enable để di chuyển!")
    ok = bridge.send_teleop(cmd.vx, cmd.vy, cmd.wz)
    if not ok and (abs(cmd.vx) > 0.001 or abs(cmd.vy) > 0.001 or abs(cmd.wz) > 0.001):
        raise HTTPException(status_code=403, detail="Robot đang dừng khẩn cấp (E-STOP) hoặc chưa bật công tắc Enable!")
    return {"success": True, "vx": cmd.vx, "vy": cmd.vy, "wz": cmd.wz}


@app.post("/api/slam/save")
async def slam_save_map(data: SlamSaveIn):
    """Lưu bản đồ SLAM Toolbox ra file .pgm và .yaml (Bài 8b.5)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg, path = bridge.save_slam_map(data.name)
    if ok:
        await broadcast({"type": "notification", "data": {"level": "info", "text": msg}})
        return {"success": True, "message": msg, "path": path}
    raise HTTPException(status_code=500, detail=msg)


@app.post("/api/slam/serialize")
async def slam_serialize_map(data: SlamSerializeIn):
    """Lưu pose graph SLAM Toolbox (Bài 8b.5)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg = bridge.serialize_slam_map(data.name)
    if ok:
        return {"success": True, "message": msg}
    raise HTTPException(status_code=500, detail=msg)


@app.post("/api/slam/clear")
async def slam_clear_session():
    """Xóa phiên SLAM hiện tại (Bài 8b.5)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg = bridge.clear_slam()
    if ok:
        await broadcast({"type": "notification", "data": {"level": "warn", "text": msg}})
        return {"success": True, "message": msg}
    raise HTTPException(status_code=500, detail=msg)


@app.post("/api/mapping/auto/start")
async def start_auto_mapping():
    """Bắt đầu chạy kịch bản AutoMapper quét kho tự động (Bài 8b.5)."""
    global auto_mapper_proc
    if auto_mapper_proc is not None and auto_mapper_proc.poll() is None:
        return {"success": True, "message": "AutoMapper đang hoạt động"}

    script_path = os.path.expanduser("~/warehouse_ws/scripts/auto_mapper.py")
    if not os.path.exists(script_path):
        raise HTTPException(status_code=404, detail="Không tìm thấy scripts/auto_mapper.py")

    try:
        auto_mapper_proc = subprocess.Popen(["python3", script_path])
        await broadcast({
            "type": "notification",
            "data": {"level": "info", "text": "Đã bắt đầu Tự động quét kho (AutoMapper)!"},
        })
        return {"success": True, "message": "Đã khởi động AutoMapper"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"Lỗi khởi động AutoMapper: {e}")


@app.post("/api/mapping/auto/stop")
async def stop_auto_mapping():
    """Dừng kịch bản AutoMapper (Bài 8b.5)."""
    global auto_mapper_proc
    if auto_mapper_proc is not None and auto_mapper_proc.poll() is None:
        auto_mapper_proc.terminate()
        auto_mapper_proc = None
        if bridge:
            bridge.send_teleop(0.0, 0.0, 0.0)
        await broadcast({
            "type": "notification",
            "data": {"level": "info", "text": "Đã dừng Tự động quét kho (AutoMapper)"},
        })
        return {"success": True, "message": "Đã dừng AutoMapper"}
    return {"success": True, "message": "AutoMapper hiện không chạy"}


# ── Vision & Arm Endpoints (Mục 8.4 & Vision Live Stream) ─────────────────────
class ArmGripperIn(BaseModel):
    state: bool = True


class ArmPoseIn(BaseModel):
    pose: str = "STOW"


async def mjpeg_frame_generator(is_dock: bool):
    """Generator phát luồng video MJPEG tối ưu: chỉ đẩy khung hình mới để tránh lag."""
    last_seq = -1
    last_send = 0.0
    while True:
        now = time.time()
        if bridge:
            if is_dock:
                seq, frame = bridge.get_dock_frame_with_seq()
            else:
                with bridge.lock:
                    seq = bridge.hand_frame_seq
                frame = bridge.get_hand_frame()
        else:
            seq = 0
            frame = make_placeholder_frame("Đang kết nối ROS 2...")

        if seq != last_seq or (now - last_send >= 1.0):
            last_seq = seq
            last_send = now
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                + frame
                + b"\r\n"
            )
        await asyncio.sleep(0.05)


@app.get("/video_feed")
@app.get("/api/vision/dock/stream")
async def stream_dock_camera():
    """Luồng video trực tiếp từ Dock Camera (Camera sườn xe căn chỉnh ArUco)."""
    return StreamingResponse(
        mjpeg_frame_generator(is_dock=True),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )


@app.get("/api/vision/hand/stream")
async def stream_hand_camera():
    """Luồng video trực tiếp từ Hand Camera (Camera bàn tay SCARA Eye-in-Hand)."""
    return StreamingResponse(
        mjpeg_frame_generator(is_dock=False),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )


@app.get("/api/vision/dock/live.jpg")
async def get_dock_frame_snapshot():
    """Ảnh tĩnh tức thời từ Dock Camera."""
    frame = bridge.get_dock_frame() if bridge else make_placeholder_frame("Chưa kết nối ROS")
    return Response(content=frame, media_type="image/jpeg", headers=MAP_NO_CACHE_HEADERS)


@app.get("/api/vision/hand/live.jpg")
async def get_hand_frame_snapshot():
    """Ảnh tĩnh tức thời từ Hand Camera."""
    frame = bridge.get_hand_frame() if bridge else make_placeholder_frame("Chưa kết nối ROS")
    return Response(content=frame, media_type="image/jpeg", headers={"Cache-Control": "no-cache"})


@app.get("/api/vision/status")
async def get_vision_telemetry():
    """Dữ liệu nhận diện ArUco tags từ cả 2 camera."""
    if not bridge:
        return {"dock_tags": [], "hand_tags": [], "has_dock_feed": False, "has_hand_feed": False}
    return bridge.get_vision_telemetry()


@app.post("/api/arm/gripper")
async def control_arm_gripper(req: ArmGripperIn):
    """Điều khiển bật / tắt giác hút chân không từ web."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg = bridge.trigger_gripper(req.state)
    await broadcast({
        "type": "notification",
        "data": {
            "level": "info" if ok else "warn",
            "text": f"Tay kẹp: {msg}",
        },
    })
    return {"success": ok, "message": msg}


@app.post("/api/arm/pose")
async def control_arm_pose(req: ArmPoseIn):
    """Điều khiển tay máy SCARA về tư thế cấu hình trước."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg = bridge.trigger_arm_pose(req.pose)
    if not ok:
        raise HTTPException(status_code=400, detail=msg)
    await broadcast({
        "type": "notification",
        "data": {
            "level": "info",
            "text": f"Tay máy: {msg}",
        },
    })
    return {"success": ok, "message": msg}


def _record_notif(ntype: str, msg_text: str):
    now_str = datetime.datetime.now().strftime("%H:%M:%S")
    RECENT_NOTIFICATIONS.insert(0, {"time": now_str, "type": ntype, "msg": msg_text})
    if len(RECENT_NOTIFICATIONS) > 40:
        del RECENT_NOTIFICATIONS[40:]


def _update_mission(
    *,
    active: Optional[bool] = None,
    action: Optional[str] = None,
    rack: Optional[str] = None,
    tier: Optional[int] = None,
    col: Optional[int] = None,
    tag_id: Optional[int] = None,
    step: Optional[int] = None,
    step_name: Optional[str] = None,
    progress: Optional[int] = None,
    status_text: Optional[str] = None,
):
    if active is not None:
        CURRENT_MISSION["active"] = active
    if action is not None:
        CURRENT_MISSION["action"] = action
    if rack is not None:
        CURRENT_MISSION["rack"] = rack
    if tier is not None:
        CURRENT_MISSION["tier"] = tier
    if col is not None:
        CURRENT_MISSION["col"] = col
    if tag_id is not None:
        CURRENT_MISSION["tag_id"] = tag_id
    if step is not None:
        CURRENT_MISSION["step"] = step
    if step_name is not None:
        CURRENT_MISSION["step_name"] = step_name
    if progress is not None:
        CURRENT_MISSION["progress"] = progress
    if status_text is not None:
        CURRENT_MISSION["status_text"] = status_text
    _emit_ws_from_thread({"type": "mission", "data": dict(CURRENT_MISSION)})


def _get_active_home_pose() -> Tuple[float, float, float]:
    """Lấy tọa độ & góc hướng đỗ thẳng chuẩn của trạm HOME từ layout bản đồ hiện hành."""
    layout = _load_map_layout()
    home_cfg = (layout.get("home") if isinstance(layout, dict) else None) or {}
    return (
        float(home_cfg.get("x", 0.0)),
        float(home_cfg.get("y", 0.0)),
        float(home_cfg.get("yaw", 0.0)),
    )


def _execute_return_home_in_worker(cancel_ev: threading.Event, tag_label: str = ""):
    """Thu tay máy về HOME (nếu rỗng) và điều hướng robot trở về trạm HOME đúng hướng thẳng."""
    if not bridge or cancel_ev.is_set() or bridge.is_estopped:
        return False, "Hủy về HOME"
    if not bridge.attached_box_name:
        bridge.send_arm_command("home", silent=True)
    hx, hy, hyaw = _get_active_home_pose()
    _update_mission(
        active=True,
        step=5,
        step_name="Thu tay máy & Quay về HOME",
        progress=90,
        status_text=f"{tag_label}Đang thu tay máy và quay về trạm sạc HOME ({hx:.2f}, {hy:.2f})...",
    )
    ok, reason = bridge.navigate_home_and_dock(hx, hy, hyaw, timeout_s=60.0, cancel_event=cancel_ev)
    if ok and not bridge.attached_box_name:
        bridge.send_arm_command("home", silent=True)
    return ok, reason


@app.post("/api/arm/command")
async def control_arm_command(req: ArmCommandIn):
    """Gửi lệnh trực tiếp tới tay máy V3 Robot (/arm/command)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    ok, msg = bridge.send_arm_command(req.command)
    if not ok:
        raise HTTPException(status_code=400, detail=msg)
    await broadcast({
        "type": "notification",
        "data": {"level": "info", "text": f"🦾 {msg}"},
    })
    st = bridge.get_robot_status()
    return {
        "success": True,
        "message": msg,
        "arm_status": st.get("arm_status", "IDLE"),
        "attached_box": st.get("attached_box", ""),
        "arm_joints": st.get("arm_joints", []),
    }


@app.get("/api/arm/status")
async def get_arm_status_endpoint():
    """Trả trạng thái hiện tại của cánh tay robot và khớp nối."""
    if not bridge:
        return {"arm_status": "IDLE", "attached_box": "", "arm_joints": [0.000, -1.8918, 1.9647, 0.48, -0.48]}
    st = bridge.get_robot_status()
    return {
        "arm_status": st.get("arm_status", "IDLE"),
        "attached_box": st.get("attached_box", ""),
        "arm_joints": st.get("arm_joints", []),
    }


@app.get("/api/boxes")
async def get_boxes_endpoint():
    """Danh sách tất cả hộp hàng ArUco và vị trí kệ/tọa độ live trong kho."""
    boxes = bridge.get_boxes_state() if bridge else []
    return {"boxes": boxes, "auto_return_home": AUTO_RETURN_HOME}


@app.post("/api/boxes/randomize")
async def randomize_boxes_endpoint(req: Optional[RandomizeBoxesIn] = None):
    """Xếp ngẫu nhiên hộp hàng ArUco trên kệ (không chồng lấn) và cập nhật trực tiếp Gazebo."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    payload = req or RandomizeBoxesIn()
    ok, msg, boxes = await asyncio.to_thread(
        bridge.randomize_boxes_live, payload.count, payload.seed, payload.tiers
    )
    if not ok:
        raise HTTPException(status_code=500, detail=msg)
    payload = _boxes_and_racks_payload(boxes)
    _record_notif("in", msg)
    await broadcast({"type": "boxes_update", "data": payload})
    await broadcast({"type": "notification", "data": {"level": "success", "text": msg}})
    return {"success": True, "message": msg, "boxes": boxes}


@app.post("/api/boxes/pick")
async def pick_box_endpoint(req: BoxPickIn):
    """Điều khiển robot di chuyển tới hộp ArUco (hoặc tag kệ), gắp hàng và tự quay về HOME nếu bật."""
    global AUTO_RETURN_HOME
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")

    AUTO_RETURN_HOME = bool(req.return_home)
    cancel_ev = _start_new_mission_cancel()
    bridge.cancel_navigation()

    # Gắp tại chỗ nếu không truyền box_id và tag_id
    if req.box_id is None and req.tag_id is None:
        ok, msg = bridge.send_arm_command("pick")
        return {"success": ok, "message": msg}

    lookup_id = int(req.box_id) if req.box_id is not None else int(req.tag_id)
    tx, ty, tyaw, desc, shelf_tid = bridge.resolve_target_pose(lookup_id)
    if tx is None:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy vị trí cho mã #{lookup_id}")

    src_tier_num = 1
    if req.box_id is not None:
        for bx in bridge.get_boxes_state():
            if int(bx.get("aruco_id", -1)) == int(req.box_id):
                src_tier_num = int(bx.get("tier_num", 1) or 1)
                break

    _update_mission(
        active=True,
        action="pick",
        rack=f"Tag {shelf_tid}",
        tier=src_tier_num,
        col=1,
        tag_id=lookup_id,
        step=1,
        step_name="Thu tay & Di chuyển tới hộp hàng",
        progress=15,
        status_text=f"Đang điều hướng tới {desc} (Tầng {src_tier_num})...",
    )
    _record_notif("out", f"Bắt đầu nhiệm vụ gắp {desc} (Tầng {src_tier_num}).")

    def _pick_worker():
        try:
            if not bridge.attached_box_name:
                bridge.send_arm_command("home", silent=True)
            _update_mission(step=2, step_name="Di chuyển tới kệ chứa hàng", progress=35)
            ok_nav, reason_nav = bridge.navigate_and_wait(
                tx, ty, tyaw, timeout_s=65.0, cancel_event=cancel_ev
            )
            if not ok_nav or cancel_ev.is_set():
                _update_mission(active=False, step=2, step_name="Dừng di chuyển", progress=0, status_text=f"Hủy/Lỗi di chuyển: {reason_nav}")
                return

            with bridge.lock:
                seq_before = bridge.arm_status_seq
            if shelf_tid is not None:
                arm_cmd = f"pick_slot:{int(shelf_tid)}:{int(src_tier_num)}"
            elif req.tag_id is not None:
                arm_cmd = f"pick_slot:{int(req.tag_id)}:{int(src_tier_num)}"
            elif req.box_id is not None:
                arm_cmd = f"pick:{int(req.box_id)}:{int(src_tier_num)}"
            else:
                arm_cmd = "pick"
            _update_mission(
                step=3,
                step_name="Gắp hộp theo ArUco kệ + ROI camera",
                progress=65,
                status_text=f"Robot đã tới kệ Tag #{shelf_tid}, kiểm tra ROI & thực hiện {arm_cmd}...",
            )
            bridge.send_arm_command(arm_cmd)
            ok_arm, arm_res = bridge.wait_for_arm_status(
                ("PICKED:", "EMPTY:", "TIMEOUT"),
                timeout_s=45.0,
                cancel_event=cancel_ev,
                after_seq=seq_before,
            )
            if ok_arm and arm_res.startswith("PICKED:"):
                picked_name = arm_res.split(":", 1)[1].strip()
                if (not picked_name or picked_name == "MANUAL") and req.box_id is not None:
                    picked_name = f"box_id{int(req.box_id)}"
                bridge.record_box_picked(picked_name)
            _broadcast_boxes_and_racks()

            if cancel_ev.is_set():
                _update_mission(active=False, progress=0, status_text="Nhiệm vụ đã bị hủy.")
                return

            pick_msg = f"Kết quả gắp #{lookup_id}: {arm_res}"
            _record_notif("out", pick_msg)

            if req.return_home and not cancel_ev.is_set():
                ok_h, reason_h = _execute_return_home_in_worker(cancel_ev, tag_label=f"{pick_msg} → ")
                _broadcast_boxes_and_racks()
                if ok_h:
                    done_txt = f"✅ {pick_msg} & Robot đã về HOME an toàn!"
                    _update_mission(active=False, step=5, step_name="Hoàn tất & Đã về HOME", progress=100, status_text=done_txt)
                    _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": done_txt}})
                else:
                    _update_mission(active=False, step=5, step_name="Về HOME gián đoạn", progress=90, status_text=f"{pick_msg} | {reason_h}")
            else:
                _update_mission(
                    active=False,
                    step=5,
                    step_name="Hoàn tất gắp hàng" if arm_res.startswith("PICKED:") else "Gắp không thành công",
                    progress=100 if arm_res.startswith("PICKED:") else 70,
                    status_text=pick_msg,
                )
        except Exception as e:
            _update_mission(active=False, progress=0, status_text=f"Lỗi nhiệm vụ gắp hàng: {e}")

    threading.Thread(target=_pick_worker, daemon=True).start()
    return {"success": True, "message": f"Đang thực hiện gắp {desc}", "mission": CURRENT_MISSION}


@app.post("/api/boxes/deliver")
async def deliver_box_endpoint(req: BoxDeliverIn):
    """Chu trình trọn gói: Di chuyển tới Hộp ArUco -> Gắp -> Mang tới Tag đích (tự né ô đã có hàng) -> Thả -> Về HOME."""
    global AUTO_RETURN_HOME
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")

    AUTO_RETURN_HOME = bool(req.return_home)
    px, py, pyaw, pdesc, src_tag = bridge.resolve_target_pose(int(req.box_id))
    if px is None:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy vị trí hộp ArUco #{req.box_id}")

    boxes_list, occupied_tags = _get_boxes_and_occupied(exclude_box_id=int(req.box_id))
    src_box_tier = 1
    for bx in boxes_list:
        if int(bx.get("aruco_id", -1)) == int(req.box_id):
            src_box_tier = int(bx.get("tier_num", 1) or 1)
            break
    req_dest_tag = int(req.dest_tag)
    chosen_dest_tag = req_dest_tag
    redirect_note = ""
    if req_dest_tag in occupied_tags:
        rack_col = _TAG_TO_RACK_COL.get(req_dest_tag)
        free_tag = None
        if rack_col is not None:
            rack_key = rack_col[0]
            _, _, free_tag = _find_first_empty_slot([rack_key], rack_col[1], occupied_tags, exclude_tag=src_tag)
        if free_tag is None:
            raise HTTPException(
                status_code=409,
                detail=f"Kệ chứa Tag #{req_dest_tag} đã kín hết 3 cột trống! Vui lòng chọn ô kệ khác để không xếp chồng.",
            )
        chosen_dest_tag = int(free_tag)
        redirect_note = f" (Tag #{req_dest_tag} đã có hàng -> tự chuyển sang ô trống Tag #{chosen_dest_tag})"

    dx, dy, dyaw, ddesc, dst_tag = bridge.resolve_target_pose(chosen_dest_tag)
    if dx is None:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy vị trí Tag đích #{chosen_dest_tag}")

    cancel_ev = _start_new_mission_cancel()
    bridge.cancel_navigation()

    _update_mission(
        active=True,
        action="deliver",
        rack=f"Box #{req.box_id} -> Tag {dst_tag}",
        tier=1,
        col=1,
        tag_id=int(chosen_dest_tag),
        step=1,
        step_name="Đi lấy hộp hàng ArUco",
        progress=12,
        status_text=f"Đang di chuyển tới {pdesc}...{redirect_note}",
    )
    _record_notif("in", f"Bắt đầu giao Hộp #{req.box_id} tới {ddesc}.{redirect_note}")

    def _deliver_worker():
        try:
            if not bridge.attached_box_name:
                bridge.send_arm_command("home", silent=True)

            # Bước 1: Tới hộp
            ok1, r1 = bridge.navigate_and_wait(px, py, pyaw, timeout_s=65.0, cancel_event=cancel_ev)
            if not ok1 or cancel_ev.is_set():
                _update_mission(active=False, progress=0, status_text=f"Dừng khi đi tới hộp #{req.box_id}: {r1}")
                return

            # Bước 2: Gắp hộp
            with bridge.lock:
                seq1 = bridge.arm_status_seq
            _update_mission(
                step=2,
                step_name=f"Gắp kiện tại ô Tag #{src_tag}",
                progress=36,
                status_text=f"Đang xác thực ROI & gắp hộp trơn theo ArUco kệ Tag #{src_tag} ({pdesc})...",
            )
            deliver_pick_cmd = (
                f"pick_slot:{int(src_tag)}:{int(src_box_tier)}"
                if src_tag is not None
                else f"pick:{int(req.box_id)}:{int(src_box_tier)}"
            )
            bridge.send_arm_command(deliver_pick_cmd)
            ok_p, st_p = bridge.wait_for_arm_status(
                ("PICKED:", "EMPTY:", "TIMEOUT"),
                timeout_s=45.0,
                cancel_event=cancel_ev,
                after_seq=seq1,
            )
            picked_box_name = f"box_id{int(req.box_id)}"
            if ok_p and st_p.startswith("PICKED:"):
                raw_p = st_p.split(":", 1)[1].strip()
                if raw_p and raw_p != "MANUAL":
                    picked_box_name = raw_p
                bridge.record_box_picked(picked_box_name)
            _broadcast_boxes_and_racks()
            if cancel_ev.is_set():
                _update_mission(active=False, progress=0, status_text="Đã hủy nhiệm vụ giao hàng.")
                return
            if not st_p.startswith("PICKED:"):
                bridge.send_arm_command("home", silent=True)
                if req.return_home:
                    _execute_return_home_in_worker(cancel_ev, tag_label=f"Gắp hụt ({st_p}) → ")
                _update_mission(active=False, progress=40, status_text=f"⚠️ Không gắp được hộp #{req.box_id}: {st_p}")
                _emit_ws_from_thread({"type": "notification", "data": {"level": "warn", "text": f"⚠️ Gắp thất bại #{req.box_id}: {st_p}"}})
                return

            # Bước 3: Mang hộp tới Tag đích
            _update_mission(
                step=3,
                step_name=f"Vận chuyển tới Tag #{dst_tag}",
                progress=60,
                status_text=f"Đang mang hộp #{req.box_id} tới {ddesc}...",
            )
            ok2, r2 = bridge.navigate_and_wait(dx, dy, dyaw, timeout_s=65.0, cancel_event=cancel_ev)
            if not ok2 or cancel_ev.is_set():
                _update_mission(active=False, progress=60, status_text=f"Dừng khi chở hàng tới Tag #{dst_tag}: {r2}")
                return

            # Bước 4: Thả hộp xuống kệ đích
            with bridge.lock:
                seq2 = bridge.arm_status_seq
            _update_mission(
                step=4,
                step_name=f"Đặt hộp xuống Tag #{dst_tag}",
                progress=80,
                status_text=f"Đang đặt hộp #{req.box_id} xuống {ddesc}...",
            )
            bridge.send_arm_command(f"place:{int(dst_tag)}")
            ok_pl, st_pl = bridge.wait_for_arm_status(
                ("PLACED:", "EMPTY:", "TIMEOUT"),
                timeout_s=45.0,
                cancel_event=cancel_ev,
                after_seq=seq2,
            )
            if not ok_pl and st_pl == "TIMEOUT" and not cancel_ev.is_set():
                with bridge.lock:
                    seq_retry = bridge.arm_status_seq
                bridge.send_arm_command(f"place:{int(dst_tag)}")
                ok_pl, st_pl = bridge.wait_for_arm_status(
                    ("PLACED:", "EMPTY:", "TIMEOUT"),
                    timeout_s=35.0,
                    cancel_event=cancel_ev,
                    after_seq=seq_retry,
                )
            if ok_pl and st_pl.startswith("PLACED:"):
                raw_pl = st_pl.split(":", 1)[1].strip()
                pl_name = raw_pl if (raw_pl and raw_pl != "MANUAL") else picked_box_name
                bridge.record_box_placed(pl_name, int(dst_tag))
            _broadcast_boxes_and_racks()
            if cancel_ev.is_set():
                _update_mission(active=False, progress=0, status_text="Đã hủy khi đặt hàng.")
                return
            if not (ok_pl and st_pl.startswith("PLACED:")):
                warn_txt = f"⚠️ Không đặt được hộp #{req.box_id} xuống {ddesc}: {st_pl}"
                _record_notif("out", warn_txt)
                _update_mission(active=False, step=4, step_name="Đặt hàng không thành công", progress=80, status_text=warn_txt)
                _emit_ws_from_thread({"type": "notification", "data": {"level": "warn", "text": warn_txt}})
                return

            done_summary = f"Đã giao hộp #{req.box_id} tới {ddesc} ({st_pl})"
            _record_notif("in", done_summary)

            # Bước 5: Tự quay về HOME
            if req.return_home:
                ok_h, r_h = _execute_return_home_in_worker(cancel_ev, tag_label=f"{done_summary} → ")
                if ok_h:
                    final_txt = f"✅ Hoàn tất giao hộp #{req.box_id} → {ddesc} & Robot đã về trạm HOME!"
                    _update_mission(active=False, step=5, step_name="Hoàn tất & Đã về HOME", progress=100, status_text=final_txt)
                    _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": final_txt}})
                else:
                    _update_mission(active=False, step=5, step_name="Về HOME gián đoạn", progress=92, status_text=f"{done_summary} | {r_h}")
            else:
                _update_mission(active=False, step=5, step_name="Hoàn tất giao hàng", progress=100, status_text=f"✅ {done_summary}")
                _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": f"✅ {done_summary}"}})
        except Exception as e:
            _update_mission(active=False, progress=0, status_text=f"Lỗi chu trình giao hàng: {e}")

    threading.Thread(target=_deliver_worker, daemon=True).start()
    return {
        "success": True,
        "message": f"Đang thực hiện giao Hộp #{req.box_id} tới {ddesc}{redirect_note}",
        "mission": CURRENT_MISSION,
    }


# ── WebSocket Endpoint (Mục 8.3 & 8b.3) ─────────────────────────────────────
@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    ws_clients.add(ws)

    # Gửi ngay gói dữ liệu ban đầu khi client vừa kết nối
    try:
        if bridge:
            await ws.send_text(json.dumps({"type": "mode", "data": {"mode": bridge.current_mode}}))
            await ws.send_text(json.dumps({"type": "robot", "data": bridge.get_robot_status()}))
            meta = bridge.get_live_map_meta()
            if meta.get("version", 0) > 0:
                await ws.send_text(json.dumps({"type": "map_update", "data": meta}))
            if bridge.trail:
                await ws.send_text(json.dumps({"type": "trail", "data": {"points": bridge.trail}}))
        else:
            await ws.send_text(json.dumps({"type": "mode", "data": {"mode": "navigation"}}))

        if db:
            await ws.send_text(json.dumps({"type": "inventory", "data": db.get_inventory()}))
    except Exception:
        pass

    try:
        while True:
            # Lắng nghe tin nhắn từ client (ping / heartbeat)
            data = await ws.receive_text()
            if data == "ping":
                await ws.send_text(json.dumps({"type": "pong"}))
    except WebSocketDisconnect:
        ws_clients.discard(ws)
    except Exception:
        ws_clients.discard(ws)


# ── Bổ sung các Endpoint cho Giao diện Quản Lý Kho Mới (1 Kệ IN + 2 Kệ Lưu Kho + 2 Kệ OUT, rõ Tầng & Lỗi) ──
import datetime


def _build_tier_slots(rack_key: str, tag_ids: List[int], tiers: int) -> Dict[str, Dict[str, Dict[str, Any]]]:
    tier_slots: Dict[str, Dict[str, Dict[str, Any]]] = {}
    for t in range(1, tiers + 1):
        cols_map: Dict[str, Dict[str, Any]] = {}
        for col_idx, tid in enumerate(tag_ids, start=1):
            cols_map[str(col_idx)] = {
                "rack": rack_key,
                "tier": t,
                "col": col_idx,
                "tag_id": int(tid),
                "occupied": False,
                "item": "",
                "box_id": None,
                "boxes_count": 0,
                "status": "empty",  # "occupied" | "empty" | "error"
                "error": False,
                "error_msg": "",
                "error_source": "",
            }
        tier_slots[str(t)] = cols_map
    return tier_slots


def _build_legacy_slots(tag_ids: List[int]) -> Dict[int, Dict[str, Any]]:
    return {
        int(tid): {
            "tier": 1,
            "col": col_idx,
            "tag_id": int(tid),
            "occupied": False,
            "item": "",
            "error": False,
            "error_msg": "",
        }
        for col_idx, tid in enumerate(tag_ids, start=1)
    }


# Bộ nhớ trạng thái tồn kho của 4 kệ thực tế:
#   1 Kệ IN (2 tầng x 2 cột = 4 ô, 2 mã ArUco #0, #1)
#   1 Kệ Lưu Kho (2 tầng x 2 cột = 4 ô, 2 mã ArUco #3, #4)
#   2 Kệ OUT (mỗi kệ 1 tầng x 1 cột = 1 ô, mỗi kệ 1 mã ArUco #12 và #15)
RACK_STATE: Dict[str, Dict[str, Any]] = {
    "ke_in": {
        "name": "Kệ IN (Nhập Kho)",
        "short_name": "Kệ IN",
        "zone": "in",
        "location": "Tường Nam Tây • (1.17, -0.06)",
        "color": "lime_green",
        "tiers": 2,
        "cols": 2,
        "tag_ids": [0, 1],
        "slots": _build_legacy_slots([0, 1]),
        "tier_slots": _build_tier_slots("ke_in", [0, 1], 2),
    },
    "ke_1": {
        "name": "Kệ Lưu Kho",
        "short_name": "Kệ Lưu Kho",
        "zone": "storage",
        "location": "Tường Nam Đông • (4.37, -0.46)",
        "color": "blue_orange",
        "tiers": 2,
        "cols": 2,
        "tag_ids": [3, 4],
        "slots": _build_legacy_slots([3, 4]),
        "tier_slots": _build_tier_slots("ke_1", [3, 4], 2),
    },
}

OUT_STATION_STATE: Dict[str, Dict[str, Any]] = {
    "ke_out_1": {
        "name": "Kệ OUT 1 (Xuất Hàng 1)",
        "short_name": "Kệ OUT 1",
        "zone": "out",
        "location": "Tường Bắc Giữa • (2.05, 1.24)",
        "color": "orange",
        "tiers": 1,
        "cols": 1,
        "tag_ids": [12],
        "slots": _build_legacy_slots([12]),
        "tier_slots": _build_tier_slots("ke_out_1", [12], 1),
    },
    "ke_out_2": {
        "name": "Kệ OUT 2 (Xuất Hàng 2)",
        "short_name": "Kệ OUT 2",
        "zone": "out",
        "location": "Tường Đông • (5.56, 0.86)",
        "color": "orange",
        "tiers": 1,
        "cols": 1,
        "tag_ids": [15],
        "slots": _build_legacy_slots([15]),
        "tier_slots": _build_tier_slots("ke_out_2", [15], 1),
    },
}

# Theo dõi các lỗi gắn trên từng ô (rack_key, tier_num, col_num) và danh sách cảnh báo live
SLOT_ERRORS: Dict[Tuple[str, int, int], Dict[str, Any]] = {}
WAREHOUSE_ALERTS: List[Dict[str, Any]] = []

RECENT_NOTIFICATIONS = [
    {"time": "15:30:12", "type": "out", "msg": "Kệ OUT 1 (#12) & OUT 2 (#15) — mỗi kệ 1 tầng, 1 mã ArUco — đã sẵn sàng."},
    {"time": "15:28:45", "type": "in", "msg": "Bố cục 4 kệ (1 Kệ IN 2×2 + 1 Kệ Lưu Kho 2×2 + 2 Kệ OUT 1×1, tổng 6 mã ArUco) đã sẵn sàng."},
]

CURRENT_MISSION = {
    "active": False,
    "action": "inbound",
    "rack": "ke_in",
    "tier": 1,
    "col": 2,
    "tag_id": 1,
    "step": 0,
    "step_name": "Sẵn sàng",
    "progress": 0,
    "status_text": "Hệ thống đang ở trạng thái chờ lệnh tại HOME (0.00, 0.00).",
}


@app.get("/api/dashboard/summary")
async def get_dashboard_summary():
    """Lấy tổng hợp trạng thái cho Dashboard giao diện mới."""
    connected = bool(bridge and bridge.is_connected())
    pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    arm_status = "IDLE"
    attached_box = ""
    arm_joints = [0.000, -1.8918, 1.9647, 0.48, -0.48]
    path_points = []
    astar_points = []
    local_plan_points = []
    trail_points = []
    live_map_version = 0
    costmap_version = 0
    boxes_list = []

    if bridge:
        with bridge.lock:
            pose = {
                "x": round(bridge.latest_status["x"], 3),
                "y": round(bridge.latest_status["y"], 3),
                "yaw": round(bridge.latest_status["yaw"], 3),
            }
            arm_status = bridge.arm_status_text
            attached_box = bridge.attached_box_name
            arm_joints = list(bridge.latest_status.get("arm_joints", arm_joints))
            path_points = list(bridge.path_points)
            astar_points = list(bridge.astar_points)
            local_plan_points = list(bridge.local_plan_points)
            trail_points = list(bridge.trail)
            live_map_version = int(bridge.live_map_meta.get("version", 0))
            costmap_version = int(bridge.costmap_meta.get("version", 0))
            live_map_res = float(bridge.live_map_meta.get("resolution", MAP_METADATA["resolution"])) if live_map_version > 0 else float(MAP_METADATA["resolution"])
        boxes_list = bridge.get_boxes_state()
        _sync_rack_states_from_boxes(boxes_list, force_reset=True)
    else:
        live_map_res = float(MAP_METADATA["resolution"])
        # Đọc nhanh tồn kho từ manifest của hồ sơ map hiện hành khi chưa khởi tạo WebBridge
        p_info = MAP_PROFILES_INFO.get(ACTIVE_MAP_PROFILE, MAP_PROFILES_INFO["real_lab"])
        is_room_p = p_info.get("map_key") == "room"
        is_real_p = p_info.get("mode") == "real"
        if is_real_p:
            mf_name = "box_locations_real_room.yaml" if is_room_p else "box_locations_real_lab.yaml"
            mf_cands = [f"{_WS_ROOT}/src/reald_robotics_real/config/{mf_name}"]
        else:
            mf_name = "box_locations_map_phong_rieng.yaml" if is_room_p else "box_locations.yaml"
            mf_cands = [f"{_WS_ROOT}/src/reald_robotics_sim/config/{mf_name}"]
        for mfp in mf_cands:
            if os.path.isfile(mfp):
                try:
                    raw_mf = (yaml.safe_load(open(mfp, "r", encoding="utf-8")) or {}).get("boxes", {}) or {}
                    for bid_k, ent in sorted(raw_mf.items(), key=lambda kv: int(kv[0])):
                        ep = ent.get("pose", {}) or {}
                        t_raw = str(ent.get("tier") or "t1").lower()
                        t_n = 2 if t_raw in ("t2", "2") else 1
                        boxes_list.append({
                            "aruco_id": int(bid_k),
                            "model_name": str(ent.get("model_name") or f"box_id{bid_k}"),
                            "shelf_tag_id": ent.get("shelf_tag_id"),
                            "rack": ent.get("rack", ""),
                            "col_name": ent.get("col_name", ""),
                            "tier": "Tầng 2" if t_n == 2 else "Tầng 1",
                            "tier_num": t_n,
                            "tier_code": t_raw,
                            "held": False,
                            "live": False,
                            "x": float(ep.get("x", 0.0)),
                            "y": float(ep.get("y", 0.0)),
                            "z": float(ep.get("z", 0.125)),
                            "yaw": float(ep.get("yaw", 0.0)),
                        })
                except Exception:
                    pass
                break
        _sync_rack_states_from_boxes(boxes_list, force_reset=True)

    counts = _compute_warehouse_counts(boxes_list, attached_box=attached_box)

    return {
        "robot": {
            "connected": connected,
            "has_map": True,
            "map_name": MAP_METADATA.get("map_name", "warehouse_map.yaml"),
            "map_profile": ACTIVE_MAP_PROFILE,
            "map_profile_label": MAP_PROFILES_INFO.get(ACTIVE_MAP_PROFILE, MAP_PROFILES_INFO["real"])["label"],
            "map_resolution": live_map_res,
            "is_real_map": bool(MAP_METADATA.get("is_real_map", REAL_ROBOT_MODE)),
            "pose": pose,
            "is_enabled": bridge.is_robot_enabled if bridge else True,
            "is_estopped": bridge.is_estopped if bridge else False,
            "battery": 100,
            "nav_status": "Đang thực hiện" if (CURRENT_MISSION["active"]) else ("Sẵn sàng" if connected else "Chờ kết nối"),
            "arm_status": arm_status,
            "attached_box": attached_box,
            "arm_joints": arm_joints,
            "auto_return_home": AUTO_RETURN_HOME,
            "path": path_points,
            "astar_path": astar_points,
            "local_plan": local_plan_points,
            "trail": trail_points,
            "live_map_version": live_map_version,
            "costmap_version": costmap_version,
        },
        "boxes": boxes_list,
        "mission": CURRENT_MISSION,
        "scara": bridge.get_scara_state() if bridge else {
            "node_online": False,
            "connected": False,
            "port": "",
            "status": "DISCONNECTED",
            "homed": {"x": False, "y": False, "z": False},
            "pos_deg_mm": {"x": 0.0, "y": 0.0, "z": 0.0},
            "limits": {"x": 0, "y": 0, "z": 0, "zmax": 0},
            "holding_box": False,
        },
        "real_pick": dict(REAL_PICK_STATUS),
        "counts": counts,
        "racks_in": RACK_STATE,
        "racks_out": OUT_STATION_STATE,
        "alerts": list(WAREHOUSE_ALERTS),
        "notifications": RECENT_NOTIFICATIONS[:12],
    }


class DirectMissionIn(BaseModel):
    action: str  # "inbound" hoặc "outbound"
    # Legacy / Direct format
    rack: Optional[str] = None
    tier: Optional[int] = 1
    col: Optional[int] = 1
    return_home: bool = True

    # Detailed 2-way format:
    from_rack: Optional[str] = None
    from_tier: Optional[int] = 1
    from_col: Optional[int] = 2

    to_rack: Optional[str] = None
    to_tier: Optional[int] = 1
    to_col: Optional[int] = 2

    # Khi strict=True (mặc định từ Mục 2), kiểm tra chính xác đúng ô nguồn/đích & báo lỗi rõ nếu trống/đầy/lỗi
    strict: Optional[bool] = None

    # Tham số đồng bộ từ Mục 1 khi chạy Robot Thật (ArUco + SCARA Mega 2560)
    approach_cm: Optional[float] = 10.0
    align_distance_cm: Optional[float] = 20.0
    use_aruco_align: Optional[bool] = True
    allow_virtual_arm: Optional[bool] = True


RACK_SLOT_TAGS = {
    "ke_in": {1: 0, 2: 1},
    "ke_in_1": {1: 0, 2: 1},
    "ke_in_2": {1: 3, 2: 4},
    "ke_1": {1: 3, 2: 4},
    "ke_luu_kho": {1: 3, 2: 4},
    "ke_out_1": {1: 12},
    "ke_out_2": {1: 15},
    "home": {1: 45},
}

_CANONICAL_TAG_TO_RACK_COL: Dict[int, Tuple[str, int]] = {
    0: ("ke_in", 1),
    1: ("ke_in", 2),
    3: ("ke_1", 1),
    4: ("ke_1", 2),
    12: ("ke_out_1", 1),
    15: ("ke_out_2", 1),
}

_TAG_TO_RACK_COL: Dict[int, Tuple[str, int]] = dict(_CANONICAL_TAG_TO_RACK_COL)

RACK_DISPLAY_NAMES = {
    "ke_in": "Kệ IN",
    "ke_in_1": "Kệ IN",
    "ke_in_2": "Kệ Lưu Kho",
    "ke_1": "Kệ Lưu Kho",
    "ke_luu_kho": "Kệ Lưu Kho",
    "ke_out_1": "Kệ OUT 1",
    "ke_out_2": "Kệ OUT 2",
    "home": "Trạm HOME (0, 0)",
}


def _normalize_rack_key(rack_key: Optional[str], default: str) -> str:
    rk = (rack_key or default).strip().lower()
    if rk in ("ke_in_1", "in", "in1"):
        return "ke_in"
    if rk in ("ke_in_2", "ke_luu_kho", "storage", "luu_kho"):
        return "ke_1"
    return rk


def _get_rack_store(rack_key: str) -> Optional[Dict[str, Any]]:
    if rack_key in RACK_STATE:
        return RACK_STATE[rack_key]
    if rack_key in OUT_STATION_STATE:
        return OUT_STATION_STATE[rack_key]
    return None


def _get_tier_slot_obj(rack_key: str, tier: int, col: int) -> Optional[Dict[str, Any]]:
    store = _get_rack_store(rack_key)
    if not store:
        return None
    t_str = "1" if rack_key.startswith("ke_out") else str(2 if int(tier or 1) == 2 else 1)
    return store.get("tier_slots", {}).get(t_str, {}).get(str(int(col or 1)))


def _format_slot_label(rack_key: str, tier: int, col: int, tag_id: Optional[int] = None) -> str:
    rname = RACK_DISPLAY_NAMES.get(rack_key, rack_key)
    tid = tag_id if tag_id is not None else RACK_SLOT_TAGS.get(rack_key, {}).get(col)
    if rack_key.startswith("ke_out"):
        return f"{rname} [Khay {col} • Tag #{tid}]"
    return f"{rname} [Tầng {tier}, Cột {col} • Tag #{tid}]"


def _set_slot_error(rack_key: str, tier: int, col: int, message: str, source: str = "manual") -> None:
    rk = _normalize_rack_key(rack_key, rack_key)
    t_i = 1 if rk.startswith("ke_out") else (2 if int(tier or 1) == 2 else 1)
    c_i = max(1, min(3, int(col or 1)))
    SLOT_ERRORS[(rk, t_i, c_i)] = {
        "message": str(message or "Ô kệ đang báo lỗi"),
        "source": str(source or "manual"),
        "time": datetime.datetime.now().strftime("%H:%M:%S"),
    }


def _clear_slot_error(rack_key: str, tier: int, col: int) -> None:
    rk = _normalize_rack_key(rack_key, rack_key)
    t_i = 1 if rk.startswith("ke_out") else (2 if int(tier or 1) == 2 else 1)
    c_i = max(1, min(3, int(col or 1)))
    SLOT_ERRORS.pop((rk, t_i, c_i), None)


def _extract_box_tier_num(box: Dict[str, Any], tid: int) -> int:
    if int(tid) >= 12:
        return 1
    if box.get("tier_num") is not None:
        return 2 if int(box["tier_num"]) == 2 else 1
    raw_t = str(box.get("tier") or "").strip().lower()
    if raw_t in ("t2", "2", "tầng 2", "tang 2"):
        return 2
    if float(box.get("z", 0.125)) >= 0.185:
        return 2
    return 1


def _sync_rack_states_from_boxes(
    boxes_list: List[Dict[str, Any]],
    force_reset: bool = True,
) -> None:
    """Đồng bộ RACK_STATE và OUT_STATION_STATE chính xác theo từng (kệ, tầng, cột) và phát hiện lỗi."""
    global WAREHOUSE_ALERTS
    alerts: List[Dict[str, Any]] = []

    if force_reset or boxes_list:
        for store in (*RACK_STATE.values(), *OUT_STATION_STATE.values()):
            for t_map in store["tier_slots"].values():
                for slot in t_map.values():
                    slot["occupied"] = False
                    slot["item"] = ""
                    slot["box_id"] = None
                    slot["boxes_count"] = 0
                    slot["status"] = "empty"
                    slot["error"] = False
                    slot["error_msg"] = ""
                    slot["error_source"] = ""
            for slot in store["slots"].values():
                slot["occupied"] = False
                slot["item"] = ""
                slot["error"] = False
                slot["error_msg"] = ""

    # 1. Đổ dữ liệu hộp thực tế từ Gazebo / manifest vào đúng (kệ, tầng, cột)
    slot_boxes_map: Dict[Tuple[str, int, int], List[Dict[str, Any]]] = {}
    for b in boxes_list:
        if b.get("held"):
            continue
        raw_tid = b.get("shelf_tag_id")
        bid = b.get("aruco_id")
        if raw_tid is None:
            alerts.append({
                "id": f"misplaced_{bid}",
                "level": "error",
                "source": "position",
                "rack": "corridor",
                "rack_name": "Ngoài kệ (Hành lang)",
                "tier": 0,
                "col": 0,
                "tag_id": None,
                "box_id": bid,
                "message": f"Kiện #{bid} đang nằm lệch ngoài kệ ({b.get('x', 0):.2f}, {b.get('y', 0):.2f})!",
                "time": datetime.datetime.now().strftime("%H:%M:%S"),
            })
            continue
        tid = int(raw_tid)
        rc = _CANONICAL_TAG_TO_RACK_COL.get(tid)
        if rc is None:
            continue
        rk, col_num = rc
        t_num = _extract_box_tier_num(b, tid)
        slot_boxes_map.setdefault((rk, t_num, col_num), []).append(b)

    for (rk, t_num, col_num), blist in slot_boxes_map.items():
        slot = _get_tier_slot_obj(rk, t_num, col_num)
        if not slot:
            continue
        first_b = blist[0]
        bid = first_b.get("aruco_id")
        slot["occupied"] = True
        slot["box_id"] = bid
        slot["boxes_count"] = len(blist)
        slot["item"] = f"Kiện #{bid}" if len(blist) == 1 else f"Chồng {len(blist)} kiện (#{bid}+)"
        slot["status"] = "occupied"
        if len(blist) > 1:
            ids_txt = ", ".join(f"#{x.get('aruco_id')}" for x in blist)
            msg = f"Lỗi chồng {len(blist)} hộp cùng ô ({ids_txt})"
            slot["error"] = True
            slot["error_msg"] = msg
            slot["error_source"] = "stack"
            slot["status"] = "error"
            alerts.append({
                "id": f"stack_{rk}_{t_num}_{col_num}",
                "level": "error",
                "source": "stack",
                "rack": rk,
                "rack_name": RACK_DISPLAY_NAMES.get(rk, rk),
                "tier": t_num,
                "col": col_num,
                "tag_id": slot["tag_id"],
                "box_id": bid,
                "message": f"{_format_slot_label(rk, t_num, col_num, slot['tag_id'])}: {msg}",
                "time": datetime.datetime.now().strftime("%H:%M:%S"),
            })

    # 2. Áp các cờ lỗi ô kệ (gắp hụt / camera ROI báo trống / đặt lỗi / người vận hành đánh dấu lỗi)
    for (rk, t_num, col_num), err_info in list(SLOT_ERRORS.items()):
        slot = _get_tier_slot_obj(rk, t_num, col_num)
        if not slot:
            continue
        slot["error"] = True
        slot["error_msg"] = err_info["message"]
        slot["error_source"] = err_info["source"]
        slot["status"] = "error"
        alerts.append({
            "id": f"slot_err_{rk}_{t_num}_{col_num}",
            "level": "error",
            "source": err_info["source"],
            "rack": rk,
            "rack_name": RACK_DISPLAY_NAMES.get(rk, rk),
            "tier": t_num,
            "col": col_num,
            "tag_id": slot["tag_id"],
            "box_id": slot.get("box_id"),
            "message": f"{_format_slot_label(rk, t_num, col_num, slot['tag_id'])}: {err_info['message']}",
            "time": err_info.get("time", ""),
        })

    # 3. Đồng bộ lại slots dạng legacy (theo tag_id cho bản đồ 2D ở Mục 1)
    for rk, store in (*RACK_STATE.items(), *OUT_STATION_STATE.items()):
        for col_idx, tid in enumerate(store["tag_ids"], start=1):
            t_entries = [
                store["tier_slots"][str(t)][str(col_idx)]
                for t in range(1, store["tiers"] + 1)
            ]
            occ_entries = [s for s in t_entries if s["occupied"]]
            err_entries = [s for s in t_entries if s["error"]]
            legacy_slot = store["slots"][int(tid)]
            legacy_slot["occupied"] = len(occ_entries) > 0
            legacy_slot["item"] = ", ".join(
                f"T{s['tier']}:{s['item']}" if store["tiers"] > 1 else s["item"]
                for s in occ_entries
            )
            legacy_slot["error"] = len(err_entries) > 0
            legacy_slot["error_msg"] = err_entries[0]["error_msg"] if err_entries else ""

    WAREHOUSE_ALERTS = alerts


def _compute_warehouse_counts(
    boxes_list: List[Dict[str, Any]],
    attached_box: str = "",
) -> Dict[str, int]:
    ke_in_occ = sum(
        1
        for t_map in RACK_STATE["ke_in"]["tier_slots"].values()
        for s in t_map.values()
        if s["occupied"]
    )
    storage_occ = sum(
        1
        for rk in ("ke_1",)
        if rk in RACK_STATE
        for t_map in RACK_STATE[rk]["tier_slots"].values()
        for s in t_map.values()
        if s["occupied"]
    )
    out_occ = sum(
        1
        for st in OUT_STATION_STATE.values()
        for t_map in st["tier_slots"].values()
        for s in t_map.values()
        if s["occupied"]
    )
    slot_err_cnt = sum(
        1
        for store in (*RACK_STATE.values(), *OUT_STATION_STATE.values())
        for t_map in store["tier_slots"].values()
        for s in t_map.values()
        if s["error"]
    )
    ke_in_cap = RACK_STATE["ke_in"]["tiers"] * RACK_STATE["ke_in"]["cols"]
    storage_cap = sum(RACK_STATE[rk]["tiers"] * RACK_STATE[rk]["cols"] for rk in ("ke_1",) if rk in RACK_STATE)
    out_cap = sum(st["tiers"] * st["cols"] for st in OUT_STATION_STATE.values())
    total_slots = ke_in_cap + storage_cap + out_cap  # 4 (ke_in) + 4 (ke_1) + 2 (ke_out_1, ke_out_2) = 10
    occ_total = ke_in_occ + storage_occ + out_occ
    held_cnt = 1 if (attached_box or any(b.get("held") for b in boxes_list)) else 0
    return {
        "in_stock": ke_in_occ + storage_occ,
        "in_capacity": ke_in_cap + storage_cap,
        "out_stock": out_occ,
        "out_capacity": out_cap,
        "ke_in_stock": ke_in_occ,
        "ke_in_capacity": ke_in_cap,
        "storage_stock": storage_occ,
        "storage_capacity": storage_cap,
        "held_count": held_cnt,
        "occupied_total": occ_total,
        "empty_total": max(0, total_slots - occ_total),
        "error_count": max(slot_err_cnt, len(WAREHOUSE_ALERTS)),
        "total_slots": total_slots,
    }


def _boxes_and_racks_payload(
    boxes_list: Optional[List[Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """Đồng bộ RACK_STATE / OUT_STATION_STATE và tạo gói payload WebSocket boxes_update."""
    cur_boxes = (
        list(boxes_list)
        if boxes_list is not None
        else (bridge.get_boxes_state() if bridge else [])
    )
    _sync_rack_states_from_boxes(cur_boxes, force_reset=bool(bridge is not None))
    attached_box = bridge.attached_box_name if bridge else ""
    counts = _compute_warehouse_counts(cur_boxes, attached_box=attached_box)
    return {
        "boxes": cur_boxes,
        "racks_in": RACK_STATE,
        "racks_out": OUT_STATION_STATE,
        "alerts": list(WAREHOUSE_ALERTS),
        "counts": counts,
    }


def _broadcast_boxes_and_racks(
    boxes_list: Optional[List[Dict[str, Any]]] = None,
) -> List[Dict[str, Any]]:
    """Đồng bộ RACK_STATE / OUT_STATION_STATE theo vị trí hộp mới nhất và phát WebSocket tức thì."""
    payload = _boxes_and_racks_payload(boxes_list)
    _emit_ws_from_thread({"type": "boxes_update", "data": payload})
    return payload["boxes"]


def _get_boxes_and_occupied(
    exclude_box_id: Optional[int] = None,
) -> Tuple[List[Dict[str, Any]], Dict[int, Dict[str, Any]]]:
    """Lấy danh sách hộp sống và bản đồ các shelf_tag_id đang có hộp nằm sẵn (Tầng 1/Khay cho legacy)."""
    boxes_list = bridge.get_boxes_state() if bridge else []
    _sync_rack_states_from_boxes(boxes_list, force_reset=bool(bridge is not None))
    occupied: Dict[int, Dict[str, Any]] = {}
    if boxes_list:
        for b in boxes_list:
            if b.get("held"):
                continue
            if exclude_box_id is not None and int(b.get("aruco_id", -1)) == int(exclude_box_id):
                continue
            raw_tid = b.get("shelf_tag_id")
            if raw_tid is not None:
                tid = int(raw_tid)
                t_num = _extract_box_tier_num(b, tid)
                if t_num == 1 or tid >= 12:
                    occupied.setdefault(tid, b)
        return boxes_list, occupied

    for rinfo in RACK_STATE.values():
        for tid, slot in rinfo["slots"].items():
            if slot.get("occupied"):
                occupied[int(tid)] = {"shelf_tag_id": int(tid), "item": slot.get("item", "")}
    for st in OUT_STATION_STATE.values():
        for tid, slot in st["slots"].items():
            if slot.get("occupied"):
                occupied[int(tid)] = {"shelf_tag_id": int(tid), "item": slot.get("item", "")}
    return boxes_list, occupied


def _get_occupied_by_tier(
    exclude_box_id: Optional[int] = None,
) -> Tuple[List[Dict[str, Any]], Dict[Tuple[str, int, int], Dict[str, Any]]]:
    """Trả bản đồ (rack_key, tier_num, col_num) -> thông tin hộp hàng hiện đang chiếm ô."""
    boxes_list = bridge.get_boxes_state() if bridge else []
    _sync_rack_states_from_boxes(boxes_list, force_reset=bool(bridge is not None))
    occupied: Dict[Tuple[str, int, int], Dict[str, Any]] = {}
    if bridge is not None:
        for b in boxes_list:
            if b.get("held"):
                continue
            if exclude_box_id is not None and int(b.get("aruco_id", -1)) == int(exclude_box_id):
                continue
            raw_tid = b.get("shelf_tag_id")
            if raw_tid is None:
                continue
            tid = int(raw_tid)
            rc = _CANONICAL_TAG_TO_RACK_COL.get(tid)
            if rc is None:
                continue
            rk, col_num = rc
            t_num = _extract_box_tier_num(b, tid)
            occupied.setdefault((rk, t_num, col_num), b)
        return boxes_list, occupied

    for rk, store in (*RACK_STATE.items(), *OUT_STATION_STATE.items()):
        for t_str, cols_map in store["tier_slots"].items():
            for c_str, slot in cols_map.items():
                if slot.get("occupied"):
                    occupied[(rk, int(t_str), int(c_str))] = {
                        "shelf_tag_id": slot["tag_id"],
                        "aruco_id": slot.get("box_id"),
                        "item": slot.get("item", ""),
                        "tier_num": int(t_str),
                    }
    return boxes_list, occupied


def _find_first_occupied_slot(
    rack_order: List[str],
    preferred_col: int,
    occupied_tags: Dict[int, Dict[str, Any]],
) -> Tuple[Optional[str], Optional[int], Optional[int], Optional[Dict[str, Any]]]:
    for idx, rk in enumerate(rack_order):
        cols = RACK_SLOT_TAGS.get(rk, {})
        col_seq = [preferred_col] + [c for c in (1, 2, 3) if c != preferred_col] if idx == 0 else [1, 2, 3]
        for c in col_seq:
            tid = cols.get(c)
            if tid is not None and tid in occupied_tags:
                return rk, c, tid, occupied_tags[tid]
    return None, None, None, None


def _find_first_empty_slot(
    rack_order: List[str],
    preferred_col: int,
    occupied_tags: Dict[int, Dict[str, Any]],
    exclude_tag: Optional[int] = None,
) -> Tuple[Optional[str], Optional[int], Optional[int]]:
    for idx, rk in enumerate(rack_order):
        cols = RACK_SLOT_TAGS.get(rk, {})
        col_seq = [preferred_col] + [c for c in (1, 2, 3) if c != preferred_col] if idx == 0 else [1, 2, 3]
        for c in col_seq:
            tid = cols.get(c)
            if tid is None:
                continue
            if exclude_tag is not None and tid == int(exclude_tag):
                continue
            if tid not in occupied_tags:
                return rk, c, tid
    return None, None, None


@app.post("/api/mission/start")
async def start_direct_mission(data: DirectMissionIn):
    """Bắt đầu nhiệm vụ điều phối robot Nhập / Xuất kho theo đúng (kệ, tầng, cột) và kiểm tra chặt chẽ lỗi ô."""
    global CURRENT_MISSION

    if bridge:
        if bridge.is_estopped:
            raise HTTPException(status_code=403, detail="❌ Robot đang ở trạng thái E-STOP! Vui lòng mở khóa trước khi phát lệnh.")
        if not bridge.is_robot_enabled:
            raise HTTPException(status_code=403, detail="❌ Công tắc ENABLE đang TẮT! Hãy gạt ENABLE ON để robot chạy.")
        if bridge.attached_box_name:
            raise HTTPException(
                status_code=409,
                detail=f"❌ Tay máy đang giữ hộp {bridge.attached_box_name}! Hãy thả hộp đang giữ trước khi phát lệnh mới.",
            )

    is_explicit = (data.from_rack is not None and data.to_rack is not None)
    strict_mode = bool(data.strict) if data.strict is not None else is_explicit

    if data.action == "inbound":
        req_src_rack = _normalize_rack_key(data.from_rack, "ke_in")
        req_src_tier = 1 if req_src_rack.startswith("ke_out") else (2 if int(data.from_tier or 1) == 2 else 1)
        req_src_col = max(1, min(3, int(data.from_col or 2)))

        req_dst_rack = _normalize_rack_key(data.to_rack or data.rack, "ke_1")
        req_dst_tier = 1 if req_dst_rack.startswith("ke_out") else (2 if int(data.to_tier or data.tier or 1) == 2 else 1)
        req_dst_col = max(1, min(3, int(data.to_col or data.col or 2)))
    else:  # outbound
        req_src_rack = _normalize_rack_key(data.from_rack or data.rack, "ke_1")
        req_src_tier = 1 if req_src_rack.startswith("ke_out") else (2 if int(data.from_tier or data.tier or 1) == 2 else 1)
        req_src_col = max(1, min(3, int(data.from_col or data.col or 2)))

        req_dst_rack = _normalize_rack_key(data.to_rack, "ke_out_1")
        req_dst_tier = 1 if req_dst_rack.startswith("ke_out") else (2 if int(data.to_tier or 1) == 2 else 1)
        req_dst_col = max(1, min(3, int(data.to_col or 2)))

    _, occupied_by_tier = _get_occupied_by_tier()
    auto_note = ""

    if strict_mode:
        src_rack, src_tier, src_col = req_src_rack, req_src_tier, req_src_col
        dst_rack, dst_tier, dst_col = req_dst_rack, req_dst_tier, req_dst_col
        src_tag = RACK_SLOT_TAGS.get(src_rack, {}).get(src_col)
        dst_tag = RACK_SLOT_TAGS.get(dst_rack, {}).get(dst_col)

        if src_tag is None:
            raise HTTPException(status_code=400, detail=f"❌ Kệ nguồn '{src_rack}' không hợp lệ!")
        if dst_tag is None:
            raise HTTPException(status_code=400, detail=f"❌ Kệ đích '{dst_rack}' không hợp lệ!")
        if (src_rack, src_tier, src_col) == (dst_rack, dst_tier, dst_col):
            raise HTTPException(
                status_code=400,
                detail=f"❌ Lỗi trùng vị trí: Ô nguồn và ô đích đều là {_format_slot_label(src_rack, src_tier, src_col, src_tag)}!",
            )

        src_key = (src_rack, src_tier, src_col)
        dst_key = (dst_rack, dst_tier, dst_col)
        src_lbl = _format_slot_label(src_rack, src_tier, src_col, src_tag)
        dst_lbl = _format_slot_label(dst_rack, dst_tier, dst_col, dst_tag)

        if src_key in SLOT_ERRORS:
            raise HTTPException(
                status_code=409,
                detail=f"❌ Ô nguồn {src_lbl} đang CÓ LỖI ({SLOT_ERRORS[src_key]['message']})! Hãy kiểm tra hoặc gỡ lỗi trước.",
            )
        if src_key not in occupied_by_tier:
            raise HTTPException(
                status_code=409,
                detail=f"❌ LỖI Ô NGUỒN: {src_lbl} hiện đang TRỐNG — không có hàng để lấy!",
            )
        if dst_key in SLOT_ERRORS:
            raise HTTPException(
                status_code=409,
                detail=f"❌ Ô đích {dst_lbl} đang CÓ LỖI ({SLOT_ERRORS[dst_key]['message']})! Vui lòng chọn ô khác hoặc gỡ lỗi.",
            )
        if dst_key in occupied_by_tier:
            occ_b = occupied_by_tier[dst_key]
            occ_item = f"Kiện #{occ_b.get('aruco_id')}" if occ_b.get("aruco_id") is not None else (occ_b.get("item") or "hàng sẵn có")
            raise HTTPException(
                status_code=409,
                detail=f"❌ LỖI Ô ĐÍCH: {dst_lbl} đã CÓ HÀNG ({occ_item}) — không thể đặt chồng!",
            )
        src_box = occupied_by_tier[src_key]
    else:
        _, occupied_tags = _get_boxes_and_occupied()
        src_tier = req_src_tier
        dst_tier = req_dst_tier
        if data.action == "inbound":
            src_order = [req_src_rack] + [r for r in ("ke_in", "ke_1") if r != req_src_rack]
            src_rack, src_col, src_tag, src_box = _find_first_occupied_slot(
                src_order, req_src_col, occupied_tags
            )
            if src_tag is None:
                raise HTTPException(
                    status_code=409,
                    detail=f"{RACK_DISPLAY_NAMES.get(req_src_rack, req_src_rack)} hiện đang trống, không còn thùng hàng để lấy!",
                )
            dst_order = [req_dst_rack] + [r for r in ("ke_1",) if r != req_dst_rack]
            dst_rack, dst_col, dst_tag = _find_first_empty_slot(
                dst_order, req_dst_col, occupied_tags, exclude_tag=src_tag
            )
            if dst_tag is None:
                raise HTTPException(
                    status_code=409,
                    detail="Tất cả các ô trên Kệ Lưu Kho đã đầy! Không thể nhập thêm để tránh xếp chồng.",
                )
        else:
            src_order = [req_src_rack] + [r for r in ("ke_1", "ke_in") if r != req_src_rack]
            src_rack, src_col, src_tag, src_box = _find_first_occupied_slot(
                src_order, req_src_col, occupied_tags
            )
            if src_tag is None:
                raise HTTPException(
                    status_code=409,
                    detail="Không tìm thấy thùng hàng nào trên Kệ Lưu Kho hoặc Kệ IN để xuất kho!",
                )
            dst_order = [req_dst_rack] + [r for r in ("ke_out_1", "ke_out_2") if r != req_dst_rack]
            dst_rack, dst_col, dst_tag = _find_first_empty_slot(
                dst_order, req_dst_col, occupied_tags, exclude_tag=src_tag
            )
            if dst_tag is None:
                raise HTTPException(
                    status_code=409,
                    detail="Tất cả các khay Kệ Xuất (OUT 1, OUT 2) đều đã có hàng! Hãy dọn khay trước khi xuất tiếp.",
                )
        req_dst_tag_orig = RACK_SLOT_TAGS.get(req_dst_rack, {}).get(req_dst_col)
        if req_dst_tag_orig is not None and int(dst_tag) != int(req_dst_tag_orig):
            auto_note = f" (Ô Tag #{req_dst_tag_orig} đã có hàng -> tự chọn ô trống Tag #{dst_tag})"

    src_box_id = src_box.get("aruco_id") if isinstance(src_box, dict) else None

    cancel_ev = _start_new_mission_cancel()
    if bridge:
        bridge.cancel_navigation()

    src_name = RACK_DISPLAY_NAMES.get(src_rack, src_rack)
    dst_name = RACK_DISPLAY_NAMES.get(dst_rack, dst_rack)

    src_x, src_y, src_yaw = 1.17, 0.40, -math.pi / 2.0
    src_desc = _format_slot_label(src_rack, src_tier, src_col, src_tag)

    dst_x, dst_y, dst_yaw = 2.05, 0.78, math.pi / 2.0
    dst_desc = _format_slot_label(dst_rack, dst_tier, dst_col, dst_tag)

    if bridge:
        rx1, ry1, ryaw1, _, _ = bridge.resolve_target_pose(int(src_tag))
        if rx1 is not None:
            src_x, src_y, src_yaw = rx1, ry1, ryaw1

        rx2, ry2, ryaw2, _, _ = bridge.resolve_target_pose(int(dst_tag))
        if rx2 is not None:
            dst_x, dst_y, dst_yaw = rx2, ry2, ryaw2

    action_label = "Nhập hàng" if data.action == "inbound" else "Xuất hàng"

    _update_mission(
        active=True,
        action=data.action,
        rack=dst_rack if data.action == "inbound" else src_rack,
        tier=dst_tier if data.action == "inbound" else src_tier,
        col=dst_col if data.action == "inbound" else src_col,
        tag_id=dst_tag if data.action == "inbound" else src_tag,
        step=1,
        step_name="Tiếp nhận lệnh & Lập đường đi (A*)",
        progress=20,
        status_text=f"Bắt đầu {action_label}: {src_desc} ➔ {dst_desc}...{auto_note}",
    )
    _record_notif(
        "in" if data.action == "inbound" else "out",
        f"Lệnh {action_label} mới: {src_desc} ➔ {dst_desc}.{auto_note}",
    )

    if bridge and bridge.is_connected():
        # Khi ở chế độ Robot Thật (real_lab / real_room hoặc USE_SIM_TIME=false),
        # chuyển thẳng sang quy trình Robot Thật (Nav2 + Căn ArUco từng kệ + SCARA Mega 2560 T1/T2)
        # thay vì gửi /arm/command kiểu Gazebo (arm_pick_node.py không chạy trên robot thật)!
        if REAL_ROBOT_MODE or (not bridge.use_sim_time):
            real_req = RealPickTransferIn(
                src_shelf=src_rack,
                src_col=int(src_col),
                src_tier=int(src_tier),
                dst_shelf=dst_rack,
                dst_col=int(dst_col),
                dst_tier=int(dst_tier),
                approach_cm=float(data.approach_cm if data.approach_cm is not None else 10.0),
                return_home=bool(data.return_home),
                skip_nav=False,
                allow_virtual_arm=bool(data.allow_virtual_arm if data.allow_virtual_arm is not None else True),
                use_aruco_align=bool(data.use_aruco_align if data.use_aruco_align is not None else True),
                align_distance_cm=float(data.align_distance_cm if data.align_distance_cm is not None else 20.0),
            )
            await api_real_pick_transfer(real_req)
            return {"success": True, "mission": CURRENT_MISSION}

        def _real_mission_worker():
            try:
                if not bridge.attached_box_name:
                    bridge.send_arm_command("home", silent=True)

                # ── 1. Chặng 1: Di chuyển tới Kệ Nguồn để lấy hàng ──
                _update_mission(
                    step=2,
                    step_name=f"Di chuyển tới {src_name} (Tầng {src_tier})",
                    progress=25,
                    status_text=f"Robot đang tới {src_desc} để lấy hàng..."
                )
                ok1, r1 = bridge.navigate_and_wait(src_x, src_y, src_yaw, timeout_s=65.0, cancel_event=cancel_ev)
                if not ok1 or cancel_ev.is_set():
                    _update_mission(active=False, progress=0, status_text=f"Dừng khi đi tới nguồn: {r1}")
                    return

                # ── 2. Thao tác gắp hàng tại Kệ Nguồn ──
                with bridge.lock:
                    seq1 = bridge.arm_status_seq
                _update_mission(
                    step=3,
                    step_name=f"Gắp hộp Tầng {src_tier} (ArUco kệ + ROI)",
                    progress=45,
                    status_text=f"Đang kiểm tra & gắp hộp trơn tại {src_desc}..."
                )
                pick_cmd = f"pick_slot:{int(src_tag)}:{int(src_tier)}" if src_tag is not None else "pick"
                bridge.send_arm_command(pick_cmd)
                ok_p, st_p = bridge.wait_for_arm_status(("PICKED:", "EMPTY:", "TIMEOUT"), timeout_s=45.0, cancel_event=cancel_ev, after_seq=seq1)
                picked_box_name = f"box_id{int(src_box_id)}" if src_box_id is not None else ""
                if ok_p and st_p.startswith("PICKED:"):
                    raw_p = st_p.split(":", 1)[1].strip()
                    if raw_p and raw_p != "MANUAL":
                        picked_box_name = raw_p
                    _clear_slot_error(src_rack, src_tier, src_col)
                    if picked_box_name:
                        bridge.record_box_picked(picked_box_name)

                _broadcast_boxes_and_racks()
                if cancel_ev.is_set():
                    _update_mission(active=False, progress=0, status_text="Đã hủy nhiệm vụ.")
                    return
                if not (ok_p and st_p.startswith("PICKED:")):
                    err_reason = (
                        "Camera ROI báo ô TRỐNG"
                        if "_ROI" in str(st_p)
                        else ("Đầu kẹp gắp hụt hộp" if "MISS_" in str(st_p) else f"Gắp thất bại ({st_p})")
                    )
                    _set_slot_error(src_rack, src_tier, src_col, err_reason, source="sensor")
                    _broadcast_boxes_and_racks()
                    bridge.send_arm_command("home", silent=True)
                    if data.return_home:
                        _execute_return_home_in_worker(cancel_ev, tag_label=f"Gắp hụt ({st_p}) → ")
                    warn_p = f"⚠️ Lỗi gắp tại {src_desc}: {err_reason}"
                    _record_notif("out", warn_p)
                    _update_mission(active=False, step=3, step_name="Gắp không thành công", progress=45, status_text=warn_p)
                    _emit_ws_from_thread({"type": "notification", "data": {"level": "warn", "text": warn_p}})
                    return

                # ── 3. Chặng 2: Vận chuyển hàng tới Kệ Đích ──
                _update_mission(
                    step=4,
                    step_name=f"Mang hàng tới {dst_name} (Tầng {dst_tier})",
                    progress=68,
                    status_text=f"Đang vận chuyển hàng tới {dst_desc}..."
                )
                ok2, r2 = bridge.navigate_and_wait(dst_x, dst_y, dst_yaw, timeout_s=65.0, cancel_event=cancel_ev)
                if not ok2 or cancel_ev.is_set():
                    _update_mission(active=False, progress=60, status_text=f"Dừng khi mang hàng tới đích: {r2}")
                    return

                # ── 4. Thao tác đặt hàng tại Kệ Đích ──
                with bridge.lock:
                    seq2 = bridge.arm_status_seq
                _update_mission(
                    step=4,
                    step_name=f"Đặt hàng lên {dst_name} (Tầng {dst_tier})",
                    progress=85,
                    status_text=f"Đang đặt thùng hàng vào {dst_desc}..."
                )
                pl_cmd = f"place:{int(dst_tag)}:{int(dst_tier)}"
                bridge.send_arm_command(pl_cmd)
                ok_pl, st_pl = bridge.wait_for_arm_status(("PLACED:", "EMPTY:", "TIMEOUT"), timeout_s=45.0, cancel_event=cancel_ev, after_seq=seq2)
                if not ok_pl and st_pl == "TIMEOUT" and not cancel_ev.is_set():
                    with bridge.lock:
                        seq_retry = bridge.arm_status_seq
                    bridge.send_arm_command(pl_cmd)
                    ok_pl, st_pl = bridge.wait_for_arm_status(("PLACED:", "EMPTY:", "TIMEOUT"), timeout_s=35.0, cancel_event=cancel_ev, after_seq=seq_retry)

                if ok_pl and st_pl.startswith("PLACED:"):
                    raw_pl = st_pl.split(":", 1)[1].strip()
                    pl_box_name = raw_pl if (raw_pl and raw_pl != "MANUAL") else picked_box_name
                    _clear_slot_error(dst_rack, dst_tier, dst_col)
                    bridge.record_box_placed(pl_box_name, int(dst_tag), dst_tier=int(dst_tier))
                _broadcast_boxes_and_racks()
                if cancel_ev.is_set():
                    _update_mission(active=False, progress=0, status_text="Đã hủy khi đặt hàng.")
                    return
                if not (ok_pl and st_pl.startswith("PLACED:")):
                    _set_slot_error(dst_rack, dst_tier, dst_col, f"Đặt hàng thất bại ({st_pl})", source="mission")
                    _broadcast_boxes_and_racks()
                    warn_pl = f"⚠️ Không đặt được thùng hàng vào {dst_desc}: {st_pl}"
                    _record_notif("out", warn_pl)
                    _update_mission(active=False, step=4, step_name="Đặt hàng không thành công", progress=85, status_text=warn_pl)
                    _emit_ws_from_thread({"type": "notification", "data": {"level": "warn", "text": warn_pl}})
                    return

                summary_txt = f"Hoàn tất: {src_desc} ➔ {dst_desc}"

                # ── 5. Quay về trạm sạc HOME an toàn ──
                if data.return_home and not cancel_ev.is_set():
                    ok_h, r_h = _execute_return_home_in_worker(cancel_ev, tag_label=f"{summary_txt} → ")
                    status_done = f"✅ {summary_txt} & Robot đã về trạm HOME an toàn!" if ok_h else f"{summary_txt} ({r_h})"
                else:
                    status_done = f"✅ {summary_txt}"
                _update_mission(active=False, step=5, step_name="Hoàn tất nhiệm vụ", progress=100, status_text=status_done)
                _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": status_done}})
            except Exception as e:
                _update_mission(active=False, progress=0, status_text=f"Lỗi nhiệm vụ: {e}")

        threading.Thread(target=_real_mission_worker, daemon=True).start()
    else:
        # Chế độ mô phỏng / offline
        if bridge:
            bridge.send_target_tag_id(int(src_tag))

        async def step_runner():
            steps = [
                (2, f"Di chuyển tới {src_desc}", 30, 1.5),
                (3, f"Gắp thùng hàng tại {src_desc}", 50, 1.4),
                (4, f"Mang hàng tới {dst_desc} & Đặt vào ô", 80, 1.8),
                (5, "Tự động quay về trạm sạc HOME", 100, 1.2),
            ]
            for st_num, st_name, prog, delay in steps:
                await asyncio.sleep(delay)
                if cancel_ev.is_set():
                    return
                _update_mission(step=st_num, step_name=st_name, progress=prog)

            src_slot_obj = _get_tier_slot_obj(src_rack, src_tier, src_col)
            dst_slot_obj = _get_tier_slot_obj(dst_rack, dst_tier, dst_col)
            moved_item = (src_slot_obj.get("item") if src_slot_obj else "") or f"PKG_{src_tag}"
            moved_bid = src_slot_obj.get("box_id") if src_slot_obj else None
            if src_slot_obj:
                src_slot_obj["occupied"] = False
                src_slot_obj["item"] = ""
                src_slot_obj["box_id"] = None
                src_slot_obj["status"] = "empty"
            if dst_slot_obj:
                dst_slot_obj["occupied"] = True
                dst_slot_obj["item"] = moved_item
                dst_slot_obj["box_id"] = moved_bid
                dst_slot_obj["status"] = "occupied"
            _sync_rack_states_from_boxes([], force_reset=False)
            await broadcast({"type": "boxes_update", "data": _boxes_and_racks_payload([])})

            res_txt = f"Hoàn tất: {src_desc} ➔ {dst_desc} & Robot đã về HOME!"
            await asyncio.sleep(0.3)
            if not cancel_ev.is_set():
                _update_mission(
                    active=False,
                    step=5,
                    step_name="Hoàn tất nhiệm vụ",
                    progress=100,
                    status_text=f"✅ {res_txt}",
                )

        asyncio.create_task(step_runner())
    return {"success": True, "mission": CURRENT_MISSION}


@app.post("/api/robot/relocalize")
async def relocalize_robot_home():
    """Chốt lại vị trí & hướng đầu robot cho AMCL tại trạm HOME theo layout hiện hành."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    hx, hy, hyaw = _get_active_home_pose()
    ok, msg = bridge.relocalize_home(hx, hy, hyaw)
    _record_notif("home", msg)
    return {"success": ok, "message": msg}


@app.post("/api/robot/home")
async def send_robot_home():
    """Thu tay máy về HOME (nếu rỗng) và điều hướng robot tự động trở về trạm HOME."""
    home_x, home_y, home_yaw = _get_active_home_pose()
    cancel_ev = _start_new_mission_cancel()
    if bridge:
        bridge.cancel_navigation()
        if not bridge.attached_box_name:
            bridge.send_arm_command("home", silent=True)

    _update_mission(
        active=True,
        action="home",
        rack="home",
        tier=0,
        col=0,
        tag_id=45,
        step=2,
        step_name="Thu tay & Di chuyển về HOME",
        progress=50,
        status_text=f"Robot đang thu tay máy và trở về trạm HOME ({home_x:.2f}, {home_y:.2f})...",
    )
    _record_notif("home", f"Lệnh trở về trạm sạc HOME ({home_x:.2f}, {home_y:.2f}) đã được kích hoạt.")

    if bridge and bridge.is_connected():
        def _home_worker():
            ok, reason = bridge.navigate_home_and_dock(home_x, home_y, home_yaw, timeout_s=60.0, cancel_event=cancel_ev)
            if cancel_ev.is_set():
                return
            if ok and not bridge.attached_box_name:
                bridge.send_arm_command("home", silent=True)
            if ok:
                txt = f"✅ Robot đã về tới trạm HOME ({home_x:.2f}, {home_y:.2f}) & căn chỉnh hướng an toàn!"
                _update_mission(active=False, step=5, step_name="Đã về HOME", progress=100, status_text=txt)
                _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": txt}})
            else:
                _update_mission(active=False, step=2, step_name="Về HOME gián đoạn", progress=50, status_text=f"Về HOME: {reason}")

        threading.Thread(target=_home_worker, daemon=True).start()
    elif bridge:
        bridge.send_nav_goal(home_x, home_y, home_yaw)

    return {"success": True, "message": f"Đã gửi lệnh thu tay & điều hướng robot về HOME ({home_x:.2f}, {home_y:.2f})"}


class GoalIn(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    return_home: bool = False


@app.post("/api/robot/goal")
async def send_click_goal(data: GoalIn):
    """Gửi tọa độ click chuột trên bản đồ tới robot (tự thu tay về HOME khi xe chạy)."""
    cancel_ev = _start_new_mission_cancel()
    if bridge:
        bridge.cancel_navigation()
        if data.return_home and bridge.is_connected():
            _update_mission(
                active=True,
                action="goal",
                rack="map_goal",
                tier=0,
                col=0,
                tag_id=0,
                step=2,
                step_name="Đi tới điểm đích trên bản đồ",
                progress=40,
                status_text=f"Đang di chuyển tới ({data.x:.2f}, {data.y:.2f}) rồi về HOME...",
            )

            def _goal_then_home():
                ok, reason = bridge.navigate_and_wait(data.x, data.y, data.yaw, timeout_s=60.0, cancel_event=cancel_ev)
                if cancel_ev.is_set():
                    return
                if ok:
                    ok_h, _ = _execute_return_home_in_worker(cancel_ev, tag_label=f"Đã tới ({data.x:.2f}, {data.y:.2f}) → ")
                    _update_mission(
                        active=False,
                        step=5,
                        step_name="Hoàn tất & Đã về HOME" if ok_h else "Hoàn tất",
                        progress=100,
                        status_text="✅ Hoàn tất điểm đích & đã quay về HOME!",
                    )
                else:
                    _update_mission(active=False, progress=0, status_text=f"Lỗi di chuyển: {reason}")

            threading.Thread(target=_goal_then_home, daemon=True).start()
        else:
            bridge.send_nav_goal(data.x, data.y, data.yaw)
    return {"success": True, "goal": {"x": data.x, "y": data.y, "yaw": data.yaw}}


class ToggleSlotIn(BaseModel):
    rack: str
    tag_id: int
    tier: int = 1


class SlotErrorIn(BaseModel):
    rack: str
    tier: int = 1
    col: int = 1
    has_error: bool = True
    reason: Optional[str] = "Hàng lỗi / Ô kệ cần kiểm tra"


@app.post("/api/racks/toggle_slot")
async def toggle_rack_slot(data: ToggleSlotIn):
    """Click ô trên giao diện để đổi trạng thái Có hàng / Trống (đồng bộ YAML & Gazebo nếu kết nối bridge)."""
    rk = _normalize_rack_key(data.rack, data.rack)
    rc = _CANONICAL_TAG_TO_RACK_COL.get(int(data.tag_id))
    col_num = rc[1] if rc else 1
    if bridge is not None:
        ok, msg_text, boxes_now = await asyncio.to_thread(
            bridge.manual_edit_slot, "toggle", int(data.tag_id), int(data.tier or 1)
        )
        if not ok:
            raise HTTPException(status_code=400, detail=msg_text)
        _clear_slot_error(rk, int(data.tier or 1), col_num)
        payload = _boxes_and_racks_payload(boxes_now)
        _record_notif("inventory", msg_text)
        await broadcast({"type": "boxes_update", "data": payload})
        return {"success": True, "message": msg_text, **payload}
    slot = _get_tier_slot_obj(rk, data.tier, col_num)
    if not slot:
        raise HTTPException(status_code=404, detail="Không tìm thấy ô chỉ định")
    slot["occupied"] = not slot["occupied"]
    slot["status"] = "error" if slot["error"] else ("occupied" if slot["occupied"] else "empty")
    if slot["occupied"] and not slot["item"]:
        slot["item"] = f"PKG_{slot['tag_id']}_T{slot['tier']}"
    elif not slot["occupied"]:
        slot["item"] = ""
        slot["box_id"] = None
    _sync_rack_states_from_boxes([], force_reset=False)
    state_str = "CÓ HÀNG" if slot["occupied"] else "TRỐNG"
    _record_notif(
        "out" if rk.startswith("ke_out") else "in",
        f"{_format_slot_label(rk, slot['tier'], col_num, slot['tag_id'])}: Đã chuyển sang trạng thái {state_str}.",
    )
    await broadcast({"type": "boxes_update", "data": _boxes_and_racks_payload([])})
    return {"success": True, "slot": slot}


@app.post("/api/racks/slot_error")
async def set_rack_slot_error(data: SlotErrorIn):
    """Đánh dấu hoặc gỡ cờ LỖI trên một ô (kệ, tầng, cột) cụ thể và phát WebSocket tức thì."""
    rk = _normalize_rack_key(data.rack, data.rack)
    t_i = 1 if rk.startswith("ke_out") else (2 if int(data.tier or 1) == 2 else 1)
    c_i = max(1, min(3, int(data.col or 1)))
    slot = _get_tier_slot_obj(rk, t_i, c_i)
    if not slot:
        raise HTTPException(status_code=404, detail="Không tìm thấy ô kệ chỉ định")

    lbl = _format_slot_label(rk, t_i, c_i, slot["tag_id"])
    if data.has_error:
        reason = (data.reason or "Hàng lỗi / Ô kệ cần kiểm tra").strip()
        _set_slot_error(rk, t_i, c_i, reason, source="manual")
        msg = f"⚠️ Đã gắn cờ LỖI tại {lbl}: {reason}"
    else:
        _clear_slot_error(rk, t_i, c_i)
        msg = f"✅ Đã gỡ cờ lỗi tại {lbl}."

    payload = _boxes_and_racks_payload(None if bridge else [])
    _record_notif("out" if data.has_error else "in", msg)
    await broadcast({"type": "boxes_update", "data": payload})
    return {"success": True, "message": msg, "alerts": payload["alerts"], "counts": payload["counts"]}


@app.post("/api/racks/clear_errors")
async def clear_all_slot_errors():
    """Xóa toàn bộ cờ lỗi ô kệ đang ghi nhận và đồng bộ lại trạng thái live."""
    SLOT_ERRORS.clear()
    payload = _boxes_and_racks_payload(None if bridge else [])
    msg = "✅ Đã xóa toàn bộ cảnh báo lỗi ô kệ và đồng bộ lại trạng thái kho."
    _record_notif("in", msg)
    await broadcast({"type": "boxes_update", "data": payload})
    return {"success": True, "message": msg, "alerts": payload["alerts"], "counts": payload["counts"]}


class TestGotoShelfIn(BaseModel):
    target: str  # ke_in_1 | ke_in_2 | ke_out_1 | ke_out_2 | home
    col: int = 2
    return_home: bool = False


class TestTourIn(BaseModel):
    stops: Optional[List[str]] = None
    col: int = 2
    pause_sec: float = 2.0


def _resolve_test_stop(target_key: str, col: int) -> Tuple[float, float, float, int, str]:
    """Giải mã tên kệ + cột sang tọa độ Nav2 (x, y, yaw) cho chế độ test mobile robot (không gắp)."""
    key = _normalize_rack_key(target_key, "home")
    if key == "home":
        return 0.0, 0.0, 0.0, 45, "Trạm HOME"

    cols_map = RACK_SLOT_TAGS.get(key, {})
    if not cols_map:
        raise HTTPException(status_code=400, detail=f"Không tìm thấy kệ '{target_key}'")
    col_c = max(1, min(len(cols_map), int(col or 1)))
    tid = cols_map[col_c]

    _sync_bridge_map_profile()
    active_tag_p, _ = _get_real_config_paths(ensure_exists=False)
    tpath_candidates = [active_tag_p]
    if not REAL_ROBOT_MODE:
        tpath_candidates.extend([
            f"{_WS_ROOT}/src/reald_robotics_sim/config/tag_locations.yaml",
            f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
        ])
    else:
        tpath_candidates.extend([
            f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
            f"{_WS_ROOT}/src/reald_robotics_sim/config/tag_locations.yaml",
        ])
    for tpath in tpath_candidates:
        if tpath and os.path.exists(tpath):
            tdata = (yaml.safe_load(open(tpath, "r", encoding="utf-8")) or {}).get("tags", {})
            entry = tdata.get(int(tid)) or tdata.get(str(tid))
            if entry and "target_pose" in entry:
                tp = entry["target_pose"]
                return float(tp["x"]), float(tp["y"]), float(tp.get("yaw", 0.0)), int(tid), f"{RACK_DISPLAY_NAMES.get(key, key)} - Cột {col_c} (Tag #{tid})"

    if bridge:
        rx, ry, ryaw, desc, _ = bridge.resolve_target_pose(int(tid))
        if rx is not None:
            return float(rx), float(ry), float(ryaw), int(tid), f"{RACK_DISPLAY_NAMES.get(key, key)} - Cột {col_c} (Tag #{tid})"

    raise HTTPException(status_code=404, detail=f"Chưa có tọa độ target_pose cho {key} (Tag #{tid})")


@app.post("/api/test/goto_shelf")
async def api_test_goto_shelf(req: TestGotoShelfIn):
    """Chế độ TEST MOBILE ROBOT: chỉ chạy Nav2 đến trước kệ đích, KHÔNG kích hoạt gắp/nhả tay máy."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if bridge.is_estopped:
        raise HTTPException(status_code=403, detail="Robot đang ở trạng thái E-STOP!")
    if not bridge.is_robot_enabled:
        raise HTTPException(status_code=403, detail="Công tắc ENABLE đang TẮT!")

    tx, ty, tyaw, tid, label = _resolve_test_stop(req.target, req.col)
    cancel_ev = _start_new_mission_cancel()
    bridge.cancel_navigation()

    msg_start = f"🧪 TEST MOBILE (Không gắp): Đang đi tới {label} @ ({tx:.2f}, {ty:.2f}, {math.degrees(tyaw):.0f}°)"
    _update_mission(
        active=True,
        action="test_nav",
        rack=req.target,
        tier=1,
        col=int(req.col),
        tag_id=tid,
        step=2,
        step_name=f"Test đi tới {label}",
        progress=35,
        status_text=msg_start,
    )
    _emit_ws_from_thread({"type": "test_status", "data": {"running": True, "text": msg_start, "goal": {"x": tx, "y": ty, "yaw": tyaw, "label": label}}})
    _record_notif("in", msg_start)

    def _test_worker():
        try:
            ok, reason = bridge.navigate_and_wait(tx, ty, tyaw, timeout_s=70.0, cancel_event=cancel_ev, move_arm=False)
            if cancel_ev.is_set():
                stop_txt = "⏹ Đã dừng bài test di chuyển."
                _update_mission(active=False, step=0, step_name="Đã dừng test", progress=0, status_text=stop_txt)
                _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": stop_txt}})
                return

            if ok and req.return_home and req.target.lower() != "home":
                hx, hy, hyaw, _, hlabel = _resolve_test_stop("home", 2)
                mid_txt = f"✅ Đã tới {label}! Đang quay về {hlabel} (không gắp)..."
                _update_mission(step=4, step_name="Test quay về HOME", progress=70, status_text=mid_txt)
                _emit_ws_from_thread({"type": "test_status", "data": {"running": True, "text": mid_txt, "goal": {"x": hx, "y": hy, "yaw": hyaw, "label": hlabel}}})
                ok_h, r_h = bridge.navigate_and_wait(hx, hy, hyaw, timeout_s=70.0, cancel_event=cancel_ev, move_arm=False)
                done_txt = f"✅ Hoàn tất test {label} → HOME!" if ok_h else f"⚠️ Tới {label} OK, về HOME: {r_h}"
                _update_mission(active=False, step=5 if ok_h else 4, step_name="Hoàn tất Test" if ok_h else "Test gián đoạn", progress=100 if ok_h else 75, status_text=done_txt)
                _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": done_txt}})
                return

            done_txt = f"✅ Đã tới {label} (Chế độ Test không gắp)!" if ok else f"⚠️ Không tới được {label}: {reason}"
            _update_mission(active=False, step=5 if ok else 2, step_name="Hoàn tất Test" if ok else "Test không thành công", progress=100 if ok else 35, status_text=done_txt)
            _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": done_txt}})
        except Exception as e:
            err_txt = f"❌ Lỗi test di chuyển: {e}"
            _update_mission(active=False, progress=0, status_text=err_txt)
            _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": err_txt}})

    threading.Thread(target=_test_worker, daemon=True).start()
    return {
        "success": True,
        "message": msg_start,
        "goal": {"x": tx, "y": ty, "yaw": tyaw, "tag_id": tid, "label": label},
    }


@app.post("/api/test/tour")
async def api_test_tour(req: TestTourIn):
    """Chạy tuần tự qua tất cả các kệ (IN 1 -> IN 2 -> OUT 1 -> OUT 2 -> HOME) KHÔNG gắp để test mobile robot."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if bridge.is_estopped:
        raise HTTPException(status_code=403, detail="Robot đang ở trạng thái E-STOP!")
    if not bridge.is_robot_enabled:
        raise HTTPException(status_code=403, detail="Công tắc ENABLE đang TẮT!")

    stops = req.stops or ["ke_in", "ke_1", "ke_out_2", "ke_out_1", "home"]
    resolved = [_resolve_test_stop(s, req.col) for s in stops]
    pause_sec = max(0.0, min(10.0, float(req.pause_sec)))

    cancel_ev = _start_new_mission_cancel()
    bridge.cancel_navigation()

    start_txt = f"🔄 Bắt đầu Tour Test {len(resolved)} điểm (Không gắp): {' → '.join(s.upper() for s in stops)}"
    _update_mission(active=True, action="test_tour", rack="tour", tier=1, col=int(req.col), tag_id=0, step=1, step_name="Bắt đầu Tour Test Mobile", progress=5, status_text=start_txt)
    _emit_ws_from_thread({"type": "test_status", "data": {"running": True, "text": start_txt}})
    _record_notif("in", start_txt)

    def _tour_worker():
        total = len(resolved)
        try:
            for idx, (tx, ty, tyaw, tid, label) in enumerate(resolved, start=1):
                if cancel_ev.is_set() or bridge.is_estopped:
                    break
                pct = int(round(((idx - 1) / max(1, total)) * 90)) + 5
                step_txt = f"🔄 Tour [{idx}/{total}] Đang đi tới {label} (Không gắp)..."
                _update_mission(active=True, rack=stops[idx - 1], tag_id=tid, step=min(4, idx + 1), step_name=f"Tour {idx}/{total}: {label}", progress=pct, status_text=step_txt)
                _emit_ws_from_thread({"type": "test_status", "data": {"running": True, "text": step_txt, "goal": {"x": tx, "y": ty, "yaw": tyaw, "label": label}}})
                ok, reason = bridge.navigate_and_wait(tx, ty, tyaw, timeout_s=75.0, cancel_event=cancel_ev, move_arm=False)
                if cancel_ev.is_set():
                    break
                if not ok:
                    fail_txt = f"⚠️ Tour dừng tại điểm [{idx}/{total}] {label}: {reason}"
                    _update_mission(active=False, step=2, step_name="Tour gián đoạn", progress=pct, status_text=fail_txt)
                    _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": fail_txt}})
                    return
                if idx < total and pause_sec > 0:
                    wait_txt = f"✅ Tới [{idx}/{total}] {label}! Đứng kiểm tra {pause_sec:.1f}s..."
                    _emit_ws_from_thread({"type": "test_status", "data": {"running": True, "text": wait_txt}})
                    t_wait = time.time()
                    while time.time() - t_wait < pause_sec:
                        if cancel_ev.is_set() or bridge.is_estopped:
                            break
                        time.sleep(0.1)

            if cancel_ev.is_set():
                stop_txt = "⏹ Đã dừng Tour Test theo yêu cầu."
                _update_mission(active=False, step=0, step_name="Đã dừng Tour", progress=0, status_text=stop_txt)
                _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": stop_txt}})
                return

            done_txt = f"✅ Hoàn tất Tour Test {total}/{total} điểm (IN 1 → IN 2 → OUT 2 → OUT 1 → HOME)!"
            _update_mission(active=False, step=5, step_name="Hoàn tất Tour Test", progress=100, status_text=done_txt)
            _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": done_txt}})
        except Exception as e:
            err_txt = f"❌ Lỗi Tour Test: {e}"
            _update_mission(active=False, progress=0, status_text=err_txt)
            _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": err_txt}})

    threading.Thread(target=_tour_worker, daemon=True).start()
    return {"success": True, "message": start_txt, "stops": stops}


@app.post("/api/test/stop")
async def api_test_stop():
    """Hủy ngay lệnh test di chuyển Nav2 đang chạy."""
    _cancel_active_mission()
    if bridge:
        bridge.cancel_navigation()
    txt = "⏹ Đã hủy lệnh test di chuyển & dừng robot."
    _update_mission(active=False, step=0, step_name="Sẵn sàng", progress=0, status_text=txt)
    _emit_ws_from_thread({"type": "test_status", "data": {"running": False, "text": txt}})
    return {"success": True, "message": txt}


# ── ĐIỀU KHIỂN GẮP & CHUYỂN HÀNG THỰC TẾ (SCARA T1/T2 — KHÔNG DÙNG ARUCO) ────
# Bố cục 4 kệ thực tế:
#   1. ke_in    (KỆ IN)      : 1 kệ | 2 tầng x 2 cột (4 ô) | 2 mã ArUco dính dưới (#0, #1)
#   2. ke_1     (KỆ LƯU KHO) : 1 kệ | 2 tầng x 2 cột (4 ô) | 2 mã ArUco dính dưới (#3, #4)
#   3. ke_out_1 (KỆ OUT 1)   : 1 kệ | 1 tầng x 1 cột (1 ô) | 1 mã ArUco (#12)
#   4. ke_out_2 (KỆ OUT 2)   : 1 kệ | 1 tầng x 1 cột (1 ô) | 1 mã ArUco (#15)
REAL_SHELF_TAGS: Dict[str, Dict[int, int]] = {
    "ke_in": {1: 0, 2: 1},
    "ke_1": {1: 3, 2: 4},
    "ke_out_1": {1: 12},
    "ke_out_2": {1: 15},
    "home": {1: 45},
}

REAL_SHELF_SPEC: Dict[str, Dict[str, int]] = {
    "ke_in": {"tiers": 2, "cols": 2},
    "ke_1": {"tiers": 2, "cols": 2},
    "ke_out_1": {"tiers": 1, "cols": 1},
    "ke_out_2": {"tiers": 1, "cols": 1},
    "home": {"tiers": 1, "cols": 1},
}

REAL_SHELF_LABELS: Dict[str, str] = {
    "ke_in": "KỆ IN",
    "ke_1": "KỆ LƯU KHO",
    "ke_out_1": "KỆ OUT 1",
    "ke_out_2": "KỆ OUT 2",
    "home": "HOME (0, 0)",
}

REAL_PICK_STATUS: Dict[str, Any] = {
    "running": False,
    "phase": "IDLE",
    "text": "🦾 Sẵn sàng — Chọn kệ lấy & kệ đặt (T1/T2) rồi bấm Chạy để test robot thật.",
    "src": "",
    "dst": "",
    "goal": None,
}


def _emit_real_pick_status(**kwargs):
    REAL_PICK_STATUS.update(kwargs)
    _emit_ws_from_thread({"type": "real_pick_status", "data": dict(REAL_PICK_STATUS)})


def _load_real_shelf_yaml() -> Dict[int, Dict[str, Any]]:
    """Đọc tọa độ kệ theo đúng bản đồ đang chọn (Lab / Phòng Riêng / Mô phỏng)."""
    _sync_bridge_map_profile()
    tag_p, _ = _get_real_config_paths(ensure_exists=False)
    for p in (
        tag_p,
        f"{_WS_ROOT}/src/reald_robotics_real/config/tag_locations.yaml",
        f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/tag_locations.yaml",
    ):
        if os.path.exists(p):
            try:
                raw = (yaml.safe_load(open(p, "r", encoding="utf-8")) or {}).get("tags", {}) or {}
                out: Dict[int, Dict[str, Any]] = {}
                for k, v in raw.items():
                    try:
                        out[int(k)] = v
                    except Exception:
                        pass
                return out
            except Exception:
                pass
    return {}


def _normalize_real_shelf_key(key: str) -> str:
    k = str(key or "").strip().lower()
    if k in ("ke_in_1", "in", "in1", "ke_in1"):
        return "ke_in"
    if k in ("ke_in_2", "ke_luu_kho", "luu_kho", "storage", "ke1", "in2"):
        return "ke_1"
    return k


def _resolve_real_shelf_pose(shelf_key: str, col: int) -> Tuple[float, float, float, int, str]:
    """Giải mã kệ thực tế + cột sang (x, y, yaw, tag_id, label) từ reald_robotics_real."""
    key = _normalize_real_shelf_key(shelf_key)
    if key == "home":
        return 0.0, 0.0, 0.0, 45, "HOME (0.00, 0.00)"
    if key not in REAL_SHELF_TAGS:
        raise HTTPException(
            status_code=400,
            detail=f"Kệ thực tế '{shelf_key}' không hợp lệ (hỗ trợ: ke_in, ke_1, ke_out_1, ke_out_2).",
        )
    cols_map = REAL_SHELF_TAGS[key]
    col_c = max(1, min(len(cols_map), int(col or 1)))
    tid = cols_map[col_c]
    tags = _load_real_shelf_yaml()
    entry = tags.get(int(tid))
    if not entry or "target_pose" not in entry:
        raise HTTPException(
            status_code=404,
            detail=f"Chưa tìm thấy target_pose cho {key} Cột {col_c} (Tag #{tid}) trong reald_robotics_real/config/tag_locations.yaml",
        )
    tp = entry["target_pose"]
    x = float(tp.get("x", 0.0))
    y = float(tp.get("y", 0.0))
    yaw = float(tp.get("yaw", 0.0))
    if len(cols_map) == 1:
        label = f"{REAL_SHELF_LABELS.get(key, key)} (Tag #{tid})"
    else:
        label = f"{REAL_SHELF_LABELS.get(key, key)} - Cột {col_c} (Tag #{tid})"
    return x, y, yaw, int(tid), label


def _build_real_shelves_catalog() -> Dict[str, Any]:
    """Trả về bảng tọa độ 4 kệ thực tế (1 IN 2×2, 1 Lưu Kho 2×2, 2 OUT 1×1) để hiển thị trực tiếp trên Web UI."""
    tags = _load_real_shelf_yaml()
    catalog: Dict[str, Any] = {}
    for skey in ("ke_in", "ke_1", "ke_out_1", "ke_out_2"):
        spec = REAL_SHELF_SPEC[skey]
        cols_info: Dict[str, Any] = {}
        for c_num, tid in REAL_SHELF_TAGS[skey].items():
            entry = tags.get(int(tid), {})
            tp = entry.get("target_pose", {}) if isinstance(entry, dict) else {}
            cols_info[str(c_num)] = {
                "tag_id": int(tid),
                "x": round(float(tp.get("x", 0.0)), 3),
                "y": round(float(tp.get("y", 0.0)), 3),
                "yaw": round(float(tp.get("yaw", 0.0)), 4),
                "yaw_deg": int(round(math.degrees(float(tp.get("yaw", 0.0))))),
            }
        catalog[skey] = {
            "label": REAL_SHELF_LABELS[skey],
            "tiers": spec["tiers"],
            "cols_count": spec["cols"],
            "cols": cols_info,
        }
    return catalog


@app.get("/api/scara/state")
async def api_get_scara_state():
    """Trạng thái sống của Arduino Mega 2560 SCARA + bảng tọa độ 4 kệ thực tế."""
    scara_st = bridge.get_scara_state() if bridge else {
        "node_online": False,
        "connected": False,
        "port": "",
        "status": "DISCONNECTED",
        "homed": {"x": False, "y": False, "z": False},
        "pos_deg_mm": {"x": 0.0, "y": 0.0, "z": 0.0},
        "limits": {"x": 0, "y": 0, "z": 0, "zmax": 0},
        "holding_box": False,
    }
    return {
        "scara": scara_st,
        "real_pick": dict(REAL_PICK_STATUS),
        "real_shelves": _build_real_shelves_catalog(),
    }


def _call_scara_or_virtual(
    action: str,
    timeout_s: float = 95.0,
    cancel_event: Optional[threading.Event] = None,
    allow_virtual: bool = True,
) -> Tuple[bool, str]:
    """Ưu tiên gọi service SCARA thật (/scara/<action>); nếu chưa bật scara_arm_node và bật chế độ
    giả lập tay ảo thì chạy mô phỏng động tác tay mượt trên Web để vẫn test được đầy đủ bảng Hình 4."""
    if not bridge:
        return False, "WebBridge chưa sẵn sàng"
    if bridge.is_scara_service_ready(action, wait_sec=0.35):
        return bridge.call_scara_service(action, timeout_s=timeout_s, cancel_event=cancel_event)
    if allow_virtual:
        return bridge.run_virtual_scara_action(action, cancel_event=cancel_event)
    return (
        False,
        f"Chưa thấy service /scara/{action} — Hãy bật scara_arm_node.py (enable_scara:=true trên Pi 4) hoặc tích chọn 'Giả lập tay khi chưa cắm Mega 2560'!",
    )


@app.post("/api/scara/action")
async def api_scara_action(req: ScaraActionIn):
    """Test nhanh trực tiếp cánh tay SCARA tại chỗ (HOME, T1, T2, Đặt T1/T2, Mở/Đóng kẹp, Dừng)."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    action = str(req.action or "").strip().lower()
    allowed = {
        "home": ("HOME cả 3 trục (Z→X→Y)", 95.0, True),
        "home_x": ("HOME trục X", 45.0, True),
        "home_y": ("HOME trục Y", 45.0, True),
        "home_z": ("HOME trục Z", 45.0, True),
        "pick_t1": ("Gắp hàng Tầng 1 (T1)", 125.0, True),
        "pick_t2": ("Gắp hàng Tầng 2 (T2)", 125.0, True),
        "place_t1": ("Đặt hàng Tầng 1 (T1)", 125.0, True),
        "place_t2": ("Đặt hàng Tầng 2 (T2)", 125.0, True),
        "extend_pick_t1": ("Duỗi tay lấy T1 (mở kẹp)", 60.0, True),
        "extend_pick_t2": ("Duỗi tay lấy T2 (Z-MAX, mở kẹp)", 75.0, True),
        "grip_t1": ("Đóng kẹp gắp T1 (+nhấc 8mm)", 30.0, True),
        "grip_t2": ("Đóng kẹp gắp T2", 20.0, True),
        "extend_place_t1": ("Duỗi tay đặt T1", 60.0, True),
        "extend_place_t2": ("Duỗi tay đặt T2 (Z-MAX)", 75.0, True),
        "release_t1": ("Hạ & mở kẹp thả T1", 30.0, True),
        "release_t2": ("Mở kẹp thả T2", 20.0, True),
        "retract_home": ("Thu tay về HOME (X→Y→Z)", 95.0, True),
        "gripper_open": ("Mở kẹp (go)", 6.0, False),
        "gripper_close": ("Đóng kẹp (gc)", 6.0, False),
        "enable": ("Bật stepper (e)", 6.0, False),
        "disable": ("Tắt stepper (d)", 6.0, False),
        "stop": ("Dừng khẩn cấp SCARA (!)", 3.0, False),
    }
    if action not in allowed:
        raise HTTPException(status_code=400, detail=f"Hành động SCARA '{action}' không được hỗ trợ.")

    desc, timeout_s, is_long = allowed[action]

    if action == "stop":
        _cancel_active_mission()
        ok, msg = await asyncio.to_thread(bridge.stop_scara)
        txt = f"🛑 {msg}"
        _emit_real_pick_status(running=False, phase="STOPPED", text=txt, goal=None)
        _update_mission(active=False, step=0, step_name="Đã dừng tay SCARA", progress=0, status_text=txt)
        return {"success": ok, "message": txt}

    if bridge.is_estopped:
        raise HTTPException(status_code=403, detail="Robot đang ở trạng thái E-STOP!")

    allow_virt = bool(req.allow_virtual_arm)
    if not is_long:
        ok, msg = await asyncio.to_thread(_call_scara_or_virtual, action, timeout_s, None, allow_virt)
        txt = f"{'✅' if ok else '⚠️'} {desc}: {msg}"
        _emit_real_pick_status(running=False, phase="IDLE" if ok else "ERROR", text=txt)
        if not ok:
            raise HTTPException(status_code=503, detail=msg)
        return {"success": True, "message": txt}

    # Các thao tác dài (HOME, pick_t1/t2, place_t1/t2) chạy nền và phát tiến độ qua WebSocket
    cancel_ev = _start_new_mission_cancel()
    start_txt = f"🦾 Đang chạy tay SCARA: {desc}..."
    _emit_real_pick_status(running=True, phase=action.upper(), text=start_txt, src="Tại chỗ", dst="", goal=None)
    _update_mission(
        active=True,
        action=f"scara_{action}",
        rack="SCARA",
        tier=2 if action.endswith("t2") else 1,
        col=0,
        tag_id=0,
        step=3,
        step_name=f"SCARA: {desc}",
        progress=50,
        status_text=start_txt,
    )
    _record_notif("in", start_txt)

    def _scara_worker():
        try:
            ok, msg = _call_scara_or_virtual(action, timeout_s=timeout_s, cancel_event=cancel_ev, allow_virtual=allow_virt)
            if cancel_ev.is_set():
                stop_txt = "⏹ Đã dừng thao tác tay SCARA."
                _emit_real_pick_status(running=False, phase="CANCELLED", text=stop_txt)
                _update_mission(active=False, step=0, step_name="Đã hủy", progress=0, status_text=stop_txt)
                return
            done_txt = f"✅ Hoàn tất {desc}: {msg}" if ok else f"⚠️ Thất bại {desc}: {msg}"
            _emit_real_pick_status(running=False, phase="DONE" if ok else "ERROR", text=done_txt)
            _update_mission(
                active=False,
                step=5 if ok else 3,
                step_name=f"Xong {desc}" if ok else f"Lỗi {desc}",
                progress=100 if ok else 50,
                status_text=done_txt,
            )
            _emit_ws_from_thread({"type": "notification", "data": {"level": "success" if ok else "error", "text": done_txt}})
        except Exception as e:
            err_txt = f"❌ Lỗi SCARA {desc}: {e}"
            _emit_real_pick_status(running=False, phase="ERROR", text=err_txt)
            _update_mission(active=False, progress=0, status_text=err_txt)

    threading.Thread(target=_scara_worker, daemon=True).start()
    return {"success": True, "message": start_txt}


@app.post("/api/real_pick/transfer")
async def api_real_pick_transfer(req: RealPickTransferIn):
    """Chu trình Robot Thật trọn gói theo đúng quy trình cơ khí thực tế (KHÔNG dùng Camera ArUco):
      1. Đảm bảo tay SCARA đã HOME gọn trước khi chạy
      2. Xe chạy Nav2 đến kệ lấy -> Duỗi tay ra (mở kẹp sẵn) -> Xe tiến vào 5cm -> Gắp vật -> Xe lùi lại 5cm -> Thu tay về HOME
      3. Nếu có chọn kệ đích: Xe chạy Nav2 đến kệ đặt -> Duỗi tay ra (giữ vật) -> Xe tiến vào 5cm -> Thả vật -> Xe lùi lại 5cm -> Thu tay về HOME
      4. Quay về HOME (0, 0) nếu bật return_home=True
    """
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    if bridge.is_estopped:
        raise HTTPException(status_code=403, detail="Robot đang ở trạng thái E-STOP!")
    if not bridge.is_robot_enabled:
        raise HTTPException(status_code=403, detail="Công tắc ENABLE đang TẮT!")

    src_key = _normalize_real_shelf_key(req.src_shelf)
    src_spec = REAL_SHELF_SPEC.get(src_key, {"tiers": 2, "cols": 2})
    src_col = max(1, min(src_spec["cols"], int(req.src_col or 1)))
    src_tier = 2 if (src_spec["tiers"] >= 2 and int(req.src_tier or 1) == 2) else 1

    dst_raw = str(req.dst_shelf or "none").strip().lower()
    has_dst = dst_raw not in ("", "none", "home")
    dst_key = _normalize_real_shelf_key(dst_raw) if has_dst else "home"
    dst_spec = REAL_SHELF_SPEC.get(dst_key, {"tiers": 1, "cols": 1})
    dst_col = max(1, min(dst_spec["cols"], int(req.dst_col or 1)))
    dst_tier = 2 if (dst_spec["tiers"] >= 2 and int(req.dst_tier or 1) == 2) else 1
    approach_cm = max(0.0, min(25.0, float(req.approach_cm if req.approach_cm is not None else 10.0)))
    approach_m = approach_cm / 100.0
    # Trả hàng: sau bước lùi 10cm để duỗi tay mang hộp an toàn, chỉ tiến vào (actual_pre_retreat + approach - 1.5cm)
    # để hộp đặt đúng giữa lòng kệ (~9cm sâu) mà TUYỆT ĐỐI không đẩy lố vào vách sau làm xê dịch kệ!
    place_pre_retreat_cm = 10.0
    place_net_in_cm = max(0.0, approach_cm - 1.5)
    place_advance_cm = place_pre_retreat_cm + place_net_in_cm
    place_advance_m = place_advance_cm / 100.0
    place_retreat_cm = max(14.0, place_advance_cm)
    place_retreat_m = place_retreat_cm / 100.0
    use_aruco = bool(req.use_aruco_align)
    align_cm = max(15.0, min(40.0, float(req.align_distance_cm if req.align_distance_cm is not None else 20.0)))
    align_m = align_cm / 100.0

    if has_dst and (not req.skip_nav) and (src_key == dst_key and src_col == dst_col and src_tier == dst_tier):
        raise HTTPException(
            status_code=400,
            detail="Kệ lấy và kệ đặt đang trùng cùng 1 ô (cùng kệ, cột, tầng). Vui lòng chọn ô đích khác!",
        )

    src_x, src_y, src_yaw, src_tid, src_label = _resolve_real_shelf_pose(src_key, src_col)
    src_desc = f"{src_label} (T{src_tier})"

    dst_x = dst_y = dst_yaw = 0.0
    dst_tid = 45
    dst_desc = "HOME (Chỉ lấy hàng)"
    if has_dst:
        dst_x, dst_y, dst_yaw, dst_tid, dst_label = _resolve_real_shelf_pose(dst_key, dst_col)
        dst_desc = f"{dst_label} (T{dst_tier})"

    cancel_ev = _start_new_mission_cancel()
    bridge.cancel_navigation()

    mode_note = " [CHỈ TEST TAY TẠI CHỖ]" if req.skip_nav else f" [Tiến/lùi {approach_cm:.1f}cm]"
    start_txt = f"🚀 Bắt đầu: Lấy {src_desc} ➔ {dst_desc}{mode_note}"
    _emit_real_pick_status(
        running=True,
        phase="STARTING",
        text=start_txt,
        src=src_desc,
        dst=dst_desc,
        goal=None if req.skip_nav else {"x": src_x, "y": src_y, "yaw": src_yaw, "label": src_desc},
    )
    _update_mission(
        active=True,
        action="real_transfer" if has_dst else "real_pick",
        rack=f"{src_key}->{dst_key}",
        tier=src_tier,
        col=src_col,
        tag_id=src_tid,
        step=1,
        step_name="Khởi tạo & Kiểm tra SCARA HOME",
        progress=6,
        status_text=start_txt,
    )
    _record_notif("in", start_txt)

    def _transfer_worker():
        def _abort_check() -> bool:
            if cancel_ev.is_set() or bridge.is_estopped:
                bridge.set_aruco_align_enabled(False)
                stop_txt = "⏹ Đã hủy chu trình lấy/chuyển hàng thực tế."
                _emit_real_pick_status(running=False, phase="CANCELLED", text=stop_txt, goal=None)
                _update_mission(active=False, step=0, step_name="Đã dừng", progress=0, status_text=stop_txt)
                return True
            return False

        def _fail(step_num: int, prog: int, reason: str):
            bridge.set_aruco_align_enabled(False)
            err_txt = f"⚠️ Dừng chu trình: {reason}"
            _emit_real_pick_status(running=False, phase="ERROR", text=err_txt, goal=None)
            _update_mission(active=False, step=step_num, step_name="Thất bại", progress=prog, status_text=err_txt)
            _emit_ws_from_thread({"type": "notification", "data": {"level": "error", "text": err_txt}})

        try:
            allow_virt = bool(req.allow_virtual_arm) or (not REAL_ROBOT_MODE)
            # Tắt ArUco Align trước khi chạy Nav2 để không bị cắt ngang giữa đường khi đi ngang qua kệ khác
            bridge.set_aruco_align_enabled(False)
            # ── BƯỚC 1: Đảm bảo tay SCARA đã HOME trước khi chạy xe ──────────
            sc = bridge.get_scara_state()
            homed_map = sc.get("homed") or {}
            all_homed = bool(homed_map.get("x") and homed_map.get("y") and homed_map.get("z"))
            if not all_homed:
                t_home = "🏠 [1/5] Đưa cánh tay SCARA về HOME gọn trước khi chạy (Z→X→Y)..."
                _emit_real_pick_status(running=True, phase="HOMING_ARM", text=t_home)
                _update_mission(step=1, step_name="HOME cánh tay SCARA", progress=10, status_text=t_home)
                ok_h, msg_h = _call_scara_or_virtual("home", timeout_s=95.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
                if _abort_check():
                    return
                if not ok_h:
                    _fail(1, 10, f"HOME cánh tay thất bại: {msg_h}")
                    return

            # ── BƯỚC 2: Nav2 chạy tới Kệ Nguồn ───────────────────────────────
            if not req.skip_nav:
                t_nav1 = f"🧭 [2/5] Xe đi tới {src_desc} @ ({src_x:.2f}, {src_y:.2f}, {math.degrees(src_yaw):.0f}°)..."
                _emit_real_pick_status(
                    running=True,
                    phase="NAV_TO_SRC",
                    text=t_nav1,
                    goal={"x": src_x, "y": src_y, "yaw": src_yaw, "label": src_desc},
                )
                _update_mission(step=2, step_name=f"Xe tới {src_desc}", progress=22, status_text=t_nav1)
                ok_n1, msg_n1 = bridge.navigate_and_wait(
                    src_x,
                    src_y,
                    src_yaw,
                    timeout_s=85.0,
                    cancel_event=cancel_ev,
                    move_arm=False,
                    aruco_handoff_dist_m=(0.45 if (use_aruco and src_tid >= 0) else 0.0),
                )
                if _abort_check():
                    return
                if not ok_n1:
                    _fail(2, 22, f"Không tới được {src_desc}: {msg_n1}")
                    return
                time.sleep(0.4)
                if _abort_check():
                    return

                # 2b. Tự động căn chỉnh ArUco thẳng & song song đúng mã Tag kệ lấy
                if use_aruco and src_tid >= 0:
                    t_ar1 = f"🎯 [2/5] Căn chỉnh ArUco #{src_tid} tại {src_desc} (cự ly {align_cm:.0f}cm)..."
                    _emit_real_pick_status(running=True, phase="ALIGN_ARUCO_SRC", text=t_ar1)
                    _update_mission(step=2, step_name=f"Căn ArUco #{src_tid}", progress=27, status_text=t_ar1)

                    def _cb_ar1(st_a):
                        s_st = st_a.get("state", "ALIGNING")
                        s_z = st_a.get("z_m")
                        s_yaw = st_a.get("yaw_deg")
                        info_s = f" | z={s_z*100:.1f}cm, yaw={s_yaw:+.1f}°" if (s_z is not None and s_yaw is not None) else ""
                        _emit_real_pick_status(
                            running=True,
                            phase="ALIGN_ARUCO_SRC",
                            text=f"🎯 [2/5] Đang căn ArUco #{src_tid} ({s_st}{info_s})...",
                        )

                    ok_a1, msg_a1 = bridge.align_aruco_and_wait(
                        src_tid, target_distance=align_m, timeout_s=55.0, cancel_event=cancel_ev, status_cb=_cb_ar1
                    )
                    if _abort_check():
                        return
                    if not ok_a1:
                        _fail(2, 27, f"Căn ArUco #{src_tid} tại {src_desc} thất bại: {msg_a1}")
                        return
                    _emit_real_pick_status(running=True, phase="ALIGNED_SRC", text=f"✅ [2/5] {msg_a1}")
                    time.sleep(0.35)
                    if _abort_check():
                        return

            # ── BƯỚC 3: TẠI KỆ LẤY: Duỗi tay -> Tiến 5cm -> Gắp -> Lùi 5cm -> Thu tay HOME ──
            # 3a. Duỗi tay ra (mở kẹp sẵn, nâng đúng tầng T1/T2)
            t_ext1 = f"🦾 [3/5] Duỗi tay ra tại {src_desc} (mở kẹp sẵn, T{src_tier})..."
            _emit_real_pick_status(running=True, phase=f"EXTEND_PICK_T{src_tier}", text=t_ext1)
            _update_mission(step=3, step_name=f"Duỗi tay lấy T{src_tier}", progress=32, status_text=t_ext1)
            ok_ep, msg_ep = _call_scara_or_virtual(f"extend_pick_t{src_tier}", timeout_s=75.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
            if _abort_check():
                return
            if not ok_ep:
                _fail(3, 32, f"Duỗi tay lấy T{src_tier} thất bại: {msg_ep}")
                return

            # 3b. Xe tiến vào chậm êm (0.08 m/s) đưa vật vào lòng kẹp không làm lệch phôi
            if not req.skip_nav and approach_m >= 0.002:
                t_in1 = f"➡️ [3/5] Xe tiến chậm vào {approach_cm:.1f} cm để đưa vật vào kẹp..."
                _emit_real_pick_status(running=True, phase="APPROACH_SRC", text=t_in1)
                _update_mission(step=3, step_name=f"Xe tiến vào {approach_cm:.1f} cm", progress=38, status_text=t_in1)
                ok_in1, msg_in1 = bridge.drive_straight_distance(+approach_m, speed_mps=0.08, cancel_event=cancel_ev)
                if _abort_check():
                    return
                if not ok_in1:
                    _fail(3, 38, f"Xe tiến vào kệ lấy thất bại: {msg_in1}")
                    return

            # 3c. Gắp vật (đóng kẹp + nhấc nhẹ 8mm nếu T1)
            picked_real_box = bridge.find_box_at_slot(src_tid, src_tier) if (bridge and src_tid >= 0) else None
            t_gr = f"🤏 [3/5] Đóng kẹp gắp vật tại {src_desc} (T{src_tier})..."
            _emit_real_pick_status(running=True, phase=f"GRIP_T{src_tier}", text=t_gr)
            _update_mission(step=3, step_name=f"Gắp vật T{src_tier}", progress=44, status_text=t_gr)
            ok_gr, msg_gr = _call_scara_or_virtual(f"grip_t{src_tier}", timeout_s=35.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
            if _abort_check():
                return
            if not ok_gr:
                _fail(3, 44, f"Gắp vật T{src_tier} thất bại: {msg_gr}")
                return
            if bridge and picked_real_box:
                bridge.record_box_picked(picked_real_box)
                _broadcast_boxes_and_racks()

            # 3d. Xe lùi lại êm (0.09 m/s) rút hàng ra khỏi kệ
            if not req.skip_nav and approach_m >= 0.002:
                t_out1 = f"⬅️ [3/5] Xe lùi êm {approach_cm:.1f} cm rút hàng ra khỏi kệ..."
                _emit_real_pick_status(running=True, phase="RETREAT_SRC", text=t_out1)
                _update_mission(step=3, step_name=f"Xe lùi lại {approach_cm:.1f} cm", progress=50, status_text=t_out1)
                ok_out1, msg_out1 = bridge.drive_straight_distance(-approach_m, speed_mps=0.09, cancel_event=cancel_ev)
                if _abort_check():
                    return
                if not ok_out1:
                    _fail(3, 50, f"Xe lùi khỏi kệ lấy thất bại: {msg_out1}")
                    return

            # 3e. Lui tay về HOME an toàn (X -> Y -> Z, giữ chặt hàng!)
            t_ret1 = "🏠 [3/5] Đang thu tay về HOME an toàn (giữ chặt hàng)..."
            _emit_real_pick_status(running=True, phase="RETRACT_SRC", text=t_ret1)
            _update_mission(step=3, step_name="Thu tay về HOME (giữ hàng)", progress=56, status_text=t_ret1)
            ok_ret1, msg_ret1 = _call_scara_or_virtual("retract_home", timeout_s=95.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
            if _abort_check():
                return
            if not ok_ret1:
                _fail(3, 56, f"Thu tay về HOME thất bại: {msg_ret1}")
                return

            # 3f. Lùi thoát 14cm khỏi vùng Costmap kệ lấy trước khi Nav2 quay đầu rời đi
            if not req.skip_nav and (has_dst or req.return_home):
                t_clr1 = "⬅️ [3/5] Lùi thoát 14 cm khỏi kệ lấy trước khi di chuyển tiếp..."
                _emit_real_pick_status(running=True, phase="CLEAR_SRC", text=t_clr1)
                bridge.drive_straight_distance(-0.14, speed_mps=0.12, cancel_event=cancel_ev)
                if _abort_check():
                    return

            # ── BƯỚC 4: TẠI KỆ TRẢ HÀNG: Nav2 tới kệ -> Lùi ra 10cm -> Duỗi tay -> Tiến lên 20cm -> Thả -> Lùi thoát 15cm -> Thu tay HOME ──
            if has_dst:
                if not req.skip_nav:
                    t_nav2 = f"🚚 [4/5] Đã lấy xong! Xe chở hàng tới {dst_desc} @ ({dst_x:.2f}, {dst_y:.2f}, {math.degrees(dst_yaw):.0f}°)..."
                    _emit_real_pick_status(
                        running=True,
                        phase="NAV_TO_DST",
                        text=t_nav2,
                        goal={"x": dst_x, "y": dst_y, "yaw": dst_yaw, "label": dst_desc},
                    )
                    _update_mission(step=4, step_name=f"Xe chở hàng tới {dst_desc}", progress=64, status_text=t_nav2)
                    ok_n2, msg_n2 = bridge.navigate_and_wait(
                        dst_x,
                        dst_y,
                        dst_yaw,
                        timeout_s=85.0,
                        cancel_event=cancel_ev,
                        move_arm=False,
                        aruco_handoff_dist_m=(0.45 if (use_aruco and dst_tid >= 0) else 0.0),
                    )
                    if _abort_check():
                        return
                    if not ok_n2:
                        _fail(4, 64, f"Không tới được kệ đích {dst_desc}: {msg_n2}")
                        return
                    time.sleep(0.4)
                    if _abort_check():
                        return

                    # 4.0. Tự động căn chỉnh ArUco thẳng & song song đúng mã Tag kệ đặt trước khi trả hàng
                    if use_aruco and dst_tid >= 0:
                        t_ar2 = f"🎯 [4/5] Căn chỉnh ArUco #{dst_tid} tại {dst_desc} (cự ly {align_cm:.0f}cm)..."
                        _emit_real_pick_status(running=True, phase="ALIGN_ARUCO_DST", text=t_ar2)
                        _update_mission(step=4, step_name=f"Căn ArUco #{dst_tid}", progress=66, status_text=t_ar2)

                        def _cb_ar2(st_a):
                            s_st = st_a.get("state", "ALIGNING")
                            s_z = st_a.get("z_m")
                            s_yaw = st_a.get("yaw_deg")
                            info_s = f" | z={s_z*100:.1f}cm, yaw={s_yaw:+.1f}°" if (s_z is not None and s_yaw is not None) else ""
                            _emit_real_pick_status(
                                running=True,
                                phase="ALIGN_ARUCO_DST",
                                text=f"🎯 [4/5] Đang căn ArUco #{dst_tid} ({s_st}{info_s})...",
                            )

                        ok_a2, msg_a2 = bridge.align_aruco_and_wait(
                            dst_tid, target_distance=align_m, timeout_s=55.0, cancel_event=cancel_ev, status_cb=_cb_ar2
                        )
                        if _abort_check():
                            return
                        if not ok_a2:
                            _fail(4, 66, f"Căn ArUco #{dst_tid} tại {dst_desc} thất bại: {msg_a2}")
                            return
                        _emit_real_pick_status(running=True, phase="ALIGNED_DST", text=f"✅ [4/5] {msg_a2}")
                        time.sleep(0.35)
                        if _abort_check():
                            return

                # 4a. Xe lùi ra 10cm trước khi duỗi cánh tay (đo chính xác quãng lùi thực tế theo /odom để bước 4c không bao giờ tiến lố!)
                eff_place_adv_m = place_advance_m
                eff_place_adv_cm = place_advance_cm
                eff_place_ret_m = place_retreat_m
                eff_place_ret_cm = place_retreat_cm
                if not req.skip_nav:
                    with bridge.lock:
                        has_pre_odom = (time.time() - bridge.last_odom_time) < 0.8
                        ox_pre0, oy_pre0, oyaw_pre0 = bridge.odom_pose
                    t_pre2 = f"⬅️ [4/5] Xe lùi ra {place_pre_retreat_cm:.1f} cm trước khi duỗi cánh tay trả hàng..."
                    _emit_real_pick_status(running=True, phase="PRE_RETREAT_DST", text=t_pre2)
                    _update_mission(step=4, step_name=f"Xe lùi ra {place_pre_retreat_cm:.0f} cm", progress=68, status_text=t_pre2)
                    ok_pre2, msg_pre2 = bridge.drive_straight_distance(-(place_pre_retreat_cm / 100.0), speed_mps=0.11, cancel_event=cancel_ev)
                    if _abort_check():
                        return
                    if not ok_pre2:
                        _fail(4, 68, f"Xe lùi ra {place_pre_retreat_cm:.0f}cm trước kệ đặt thất bại: {msg_pre2}")
                        return
                    if has_pre_odom:
                        with bridge.lock:
                            ox_pre1, oy_pre1, _ = bridge.odom_pose
                        proj_back = -((ox_pre1 - ox_pre0) * math.cos(oyaw_pre0) + (oy_pre1 - oy_pre0) * math.sin(oyaw_pre0))
                        actual_pre_m = max(0.04, min(0.14, float(proj_back)))
                        eff_place_adv_m = actual_pre_m + (place_net_in_cm / 100.0)
                        eff_place_adv_cm = eff_place_adv_m * 100.0
                        eff_place_ret_m = max(0.14, eff_place_adv_m)
                        eff_place_ret_cm = eff_place_ret_m * 100.0

                # 4b. Duỗi tay mang hàng ra
                t_ext2 = f"🦾 [4/5] Duỗi cánh tay mang hàng ra tại {dst_desc} (T{dst_tier})..."
                _emit_real_pick_status(running=True, phase=f"EXTEND_PLACE_T{dst_tier}", text=t_ext2)
                _update_mission(step=4, step_name=f"Duỗi tay đặt T{dst_tier}", progress=73, status_text=t_ext2)
                ok_epl, msg_epl = _call_scara_or_virtual(f"extend_place_t{dst_tier}", timeout_s=75.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
                if _abort_check():
                    return
                if not ok_epl:
                    _fail(4, 73, f"Duỗi tay đặt T{dst_tier} thất bại: {msg_epl}")
                    return

                # 4c. Xe tiến chậm êm (0.08 m/s) vừa đủ đặt hộp gọn vào lòng kệ (bù theo đúng quãng lùi 4a, không đẩy chạm thành kệ!)
                if not req.skip_nav:
                    t_in2 = f"➡️ [4/5] Xe tiến chậm {eff_place_adv_cm:.1f} cm đặt hàng gọn vào kệ đích..."
                    _emit_real_pick_status(running=True, phase="APPROACH_DST", text=t_in2)
                    _update_mission(step=4, step_name=f"Xe tiến lên {eff_place_adv_cm:.1f} cm", progress=78, status_text=t_in2)
                    ok_in2, msg_in2 = bridge.drive_straight_distance(+eff_place_adv_m, speed_mps=0.08, cancel_event=cancel_ev)
                    if _abort_check():
                        return
                    if not ok_in2:
                        _fail(4, 78, f"Xe tiến lên {eff_place_adv_cm:.1f}cm vào kệ đặt thất bại: {msg_in2}")
                        return

                # 4d. Đặt & mở kẹp thả vật
                t_rl = f"📦 [4/5] Đặt & mở kẹp nhả hàng tại {dst_desc} (T{dst_tier})..."
                _emit_real_pick_status(running=True, phase=f"RELEASE_T{dst_tier}", text=t_rl)
                _update_mission(step=4, step_name=f"Thả hàng T{dst_tier}", progress=83, status_text=t_rl)
                ok_rl, msg_rl = _call_scara_or_virtual(f"release_t{dst_tier}", timeout_s=35.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
                if _abort_check():
                    return
                if not ok_rl:
                    _fail(4, 83, f"Thả hàng T{dst_tier} thất bại: {msg_rl}")
                    return
                if bridge and picked_real_box and dst_tid >= 0:
                    bridge.record_box_placed(picked_real_box, dst_tid, dst_tier=dst_tier)
                    _broadcast_boxes_and_racks()

                # 4e. Xe lùi chậm êm (0.08 m/s) rút kẹp thoát hẳn khỏi hộp & kệ không kéo lệch phôi
                if not req.skip_nav:
                    t_out2 = f"⬅️ [4/5] Xe lùi chậm {eff_place_ret_cm:.1f} cm rút kẹp khỏi hàng & kệ..."
                    _emit_real_pick_status(running=True, phase="RETREAT_DST", text=t_out2)
                    _update_mission(step=4, step_name=f"Xe lùi thoát {eff_place_ret_cm:.1f} cm", progress=87, status_text=t_out2)
                    ok_out2, msg_out2 = bridge.drive_straight_distance(-eff_place_ret_m, speed_mps=0.08, cancel_event=cancel_ev)
                    if _abort_check():
                        return
                    if not ok_out2:
                        _fail(4, 87, f"Xe lùi khỏi kệ đặt thất bại: {msg_out2}")
                        return

                # 4f. Thu tay về HOME an toàn
                t_ret2 = "🏠 [4/5] Thu tay về HOME an toàn sau khi trả hàng..."
                _emit_real_pick_status(running=True, phase="RETRACT_DST", text=t_ret2)
                _update_mission(step=4, step_name="Thu tay về HOME", progress=91, status_text=t_ret2)
                ok_ret2, msg_ret2 = _call_scara_or_virtual("retract_home", timeout_s=95.0, cancel_event=cancel_ev, allow_virtual=allow_virt)
                if _abort_check():
                    return
                if not ok_ret2:
                    _fail(4, 91, f"Thu tay về HOME sau đặt thất bại: {msg_ret2}")
                    return

            # ── BƯỚC 5: Quay về HOME đúng góc thẳng chuẩn ────────────────────
            if req.return_home and not req.skip_nav:
                hx, hy, hyaw = _get_active_home_pose()
                t_ret = f"🏠 [5/5] Xe tự động quay về trạm HOME ({hx:.2f}, {hy:.2f})..."
                _emit_real_pick_status(
                    running=True,
                    phase="RETURNING_HOME",
                    text=t_ret,
                    goal={"x": hx, "y": hy, "yaw": hyaw, "label": "HOME"},
                )
                _update_mission(step=5, step_name="Xe quay về HOME", progress=95, status_text=t_ret)
                ok_r, msg_r = bridge.navigate_home_and_dock(
                    hx, hy, hyaw, timeout_s=85.0, cancel_event=cancel_ev, move_arm=False
                )
                if _abort_check():
                    return
                if not ok_r:
                    _fail(5, 95, f"Đã hoàn tất gắp/đặt nhưng về HOME gặp lỗi: {msg_r}")
                    return

            done_txt = (
                f"✅ HOÀN TẤT: Đã lấy {src_desc} ➔ Đặt vào {dst_desc}{' & Về HOME' if (req.return_home and not req.skip_nav) else ''}!"
                if has_dst
                else f"✅ HOÀN TẤT: Đã lấy hàng tại {src_desc}{' & Mang về HOME' if (req.return_home and not req.skip_nav) else ''}!"
            )
            if bridge:
                bridge.clear_paths()
            _emit_real_pick_status(running=False, phase="COMPLETED", text=done_txt, goal=None)
            _update_mission(active=False, step=5, step_name="Hoàn tất nhiệm vụ", progress=100, status_text=done_txt)
            _record_notif("in", done_txt)
            _emit_ws_from_thread({"type": "notification", "data": {"level": "success", "text": done_txt}})
        except Exception as e:
            if bridge:
                bridge.clear_paths()
            _fail(3, 0, f"Lỗi không mong muốn: {e}")

    threading.Thread(target=_transfer_worker, daemon=True).start()
    return {
        "success": True,
        "message": start_txt,
        "src": {"shelf": src_key, "col": src_col, "tier": src_tier, "x": src_x, "y": src_y, "yaw": src_yaw, "label": src_desc},
        "dst": (
            {"shelf": dst_key, "col": dst_col, "tier": dst_tier, "x": dst_x, "y": dst_y, "yaw": dst_yaw, "label": dst_desc}
            if has_dst
            else None
        ),
        "approach_cm": approach_cm,
        "return_home": bool(req.return_home),
        "skip_nav": bool(req.skip_nav),
    }


@app.post("/api/real_pick/save_shelf_pose")
async def api_save_real_shelf_pose(req: SaveShelfPoseIn):
    """Lưu tọa độ đứng trước kệ (target_pose) theo đúng vị trí hiện tại của robot thật trên bản đồ."""
    if not bridge:
        raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")
    key = _normalize_real_shelf_key(req.shelf_key)
    if key not in REAL_SHELF_TAGS or key == "home":
        raise HTTPException(status_code=400, detail=f"Kệ '{req.shelf_key}' không hợp lệ.")
    cols_map = REAL_SHELF_TAGS[key]
    col_c = max(1, min(len(cols_map), int(req.col or 1)))
    tid = int(cols_map[col_c])

    st = bridge.get_robot_status()
    rx = round(float(st.get("x", 0.0)), 3)
    ry = round(float(st.get("y", 0.0)), 3)
    ryaw = round(float(st.get("yaw", 0.0)), 4)

    # Cập nhật file tọa độ kệ riêng của bản đồ đang chạy (không ghi đè tag_locations.yaml của phòng lab!)
    tag_yaml_path, layout_yaml_path = _get_real_config_paths(ensure_exists=True)
    if not os.path.exists(tag_yaml_path):
        raise HTTPException(status_code=404, detail=f"Không tìm thấy {tag_yaml_path}")
    with open(tag_yaml_path, "r", encoding="utf-8") as f:
        tdata = yaml.safe_load(f) or {}
    tags = tdata.setdefault("tags", {})
    entry = tags.setdefault(tid, {"name": f"{REAL_SHELF_LABELS.get(key, key)} - Cột {col_c}", "shelf_key": key, "col": col_c})
    entry["target_pose"] = {"x": rx, "y": ry, "yaw": ryaw}
    entry["tag_pose"] = {
        "x": round(rx + 0.34 * math.cos(ryaw), 3),
        "y": round(ry + 0.34 * math.sin(ryaw), 3),
        "z": float((entry.get("tag_pose") or {}).get("z", 0.073)),
    }
    with open(tag_yaml_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(tdata, f, allow_unicode=True, sort_keys=False)

    # Cập nhật tâm kệ trong layout yaml tương ứng dựa trên trung bình các cột của kệ đó
    if os.path.exists(layout_yaml_path):
        try:
            with open(layout_yaml_path, "r", encoding="utf-8") as f:
                ldata = yaml.safe_load(f) or {}
            col_centers = []
            for cid in cols_map.values():
                te = tags.get(int(cid)) or {}
                tp = te.get("target_pose") or {}
                if "x" in tp and "y" in tp and "yaw" in tp:
                    cyaw = float(tp["yaw"])
                    col_centers.append((float(tp["x"]) + 0.46 * math.cos(cyaw), float(tp["y"]) + 0.46 * math.sin(cyaw)))
            if col_centers:
                avg_x = round(sum(p[0] for p in col_centers) / len(col_centers), 3)
                avg_y = round(sum(p[1] for p in col_centers) / len(col_centers), 3)
                for sh in ldata.get("shelves", []):
                    if sh.get("key") == key:
                        sh["center"] = [avg_x, avg_y]
                        sh["is_vertical"] = abs(math.cos(ryaw)) > abs(math.sin(ryaw))
                        break
                with open(layout_yaml_path, "w", encoding="utf-8") as f:
                    yaml.safe_dump(ldata, f, allow_unicode=True, sort_keys=False)
        except Exception as e:
            print(f"Cảnh báo cập nhật real_map_layout.yaml: {e}")

    # Xóa cache thư mục kệ trong bridge để đọc lại ngay
    if hasattr(bridge, "_real_shelf_dir_cache"):
        bridge._real_shelf_dir_cache = None

    label = f"{REAL_SHELF_LABELS.get(key, key)} Cột {col_c} (#{tid})"
    msg_txt = f"📍 Đã lưu tọa độ mới cho {label}: ({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.0f}°)!"
    _emit_real_pick_status(running=False, phase="SAVED_POSE", text=msg_txt)
    _record_notif("map", msg_txt)
    return {
        "success": True,
        "message": msg_txt,
        "pose": {"x": rx, "y": ry, "yaw": ryaw, "tag_id": tid},
        "real_shelves": _build_real_shelves_catalog(),
        "layout": _load_map_layout(),
    }


@app.post("/api/real_pick/stop")
async def api_real_pick_stop():
    """Dừng khẩn cấp ngay cả xe Nav2, ArUco Align lẫn cánh tay SCARA Mega 2560."""
    _cancel_active_mission()
    if bridge:
        bridge.set_aruco_align_enabled(False)
        bridge.cancel_navigation()
        await asyncio.to_thread(bridge.stop_scara)
    txt = "🛑 Đã dừng khẩn cấp cả xe di chuyển lẫn cánh tay SCARA!"
    _emit_real_pick_status(running=False, phase="STOPPED", text=txt, goal=None)
    _update_mission(active=False, step=0, step_name="Đã dừng khẩn cấp", progress=0, status_text=txt)
    return {"success": True, "message": txt}


class TargetTagIn(BaseModel):
    tag_id: int


@app.get("/api/tags")
async def api_get_tags():
    """Lấy danh mục các mã ArUco trong kho."""
    if bridge:
        return bridge.get_tag_directory()
    return {}


@app.post("/api/target_tag")
async def api_target_tag(data: TargetTagIn):
    """Gửi lệnh điều hướng đến mã ArUco Tag kệ hoặc mã hộp hàng chỉ định."""
    if bridge:
        _cancel_active_mission()
        bridge.cancel_navigation()
        ok, msg = bridge.send_target_tag_id(data.tag_id)
        _record_notif("home" if data.tag_id in (21, 45) else "in", msg)
        _update_mission(
            active=False,
            action="goto",
            rack=f"Tag {data.tag_id}",
            tag_id=int(data.tag_id),
            step=2,
            step_name=f"Điều hướng tới Tag #{data.tag_id}",
            progress=50,
            status_text=msg,
        )
        return {"success": ok, "message": msg}
    raise HTTPException(status_code=503, detail="WebBridge chưa sẵn sàng")


# ── Phục vụ Giao diện Tĩnh (Static Files - Mục 8.4) ──────────────────────────
src_static_candidate = f"{_WS_ROOT}/src/wh_web/wh_web/static"
if os.path.exists(src_static_candidate):
    static_dir = src_static_candidate
else:
    static_dir = os.path.join(os.path.dirname(__file__), "static")
if os.path.exists(static_dir):
    NO_CACHE_HEADERS = {
        "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
        "Pragma": "no-cache",
        "Expires": "0",
    }

    @app.get("/", include_in_schema=False)
    async def serve_root():
        return FileResponse(os.path.join(static_dir, "index.html"), headers=NO_CACHE_HEADERS)

    @app.get("/app.js", include_in_schema=False)
    async def serve_app_js():
        return FileResponse(
            os.path.join(static_dir, "app.js"),
            media_type="application/javascript",
            headers=NO_CACHE_HEADERS,
        )

    @app.get("/style.css", include_in_schema=False)
    async def serve_style_css():
        return FileResponse(
            os.path.join(static_dir, "style.css"),
            media_type="text/css",
            headers=NO_CACHE_HEADERS,
        )

    app.mount("/", StaticFiles(directory=static_dir, html=True), name="static")


def main():
    """Khởi động Uvicorn Web Server lắng nghe trên 0.0.0.0:8000."""
    import uvicorn
    uvicorn.run(
        "wh_web.app:app",
        host="0.0.0.0",
        port=8000,
        reload=False,
        log_level="info",
        timeout_graceful_shutdown=1,
    )


if __name__ == "__main__":
    main()
