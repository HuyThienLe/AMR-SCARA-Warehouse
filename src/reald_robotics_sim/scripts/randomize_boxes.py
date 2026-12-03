#!/usr/bin/env python3
"""randomize_boxes.py – Sắp xếp ngẫu nhiên các hộp hàng 5 cm có dán mã ArUco lên các kệ kho.

Tính năng:
1. Sinh ngẫu nhiên vị trí cho các hộp hàng ArUco (ID 22..44, chuẩn DICT_4X4_50,
   không trùng với tag kệ 0..20 và tag HOME 45) trên 33 ô kệ tầm với được của tay máy:
   - Tầng 1 (z = 0.125 m) & Tầng 2 (z = 0.225 m) của Kệ Nhập, Kệ Kho 1, Kệ Kho 2, Kệ Kho 3
   - Khay bàn Kệ Xuất 1, 2, 3 (z = 0.190 m)
2. Mỗi hộp hàng gắn đầy đủ 5 mặt sticker ArUco (4 mặt bên + mặt trên) dùng material
   Aruco/Tag<ID> để camera trên robot nhận diện và cánh tay gắp được từ mọi hướng.
3. Ghi lại khối <!-- PICK_BOXES_BEGIN --> ... <!-- PICK_BOXES_END --> trong warehouse.world
   và xuất bảng ánh xạ vị trí config/box_locations.yaml.
4. Hỗ trợ cờ --live để dịch chuyển ngay các hộp đang chạy trong Gazebo qua /gazebo/set_entity_state.
"""

import argparse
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

import random
import re
import sys
from typing import Dict, List, Optional, Tuple

import yaml

BOX_SIZE = 0.05
MARKER_SIZE = 0.044
BOX_Z_BY_TIER = {
    "t1": 0.125,    # Mặt ván tầng 1 tại z=0.100 -> tâm hộp 0.125
    "t2": 0.225,    # Mặt ván tầng 2 tại z=0.200 -> tâm hộp 0.225
    "tray": 0.125,  # Mặt kệ OUT 1 tầng tại z=0.100 -> tâm hộp 0.125
}

DEFAULT_BOX_IDS = list(range(22, 42))  # 20 hộp hàng dùng mã ArUco 22..41 (DICT_4X4_50)
ALL_BOX_IDS = list(range(22, 45))      # Tối đa 23 ID (22..44)

DEFAULT_WORLD_PATHS = [
    f"{_WS_ROOT}/src/reald_robotics_sim/worlds/warehouse.world",
]
ROOM_WORLD_PATHS = [
    f"{_WS_ROOT}/src/reald_robotics_sim/worlds/warehouse_phong_rieng.world",
]
DEFAULT_MANIFEST_PATHS = [
    f"{_WS_ROOT}/src/reald_robotics_sim/config/box_locations.yaml",
    f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/box_locations.yaml",
    os.path.expanduser("~/RB_warehouse_ws/src/reald_robotics/config/box_locations.yaml"),
]
ROOM_MANIFEST_PATHS = [
    f"{_WS_ROOT}/src/reald_robotics_sim/config/box_locations_map_phong_rieng.yaml",
    f"{_WS_ROOT}/src/reald_robotics_real/config/box_locations_map_phong_rieng.yaml",
    f"{_WS_ROOT}/install/reald_robotics_sim/share/reald_robotics_sim/config/box_locations_map_phong_rieng.yaml",
    f"{_WS_ROOT}/install/reald_robotics_real/share/reald_robotics_real/config/box_locations_map_phong_rieng.yaml",
]


def build_warehouse_slots(map_profile: str = "lab") -> List[Dict]:
    """Xây dựng danh sách ô kệ chuẩn 4 kệ trên map_kho_that (lab) hoặc map_phong_rieng (room)."""
    slots: List[Dict] = []

    if str(map_profile or "lab").strip().lower() in ("room", "phong_rieng", "map_phong_rieng"):
        # Khớp 1:1 bố cục & góc nghiêng +10° (+0.174533 rad) của Phòng Riêng thực (real_map_layout_map_phong_rieng.yaml)
        theta = math.radians(10.0)
        def _rot_slot(cx: float, cy: float, psi: float, lx: float):
            return (cx + math.cos(psi) * lx, cy + math.sin(psi) * lx)
        rack_specs = [
            {
                "rack": "Kệ IN (ke_in)",
                "rack_type": "in",
                "axis": "y",
                "aisle_sign": 1.0,
                "aisle_yaw": -math.pi / 2.0 + theta,
                "cols_xy": [
                    (*_rot_slot(0.5800, -0.5700, 0.0 + theta, +0.082), 0, "Cột 1"),
                    (*_rot_slot(0.5800, -0.5700, 0.0 + theta, -0.082), 1, "Cột 2"),
                ],
                "tiers": ["t1", "t2"],
            },
            {
                "rack": "Kệ Lưu Kho (ke_1)",
                "rack_type": "storage",
                "axis": "x",
                "aisle_sign": -1.0,
                "aisle_yaw": 0.0 + theta,
                "cols_xy": [
                    (*_rot_slot(1.7300, 0.0500, math.pi / 2.0 + theta, +0.082), 3, "Cột 1"),
                    (*_rot_slot(1.7300, 0.0500, math.pi / 2.0 + theta, -0.082), 4, "Cột 2"),
                ],
                "tiers": ["t1", "t2"],
            },
            {
                "rack": "Kệ OUT 1 (ke_out_1)",
                "rack_type": "out",
                "axis": "y",
                "aisle_sign": -1.0,
                "aisle_yaw": math.pi / 2.0 + theta,
                "cols_xy": [(0.5200, 0.9350, 12, "Cột 1")],
                "tiers": ["tray"],
            },
            {
                "rack": "Kệ OUT 2 (ke_out_2)",
                "rack_type": "out",
                "axis": "y",
                "aisle_sign": -1.0,
                "aisle_yaw": math.pi / 2.0 + theta,
                "cols_xy": [(1.1200, 1.0450, 15, "Cột 1")],
                "tiers": ["tray"],
            },
        ]
    else:
        rack_specs = [
            {
                "rack": "Kệ IN (ke_in)",
                "rack_type": "in",
                "axis": "y",
                "aisle_sign": 1.0,
                "depth": -0.3873,  # tag_y=-0.3400, depth_in=0.0473 -> -0.3873 (thẳng hàng Kệ Lưu Kho trên Tường Nam)
                "aisle_yaw": -math.pi / 2.0,
                "cols": [(2.918, 0, "Cột 1"), (3.082, 1, "Cột 2")],
                "tiers": ["t1", "t2"],
            },
            {
                "rack": "Kệ Lưu Kho (ke_1)",
                "rack_type": "storage",
                "axis": "y",
                "aisle_sign": 1.0,
                "depth": -0.3873,  # tag_y=-0.3400, depth_in=0.0473 -> -0.3873 (tâm kệ sâu 100mm)
                "aisle_yaw": -math.pi / 2.0,
                "cols": [(4.288, 3, "Cột 1"), (4.452, 4, "Cột 2")],
                "tiers": ["t1", "t2"],
            },
            {
                "rack": "Kệ OUT 1 (ke_out_1)",
                "rack_type": "out",
                "axis": "y",
                "aisle_sign": -1.0,
                "depth": 1.1673,   # tag_y=1.1200, depth_in=0.0473 -> +1.1673 (tâm kệ OUT sâu 100mm)
                "aisle_yaw": math.pi / 2.0,
                "cols": [(2.050, 12, "Cột 1")],
                "tiers": ["tray"],
            },
            {
                "rack": "Kệ OUT 2 (ke_out_2)",
                "rack_type": "out",
                "axis": "x",
                "aisle_sign": -1.0,
                "depth": 5.4873,   # tag_x=5.4400, depth_in=0.0473 -> +5.4873 (tâm kệ OUT sâu 100mm)
                "aisle_yaw": 0.0,
                "cols": [(0.860, 15, "Cột 1")],
                "tiers": ["tray"],
            },
        ]

    for spec in rack_specs:
        if "cols_xy" in spec:
            iter_cols = spec["cols_xy"]
        else:
            iter_cols = [
                (
                    lateral_val if spec["axis"] == "y" else spec["depth"],
                    spec["depth"] if spec["axis"] == "y" else lateral_val,
                    tag_id,
                    col_name,
                )
                for lateral_val, tag_id, col_name in spec["cols"]
            ]
        for x, y, tag_id, col_name in iter_cols:
            for tier in spec["tiers"]:
                slots.append(
                    {
                        "rack": spec["rack"],
                        "rack_type": spec.get("rack_type", "storage"),
                        "col_name": col_name,
                        "shelf_tag_id": tag_id,
                        "tier": tier,
                        "axis": spec["axis"],
                        "aisle_sign": spec["aisle_sign"],
                        "aisle_yaw": spec["aisle_yaw"],
                        "x": x,
                        "y": y,
                        "z": BOX_Z_BY_TIER[tier],
                    }
                )
    return slots


def _make_box_sdf(aruco_id: int, x: float, y: float, z: float, yaw: float) -> str:
    """Tạo hộp hàng carton trơn 5cm KHÔNG DÁN MÃ ARUCO (Cách 1: gắp theo offset từ ArUco kệ + ROI camera)."""
    return f"""    <model name="box_id{aruco_id}">
      <static>false</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <gravity>0</gravity>
        <velocity_decay><linear>12.0</linear><angular>12.0</angular></velocity_decay>
        <inertial>
          <mass>0.25</mass>
          <inertia><ixx>1.1e-4</ixx><iyy>1.1e-4</iyy><izz>1.1e-4</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <!-- Hộp carton trơn (không gắn sticker ArUco, không gắn collision để tránh ODE đẩy bật trên kệ) -->
        <visual name="vis_body">
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>0.05 0.05 0.05</size></box></geometry>
          <material>
            <ambient>0.82 0.56 0.22 1</ambient>
            <diffuse>0.82 0.56 0.22 1</diffuse>
          </material>
        </visual>
        <!-- Dải băng keo đóng thùng màu nâu đậm trên nắp (thuần trang trí hộp carton thật, không phải ArUco) -->
        <visual name="vis_tape_top">
          <pose>0 0 0.0252 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>0.0504 0.012 0.0006</size></box></geometry>
          <material>
            <ambient>0.48 0.30 0.12 1</ambient>
            <diffuse>0.48 0.30 0.12 1</diffuse>
          </material>
        </visual>
        <visual name="vis_tape_front">
          <pose>-0.0252 0 0.014 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>0.0006 0.012 0.022</size></box></geometry>
          <material>
            <ambient>0.48 0.30 0.12 1</ambient>
            <diffuse>0.48 0.30 0.12 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def generate_random_layout(
    count: int = 5,
    seed: Optional[int] = None,
    allowed_tiers: Optional[List[str]] = None,
    map_profile: str = "lab",
) -> List[Dict]:
    """Chọn ngẫu nhiên ô kệ Tầng 1 sao cho mỗi cột tối đa 1 hộp (không chồng lấn) và luôn chừa ô trống.

    Quy tắc (1 Kệ IN + 2 Kệ Lưu Kho + 2 Kệ OUT):
    - 2 Kệ xuất (ke_out_1, ke_out_2) ban đầu HOÀN TOÀN TRỐNG (0 hộp hàng).
    - Kệ nhập (ke_in, Tags 0..2) ưu tiên có 2 hộp (để test cả ô có hàng và ô trống bằng ROI).
    - 2 Kệ lưu kho (ke_1 Tags 3..5 & ke_2 Tags 6..8) chia đều phần còn lại, luôn chừa ô trống để nhập kho.
    - Tổng tối đa 7 hộp / 9 cột để luôn còn ít nhất 2 cột trống.
    """
    rng = random.Random(seed)
    slots = build_warehouse_slots(map_profile=map_profile)
    eff_tiers = set(allowed_tiers) if allowed_tiers else {"t1"}
    # Mỗi cặp (shelf_tag_id, tier) là 1 ô vật lý độc lập (Tầng 1 z=0.125m, Tầng 2 z=0.225m)
    unique_slots: List[Dict] = []
    seen_keys = set()
    for s in slots:
        tier_val = s.get("tier")
        if tier_val == "tray" or tier_val not in eff_tiers:
            continue
        key = (int(s["shelf_tag_id"]), tier_val)
        if key in seen_keys:
            continue
        seen_keys.add(key)
        unique_slots.append(s)

    storage_slots = [s for s in unique_slots if s.get("rack_type") == "storage"]
    in_slots = [s for s in unique_slots if s.get("rack_type") == "in"]

    if not in_slots and not storage_slots:
        raise ValueError("Không còn ô kệ hợp lệ nào để xếp hộp!")

    total_valid = len(in_slots) + len(storage_slots)
    max_cap = min(6 if "t2" in eff_tiers else 3, max(1, total_valid - 2))
    n = max(1, min(int(count), max_cap, total_valid, len(ALL_BOX_IDS)))

    # Kệ IN ưu tiên có 2 hộp (phủ cả T1 & T2 nếu bật 2 tầng), phần còn lại đặt lên Kệ Lưu Kho (chừa ô trống)
    target_in = 2 if n >= 3 else n
    n_in = min(len(in_slots), target_in) if in_slots else 0
    n_storage = min(len(storage_slots), max(0, n - n_in))
    if n_in + n_storage < n and len(in_slots) > n_in:
        n_in = min(len(in_slots), n - n_storage)

    def _pick_balanced_tiers(pool: List[Dict], k: int) -> List[Dict]:
        if k <= 0 or not pool:
            return []
        if "t1" in eff_tiers and "t2" in eff_tiers and k >= 2:
            t1_list = [s for s in pool if s["tier"] == "t1"]
            t2_list = [s for s in pool if s["tier"] == "t2"]
            rng.shuffle(t1_list)
            rng.shuffle(t2_list)
            out: List[Dict] = []
            if t1_list:
                out.append(t1_list.pop(0))
            if t2_list and len(out) < k:
                out.append(t2_list.pop(0))
            rem = t1_list + t2_list
            rng.shuffle(rem)
            out.extend(rem[: max(0, k - len(out))])
            return out
        return rng.sample(pool, k) if k < len(pool) else list(pool[:k])

    chosen_in = _pick_balanced_tiers(in_slots, n_in)
    chosen_storage = _pick_balanced_tiers(storage_slots, n_storage)

    chosen_slots = chosen_in + chosen_storage
    rng.shuffle(chosen_slots)

    n_actual = len(chosen_slots)
    chosen_ids = list(DEFAULT_BOX_IDS[:n_actual]) if n_actual <= len(DEFAULT_BOX_IDS) else list(ALL_BOX_IDS[:n_actual])
    rng.shuffle(chosen_ids)

    layout = []
    for bid, slot in zip(chosen_ids, chosen_slots):
        lat_jit = rng.uniform(-0.004, 0.004)
        dep_jit = rng.uniform(-0.004, 0.004) * slot["aisle_sign"]
        yaw_jit = rng.uniform(-0.03, 0.03)

        if slot["axis"] == "y":
            bx = slot["x"] + lat_jit
            by = slot["y"] + dep_jit
        else:
            bx = slot["x"] + dep_jit
            by = slot["y"] + lat_jit
        bz = slot["z"]
        byaw = slot["aisle_yaw"] + yaw_jit

        layout.append(
            {
                "box_id": bid,
                "model_name": f"box_id{bid}",
                "aruco_id": bid,
                "shelf_tag_id": slot["shelf_tag_id"],
                "rack": slot["rack"],
                "col_name": slot["col_name"],
                "tier": slot["tier"],
                "x": round(bx, 4),
                "y": round(by, 4),
                "z": round(bz, 4),
                "yaw": round(byaw, 4),
            }
        )
    layout.sort(key=lambda item: item["box_id"])
    return layout


def write_world_and_manifest(
    layout: List[Dict],
    world_paths: Optional[List[str]] = None,
    manifest_paths: Optional[List[str]] = None,
) -> None:
    """Cập nhật khối PICK_BOXES trong warehouse.world và ghi box_locations.yaml."""
    w_paths = world_paths or DEFAULT_WORLD_PATHS
    m_paths = manifest_paths or DEFAULT_MANIFEST_PATHS

    box_blocks = "\n".join(
        _make_box_sdf(item["aruco_id"], item["x"], item["y"], item["z"], item["yaw"])
        for item in layout
    )
    new_section = (
        "    <!-- PICK_BOXES_BEGIN -->\n"
        "    <!-- Hop hang 5cm dan ma ArUco (ID 22..44) xep ngau nhien tren ke (gravity=0 + velocity_decay) -->\n"
        f"{box_blocks}\n"
        "    <!-- PICK_BOXES_END -->"
    )
    pattern = re.compile(
        r"    <!-- PICK_BOXES_BEGIN -->.*?<!-- PICK_BOXES_END -->",
        flags=re.DOTALL,
    )

    for wpath in w_paths:
        if not os.path.exists(wpath):
            continue
        with open(wpath, "r", encoding="utf-8") as f:
            txt = f.read()
        if pattern.search(txt):
            updated = pattern.sub(new_section, txt, count=1)
        elif "</world>" in txt:
            updated = txt.replace("  </world>", f"{new_section}\n  </world>", 1)
        else:
            raise RuntimeError(f"Không tìm thấy thẻ </world> trong {wpath}")
        with open(wpath, "w", encoding="utf-8") as f:
            f.write(updated)

    manifest_data = {
        "boxes": {
            item["aruco_id"]: {
                "model_name": item["model_name"],
                "aruco_id": item["aruco_id"],
                "shelf_tag_id": item["shelf_tag_id"],
                "rack": item["rack"],
                "col_name": item["col_name"],
                "tier": item["tier"],
                "pose": {
                    "x": item["x"],
                    "y": item["y"],
                    "z": item["z"],
                    "yaw": item["yaw"],
                },
            }
            for item in layout
        }
    }
    for mpath in m_paths:
        parent = os.path.dirname(mpath)
        if os.path.isdir(os.path.dirname(parent)):
            os.makedirs(parent, exist_ok=True)
            with open(mpath, "w", encoding="utf-8") as f:
                yaml.safe_dump(manifest_data, f, allow_unicode=True, sort_keys=False)


def apply_live_gazebo_poses(layout: List[Dict]) -> int:
    """Dịch chuyển trực tiếp các hộp box_id* trong Gazebo đang chạy qua 2 bước chống va chạm chồng lấn."""
    import time as _time
    import rclpy
    from gazebo_msgs.msg import EntityState
    from gazebo_msgs.srv import SetEntityState

    rclpy.init()
    node = rclpy.create_node("randomize_boxes_live")
    moved = 0
    try:
        cli = node.create_client(SetEntityState, "/gazebo/set_entity_state")
        if not cli.wait_for_service(timeout_sec=3.0):
            print("[CẢNH BÁO] Service /gazebo/set_entity_state chưa sẵn sàng (chỉ cập nhật file world).", file=sys.stderr)
            return 0

        def set_pose(name: str, x: float, y: float, z: float, yaw: float) -> bool:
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
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
            return bool(fut.done() and fut.result() and fut.result().success)

        # Bước 1: Nhấc tất cả hộp lên lưới chờ trên cao trong vùng kho thật (cách nhau >= 0.35m)
        for idx, item in enumerate(layout):
            set_pose(item["model_name"], 0.50 + 0.35 * (idx % 8), 0.20 + 0.35 * (idx // 8), 1.50, 0.0)
        _time.sleep(0.15)

        # Bước 2: Đưa các hộp thừa không nằm trong layout ra vùng chờ ngoài kho (tránh đè lên ô kệ)
        used_ids = {int(item["aruco_id"]) for item in layout}
        unused_ids = [bid for bid in ALL_BOX_IDS if bid not in used_ids]
        for idx, bid in enumerate(unused_ids):
            set_pose(f"box_id{bid}", -10.0 - 0.3 * idx, -10.0, 0.025, 0.0)

        # Bước 3: Đặt từng hộp vào đúng ô kệ ngẫu nhiên mới mà không chạm hộp khác
        for item in layout:
            if set_pose(item["model_name"], item["x"], item["y"], item["z"], item["yaw"]):
                moved += 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return moved


def randomize_world(
    count: int = 5,
    seed: Optional[int] = None,
    allowed_tiers: Optional[List[str]] = None,
    world_paths: Optional[List[str]] = None,
    map_profile: Optional[str] = None,
) -> List[Dict]:
    eff_profile = map_profile
    if not eff_profile:
        eff_profile = "room" if any("phong_rieng" in str(p) for p in (world_paths or [])) else "lab"
    is_room = str(eff_profile).strip().lower() in ("room", "phong_rieng", "map_phong_rieng")
    eff_worlds = world_paths or (ROOM_WORLD_PATHS if is_room else DEFAULT_WORLD_PATHS)
    eff_manifests = ROOM_MANIFEST_PATHS if is_room else DEFAULT_MANIFEST_PATHS
    layout = generate_random_layout(count=count, seed=seed, allowed_tiers=allowed_tiers, map_profile=eff_profile)
    write_world_and_manifest(layout, world_paths=eff_worlds, manifest_paths=eff_manifests)
    return layout


def main():
    parser = argparse.ArgumentParser(description="Xếp ngẫu nhiên hộp hàng trơn (không ArUco) trên 4 kệ kho Gazebo")
    parser.add_argument("--count", type=int, default=5, help="Số lượng hộp hàng (1..7, mặc định 5)")
    parser.add_argument("--seed", type=int, default=None, help="Seed ngẫu nhiên cố định (bỏ trống = ngẫu nhiên)")
    parser.add_argument(
        "--tiers",
        type=str,
        default="t1",
        help="Các tầng được phép đặt hộp (mặc định: t1)",
    )
    parser.add_argument("--profile", type=str, default=None, help="lab | room (tự động nhận diện nếu truyền --world)")
    parser.add_argument("--world", type=str, default=None, help="Đường dẫn file .world tùy chọn")
    parser.add_argument("--live", action="store_true", help="Dịch chuyển trực tiếp các hộp trong Gazebo đang mở")
    args = parser.parse_args()

    tiers = [t.strip() for t in args.tiers.split(",") if t.strip()]
    is_room = str(args.profile or "").strip().lower() in ("room", "phong_rieng", "map_phong_rieng")
    world_paths = [args.world] if args.world else (ROOM_WORLD_PATHS if is_room else DEFAULT_WORLD_PATHS)
    layout = randomize_world(
        count=args.count,
        seed=args.seed,
        allowed_tiers=tiers,
        world_paths=world_paths,
        map_profile=args.profile,
    )

    print(f"=== ĐÃ SẮP XẾP NGẪU NHIÊN {len(layout)} HỘP HÀNG ARUCO ===")
    for item in layout:
        print(
            f" - {item['model_name']} (ArUco #{item['aruco_id']}) -> {item['rack']} | "
            f"{item['col_name']} (Tag kệ {item['shelf_tag_id']}, {item['tier']}) "
            f"@ ({item['x']:+.3f}, {item['y']:+.3f}, {item['z']:.3f})"
        )

    if args.live:
        moved = apply_live_gazebo_poses(layout)
        print(f"-> Đã cập nhật trực tiếp {moved}/{len(layout)} hộp trong Gazebo (/gazebo/set_entity_state).")


if __name__ == "__main__":
    main()

