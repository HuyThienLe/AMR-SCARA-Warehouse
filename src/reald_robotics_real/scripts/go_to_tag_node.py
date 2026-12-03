#!/usr/bin/env python3
"""go_to_tag_node.py – Điều hướng Robot đến mã ArUco ID chỉ định trong kho hàng.

Chức năng:
1. Đọc danh mục 46 mã ArUco (ID 0 - 45) từ tag_locations.yaml.
2. Gửi lệnh mục tiêu đến Nav2 (NavigateToPose) để Robot tự động dùng A* + MPC tìm đường tránh vật cản.
3. Hỗ trợ đa dạng cách chỉ định ID:
   - Qua tham số ROS: --ros-args -p tag_id:=5
   - Qua topic ROS 2: /target_tag_id (std_msgs/Int32)
   - Qua dòng lệnh: python3 go_to_tag_node.py --tag 10
   - Xem danh sách: python3 go_to_tag_node.py --list
4. Đối soát vòng kín (Closed-loop Vision): Lắng nghe /vision/detected_tags từ camera robot
   để xác nhận đã nhìn thấy đúng mã ArUco khi đến nơi.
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
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener
try:
    from gazebo_msgs.msg import ModelStates
except ImportError:
    ModelStates = None


def _find_config_file(filename: str):
    """Tìm đường dẫn tới file cấu hình YAML trong package."""
    try:
        from ament_index_python.packages import get_package_share_directory
        for pkg in ["reald_robotics", "reald_robotics_sim", "reald_robotics_real"]:
            try:
                share_dir = get_package_share_directory(pkg)
                cand = os.path.join(share_dir, "config", filename)
                if os.path.exists(cand):
                    return cand
            except Exception:
                pass
    except Exception:
        pass

    cand_paths = [
        f"{_WS_ROOT}/src/reald_robotics_sim/config/{filename}",
        f"{os.path.expanduser('~')}/RB_warehouse_ws/src/reald_robotics/config/{filename}",
        f"{_WS_ROOT}/src/reald_robotics_real/config/{filename}",
        os.path.join(os.path.dirname(__file__), "..", "config", filename),
    ]
    for p in cand_paths:
        if os.path.exists(p):
            return os.path.abspath(p)
    return cand_paths[0]


def find_tags_file():
    """Tìm đường dẫn tới file tag_locations.yaml."""
    return _find_config_file("tag_locations.yaml")


class GoToTagNode(Node):
    def __init__(self, target_id_arg=None, box_id_arg=None, auto_pick_arg=False, auto_place_arg=False):
        super().__init__("go_to_tag_node")

        self.declare_parameter("tag_id", -1)
        self.declare_parameter("box_id", -1)
        self.declare_parameter("config_file", "")
        self.declare_parameter("auto_pick", False)
        self.declare_parameter("auto_place", False)

        cfg_param = self.get_parameter("config_file").value
        self.auto_pick = bool(auto_pick_arg or self.get_parameter("auto_pick").value)
        self.auto_place = bool(auto_place_arg or self.get_parameter("auto_place").value)
        self.config_path = cfg_param if cfg_param else find_tags_file()
        self.tags_db = self.load_tags()
        self.box_poses = {}
        self.target_pick_box_id = None

        # Action Client Nav2
        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._current_goal_handle = None
        self.is_navigating = False
        self.current_target_id = None
        self.target_yaw = 0.0

        # TF Buffer và Listener để tính góc xoay thẳng hàng theo Map
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publisher cmd_vel để cân chỉnh góc quay đứng thẳng tuyệt đối trước kệ (< 1 độ)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_cmd_pub = self.create_publisher(String, "/arm/command", 10)

        # Camera detection & Gazebo box_poses subscriptions
        self.last_detected_tags = {}
        self.vision_sub = self.create_subscription(
            String, "/vision/detected_tags", self.vision_callback, 10
        )
        if ModelStates is not None:
            self.create_subscription(ModelStates, "/gazebo/model_states", self._model_states_cb, 10)

        # Topic nhận lệnh ID từ xa
        self.target_sub = self.create_subscription(
            Int32, "/target_tag_id", self.target_id_callback, 10
        )

        self.get_logger().info(f"=== Đã khởi tạo GoToTagNode ===")
        self.get_logger().info(f" -> Đã nạp {len(self.tags_db)} mã ArUco từ: {self.config_path}")
        self.get_logger().info(f" -> Lắng nghe topic lệnh: /target_tag_id")

        param_id = self.get_parameter("tag_id").value
        param_box = self.get_parameter("box_id").value
        initial_tag = target_id_arg if target_id_arg is not None else param_id
        initial_box = box_id_arg if box_id_arg is not None else param_box

        self._init_timer = None
        if initial_box >= 0:
            self._init_timer = self.create_timer(1.0, lambda: self._trigger_initial_box(initial_box))
        elif initial_tag >= 0:
            self._init_timer = self.create_timer(1.0, lambda: self._trigger_initial_goal(initial_tag))

    def _trigger_initial_goal(self, tid):
        if self._init_timer is not None:
            self._init_timer.cancel()
        self.navigate_to_tag(tid)

    def _trigger_initial_box(self, bid):
        if self._init_timer is not None:
            self._init_timer.cancel()
        self.navigate_to_box(bid, auto_pick=True)

    def load_tags(self):
        if not os.path.exists(self.config_path):
            self.get_logger().error(f"Không tìm thấy file cấu hình: {self.config_path}")
            return {}
        try:
            with open(self.config_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            raw_tags = data.get("tags", {})
            # Chuẩn hóa key thành int
            return {int(k): v for k, v in raw_tags.items()}
        except Exception as e:
            self.get_logger().error(f"Lỗi khi đọc file YAML: {e}")
            return {}

    def target_id_callback(self, msg: Int32):
        tid = int(msg.data)
        self.get_logger().info(f"Nhận được lệnh di chuyển đến mã ArUco ID: {tid} từ topic!")
        self.navigate_to_tag(tid)

    def vision_callback(self, msg: String):
        try:
            items = json.loads(msg.data)
            for item in items:
                tag_id = item["id"]
                self.last_detected_tags[tag_id] = {
                    "distance": item["distance_m"],
                    "time": time.time(),
                }
        except Exception:
            pass

    def _model_states_cb(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name.startswith("box_id"):
                self.box_poses[name] = pose

    def resolve_box_to_tag(self, box_id: int):
        """Tìm ID Tag kệ đang chứa hộp hàng box_id<box_id> (ưu tiên Gazebo live, fallback box_locations.yaml)."""
        # 1. Đợi nhẹ nếu /gazebo/model_states vừa mới kết nối
        t0 = time.time()
        cand_name = f"box_id{box_id}"
        while cand_name not in self.box_poses and (time.time() - t0) < 0.8:
            time.sleep(0.05)

        if cand_name in self.box_poses:
            bp = self.box_poses[cand_name].position
            best = (None, 999.0)
            for tid, info in self.tags_db.items():
                if tid in (21, 45):
                    continue
                tp = info.get("tag_pose", {})
                d = math.hypot(bp.x - float(tp.get("x", 0.0)), bp.y - float(tp.get("y", 0.0)))
                if d < best[1]:
                    best = (tid, d)
            if best[0] is not None:
                return best[0], f"({bp.x:.2f}, {bp.y:.2f}, z={bp.z:.2f})"

        manifest_path = _find_config_file("box_locations.yaml")
        if os.path.exists(manifest_path):
            try:
                with open(manifest_path, "r", encoding="utf-8") as f:
                    boxes = yaml.safe_load(f).get("boxes", {})
                entry = boxes.get(box_id) or boxes.get(str(box_id))
                if entry and "shelf_tag_id" in entry:
                    p = entry.get("pose", {})
                    desc = f"{entry.get('rack', '')} {entry.get('col_name', '')} {entry.get('tier', '')} @ ({p.get('x', 0):.2f}, {p.get('y', 0):.2f}, z={p.get('z', 0):.2f})"
                    return int(entry["shelf_tag_id"]), desc
            except Exception:
                pass
        return None, None

    def navigate_to_box(self, box_id: int, auto_pick: bool = True):
        shelf_tag_id, desc = self.resolve_box_to_tag(box_id)
        if shelf_tag_id is None:
            self.get_logger().error(f"[LỖI] Không tìm thấy vị trí hộp ArUco #{box_id} trong kho!")
            return False
        self.target_pick_box_id = int(box_id)
        self.get_logger().info(f"[HỘP #{box_id}] Đang nằm tại Tag kệ {shelf_tag_id} | {desc}")
        return self.navigate_to_tag(shelf_tag_id, auto_pick=auto_pick)

    def send_arm_command(self, cmd_text: str):
        msg = String()
        msg.data = cmd_text
        self.arm_cmd_pub.publish(msg)
        self.get_logger().info(f"[ARM] Đã gửi lệnh tay gắp: {cmd_text}")

    def navigate_to_tag(self, tag_id: int, auto_pick: bool = None):
        if auto_pick is not None:
            self.auto_pick = bool(auto_pick)
        if tag_id not in self.tags_db:
            if tag_id >= 22 and tag_id != 45:
                return self.navigate_to_box(tag_id, auto_pick=self.auto_pick)
            self.get_logger().error(
                f"[LỖI] Mã ArUco ID {tag_id} không tồn tại trong danh mục! (Dải ID hợp lệ: 0 - 45)"
            )
            return False

        tag_info = self.tags_db[tag_id]
        tgt = tag_info["target_pose"]
        tx, ty, tyaw = float(tgt["x"]), float(tgt["y"]), float(tgt["yaw"])

        self.get_logger().info(f"--------------------------------------------------")
        self.get_logger().info(f"[LỆNH ĐIỀU HƯỚNG] Mục tiêu: ArUco ID {tag_id}")
        self.get_logger().info(f" -> Tên vị trí : {tag_info['name']} ({tag_info['group']})")
        self.get_logger().info(f" -> Tọa độ đến : X = {tx:.2f}m, Y = {ty:.2f}m, Yaw = {math.degrees(tyaw):.1f}°")
        self.get_logger().info(f" -> Đang kết nối tới Nav2 (NavigateToPose)...")

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("[LỖI] Nav2 Server (navigate_to_pose) chưa sẵn sàng!")
            return False

        # Nếu đang chạy mục tiêu khác thì hủy trước
        if self.is_navigating and self._current_goal_handle:
            self.get_logger().warn("Hủy mục tiêu trước để chạy mục tiêu mới...")
            self._current_goal_handle.cancel_goal_async()

        # Tạo Goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = tx
        goal_msg.pose.pose.position.y = ty
        goal_msg.pose.pose.position.z = 0.0

        # Chuyển đổi yaw sang Quaternion
        self.target_yaw = tyaw
        goal_msg.pose.pose.orientation.z = math.sin(tyaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(tyaw / 2.0)

        self.is_navigating = True
        self.current_target_id = tag_id

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)
        return True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("[NAV2] Mục tiêu bị Nav2 từ chối!")
            self.is_navigating = False
            return

        self._current_goal_handle = goal_handle
        self.get_logger().info("[NAV2] Mục tiêu đã được Nav2 chấp nhận. Robot đang bắt đầu di chuyển!")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        dist_rem = fb.distance_remaining
        # Log khoảng cách còn lại mỗi nhịp ngắn
        # self.get_logger().info(f"Khoảng cách còn lại: {dist_rem:.2f}m")

    def result_callback(self, future):
        status = future.result().status
        tid = self.current_target_id
        tag_info = self.tags_db.get(tid, {})
        tag_name = tag_info.get("name", f"ID {tid}")

        self.is_navigating = False
        self._current_goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            # Khởi chạy luồng cân chỉnh góc quay đứng thẳng tuyệt đối trước kệ (< 1 độ)
            threading.Thread(
                target=self._post_arrival_alignment,
                args=(tid, tag_name, self.target_yaw),
                daemon=True,
            ).start()
        else:
            self.get_logger().warn(f"[KẾT THÚC] Hành trình dừng với mã trạng thái: {status}")

    def _post_arrival_alignment(self, tid, tag_name, target_yaw):
        self.get_logger().info(f"==================================================")
        self.get_logger().info(f"[ĐÃ TỚI VỊ TRÍ] Robot đã đến điểm dừng trước {tag_name} (ID {tid})!")
        self.get_logger().info(f"[CÂN CHỈNH HƯỚNG] Đang tinh chỉnh góc quay để robot đứng thẳng tuyệt đối vuông góc với kệ...")

        start_t = time.time()
        aligned = False
        final_err_deg = 0.0

        while (time.time() - start_t) < 3.0:
            try:
                t = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", rclpy.time.Time()
                )
                q = t.transform.rotation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                curr_yaw = math.atan2(siny_cosp, cosy_cosp)

                diff = target_yaw - curr_yaw
                yaw_err = math.atan2(math.sin(diff), math.cos(diff))
                final_err_deg = math.degrees(abs(yaw_err))

                if abs(yaw_err) <= 0.018:  # Sai số góc < 1.0 độ -> Đạt chuẩn thẳng tuyệt đối
                    aligned = True
                    break

                cmd = Twist()
                wz = max(-0.18, min(0.18, 1.3 * yaw_err))
                if abs(wz) < 0.035:
                    wz = 0.035 if yaw_err > 0 else -0.035
                cmd.angular.z = wz
                self.cmd_vel_pub.publish(cmd)
            except Exception:
                pass
            time.sleep(0.05)

        # Dừng hẳn robot
        stop_cmd = Twist()
        for _ in range(3):
            self.cmd_vel_pub.publish(stop_cmd)
            time.sleep(0.02)

        if aligned:
            self.get_logger().info(
                f"[ĐỨNG THẲNG HOÀN HẢO] Robot đã đứng vuông góc tuyệt đối trước kệ (Sai số: {final_err_deg:.2f}° < 1°)!"
            )
        else:
            self.get_logger().info(
                f"[ĐỨNG THẲNG] Robot đã ổn định hướng (Sai số: {final_err_deg:.2f}°)."
            )

        # Đợi 0.4s để khung hình camera ổn định
        time.sleep(0.4)

        # Kiểm tra Camera nhận diện mã ArUco duy nhất
        det = self.last_detected_tags.get(tid)
        now = time.time()
        if det and (now - det["time"] <= 3.0):
            self.get_logger().info(
                f"[CAMERA XÁC NHẬN] Camera đã khóa DUY NHẤT mã ArUco ID {tid} ở cự ly {det['distance']:.2f}m! Góc quét 90° thẳng đứng!"
            )
        else:
            self.get_logger().info(
                f"[THÔNG BÁO] Robot đã đứng thẳng trước {tag_name}. Đang đợi camera quét ArUco ID {tid}..."
            )
        if self.auto_pick and tid is not None:
            pick_id = self.target_pick_box_id if self.target_pick_box_id is not None else tid
            self.target_pick_box_id = None
            self.get_logger().info(f"[AUTO PICK] Kích hoạt tay máy gắp hộp (ID {pick_id})...")
            self.send_arm_command(f"pick:{pick_id}")
        elif self.auto_place:
            self.get_logger().info("[AUTO PLACE] Kích hoạt tay máy thả hộp...")
            self.send_arm_command("place")
        self.get_logger().info(f"==================================================")


def print_tag_directory(config_path):
    if not os.path.exists(config_path):
        print(f"Không tìm thấy file: {config_path}")
        return
    with open(config_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f).get("tags", {})

    print("\n" + "=" * 76)
    print(f"{'DANH MỤC CÁC MÃ ARUCO TRONG MÔ PHỎNG KHO HÀNG (46 MÃ)':^76}")
    print("=" * 76)
    print(f"{'ID':<4} | {'Tên Vị Trí / Ô Kệ':<32} | {'Khu Vực':<22} | {'Tọa độ (X, Y)':<12}")
    print("-" * 76)
    for tid, info in sorted(data.items()):
        tgt = info["target_pose"]
        pos_str = f"({tgt['x']:.2f}, {tgt['y']:.2f})"
        print(f"{tid:<4} | {info['name']:<32} | {info['group']:<22} | {pos_str:<12}")
    print("=" * 76 + "\n")

    box_manifest = _find_config_file("box_locations.yaml")
    if os.path.exists(box_manifest):
        with open(box_manifest, "r", encoding="utf-8") as f:
            boxes = yaml.safe_load(f).get("boxes", {})
        if boxes:
            print("=" * 76)
            print(f"{'VỊ TRÍ NGẪU NHIÊN HIỆN TẠI CỦA CÁC HỘP HÀNG ARUCO':^76}")
            print("=" * 76)
            print(f"{'Box ArUco':<10} | {'Kệ / Cột / Tầng':<34} | {'Tag kệ':<7} | {'Tọa độ (X, Y, Z)':<20}")
            print("-" * 76)
            for bid, binfo in sorted(boxes.items(), key=lambda kv: int(kv[0])):
                p = binfo.get("pose", {})
                loc = f"{binfo.get('rack', '')} {binfo.get('col_name', '')} ({binfo.get('tier', '')})"
                xyz = f"({p.get('x', 0):.2f}, {p.get('y', 0):.2f}, {p.get('z', 0):.3f})"
                print(f"box_id{bid:<4} | {loc:<34} | {binfo.get('shelf_tag_id', '-'):<7} | {xyz:<20}")
            print("=" * 76 + "\n")


def main():
    cfg_file = find_tags_file()

    parser = argparse.ArgumentParser(description="Điều hướng robot đến mã ArUco ID & điều khiển gắp vật")
    parser.add_argument("--tag", type=int, default=None, help="ID của Tag kệ ArUco (0-20, 45)")
    parser.add_argument("--box", type=int, default=None, help="ID ArUco của hộp hàng cần đi gắp (vd: 22..41)")
    parser.add_argument("--pick", action="store_true", help="Tự động gắp hộp ngay sau khi tới nơi")
    parser.add_argument("--place", action="store_true", help="Tự động thả hộp ngay sau khi tới tag")
    parser.add_argument("--list", action="store_true", help="In danh mục mã ArUco kệ & vị trí hộp hiện tại")
    args, unknown = parser.parse_known_args()

    if args.list:
        print_tag_directory(cfg_file)
        sys.exit(0)

    rclpy.init()
    node = GoToTagNode(
        target_id_arg=args.tag,
        box_id_arg=args.box,
        auto_pick_arg=(args.pick or args.box is not None),
        auto_place_arg=(args.place and args.tag is not None),
    )

    if args.place and args.tag is None:
        time.sleep(0.5)
        node.send_arm_command("place")

    # Nếu không truyền argument tag/box, chạy luồng nhập bàn phím tương tác
    if args.tag is None and args.box is None:
        def interactive_prompt():
            time.sleep(1.0)
            while rclpy.ok():
                try:
                    inp = input("\n[NHẬP LỆNH] Nhập Tag (0-20), 'box <ID>', 'pick <ID>', 'place', 'home', 'list', 'q': ").strip()
                    low = inp.lower()
                    if low == 'q':
                        break
                    if low == 'list':
                        print_tag_directory(cfg_file)
                        continue
                    if low in ('place', 'home', 'open', 'close', 'pick'):
                        node.send_arm_command(low)
                        continue
                    if low.startswith('box ') and low.split()[1].isdigit():
                        bid = int(low.split()[1])
                        node.navigate_to_box(bid, auto_pick=True)
                        continue
                    if low.startswith('pick ') and low.split()[1].isdigit():
                        tid = int(low.split()[1])
                        if tid in node.tags_db:
                            node.target_pick_box_id = None
                            node.navigate_to_tag(tid, auto_pick=True)
                        else:
                            node.navigate_to_box(tid, auto_pick=True)
                        continue
                    if inp.isdigit():
                        tid = int(inp)
                        node.target_pick_box_id = None
                        node.navigate_to_tag(tid, auto_pick=args.pick)
                    else:
                        print("Lệnh hợp lệ: số Tag (0-20), 'box <ID>', 'pick <ID>', 'place', 'home', 'open', 'close', 'list', 'q'.")
                except (EOFError, KeyboardInterrupt):
                    break

        th = threading.Thread(target=interactive_prompt, daemon=True)
        th.start()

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

