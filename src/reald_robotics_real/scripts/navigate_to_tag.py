#!/usr/bin/env python3
"""navigate_to_tag.py – Điều hướng Robot tự hành đến vị trí mã ArUco theo ID chỉ định.

Chức năng:
1. Tra cứu tọa độ điểm tiếp cận (staging pose) và góc quay hướng mặt camera của từng mã ArUco (ID 0 - 45).
2. Gửi mục tiêu điều hướng tới Nav2 qua Action `navigate_to_pose` (sử dụng A* Planner + MPC Controller).
3. Lắng nghe phản hồi từ camera qua topic `/vision/detected_tags` để xác thực nhận diện tag tại đích.
4. Hỗ trợ 3 cách kích hoạt:
   - Cách 1 (Tham số ROS 2): ros2 run reald_robotics navigate_to_tag.py --ros-args -p tag_id:=42
   - Cách 2 (Topic ROS 2): ros2 topic pub /goto_tag std_msgs/Int32 "{data: 42}" --once
   - Cách 3 (Giao diện dòng lệnh tương tác): Chạy trực tiếp và nhập ID trên bàn phím.
"""

import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Int32, String


# ── TỪ ĐIỂN TỌA ĐỘ VÀ GÓC TIẾP CẬN CỦA TỪNG MÃ ARUCO TRONG NHÀ KHO ────────────
# Tọa độ staging (x, y) là vị trí robot dừng cách tag khoảng 0.5m - 0.6m.
# Yaw là hướng quay của robot để camera trước mặt nhìn thẳng vào mã ArUco.
TAG_DATABASE = {
    # ── KỆ NHẬP HÀNG (KE_IN) - ID 0 đến 8 ──
    0: {"name": "Kệ Nhập - Tầng 1 Cột 1", "x": -2.24, "y": -1.20, "yaw": -1.5708},
    1: {"name": "Kệ Nhập - Tầng 1 Cột 2", "x": -2.00, "y": -1.20, "yaw": -1.5708},
    2: {"name": "Kệ Nhập - Tầng 1 Cột 3", "x": -1.76, "y": -1.20, "yaw": -1.5708},
    3: {"name": "Kệ Nhập - Tầng 2 Cột 1", "x": -2.24, "y": -1.20, "yaw": -1.5708},
    4: {"name": "Kệ Nhập - Tầng 2 Cột 2", "x": -2.00, "y": -1.20, "yaw": -1.5708},
    5: {"name": "Kệ Nhập - Tầng 2 Cột 3", "x": -1.76, "y": -1.20, "yaw": -1.5708},
    6: {"name": "Kệ Nhập - Tầng 3 Cột 1", "x": -2.24, "y": -1.20, "yaw": -1.5708},
    7: {"name": "Kệ Nhập - Tầng 3 Cột 2", "x": -2.00, "y": -1.20, "yaw": -1.5708},
    8: {"name": "Kệ Nhập - Tầng 3 Cột 3", "x": -1.76, "y": -1.20, "yaw": -1.5708},

    # ── KỆ HÀNG 1 (KE_1) - ID 9 đến 17 ──
    9: {"name": "Kệ 1 - Tầng 1 Cột 1", "x": 2.04, "y": 1.20, "yaw": 1.5708},
    10: {"name": "Kệ 1 - Tầng 1 Cột 2", "x": 1.80, "y": 1.20, "yaw": 1.5708},
    11: {"name": "Kệ 1 - Tầng 1 Cột 3", "x": 1.56, "y": 1.20, "yaw": 1.5708},
    12: {"name": "Kệ 1 - Tầng 2 Cột 1", "x": 2.04, "y": 1.20, "yaw": 1.5708},
    13: {"name": "Kệ 1 - Tầng 2 Cột 2", "x": 1.80, "y": 1.20, "yaw": 1.5708},
    14: {"name": "Kệ 1 - Tầng 2 Cột 3", "x": 1.56, "y": 1.20, "yaw": 1.5708},
    15: {"name": "Kệ 1 - Tầng 3 Cột 1", "x": 2.04, "y": 1.20, "yaw": 1.5708},
    16: {"name": "Kệ 1 - Tầng 3 Cột 2", "x": 1.80, "y": 1.20, "yaw": 1.5708},
    17: {"name": "Kệ 1 - Tầng 3 Cột 3", "x": 1.56, "y": 1.20, "yaw": 1.5708},

    # ── KỆ HÀNG 2 (KE_2) - ID 18 đến 26 ──
    18: {"name": "Kệ 2 - Tầng 1 Cột 1", "x": 2.15, "y": -0.24, "yaw": 0.0},
    19: {"name": "Kệ 2 - Tầng 1 Cột 2", "x": 2.15, "y": 0.00, "yaw": 0.0},
    20: {"name": "Kệ 2 - Tầng 1 Cột 3", "x": 2.15, "y": 0.24, "yaw": 0.0},
    21: {"name": "Kệ 2 - Tầng 2 Cột 1", "x": 2.15, "y": -0.24, "yaw": 0.0},
    22: {"name": "Kệ 2 - Tầng 2 Cột 2", "x": 2.15, "y": 0.00, "yaw": 0.0},
    23: {"name": "Kệ 2 - Tầng 2 Cột 3", "x": 2.15, "y": 0.24, "yaw": 0.0},
    24: {"name": "Kệ 2 - Tầng 3 Cột 1", "x": 2.15, "y": -0.24, "yaw": 0.0},
    25: {"name": "Kệ 2 - Tầng 3 Cột 2", "x": 2.15, "y": 0.00, "yaw": 0.0},
    26: {"name": "Kệ 2 - Tầng 3 Cột 3", "x": 2.15, "y": 0.24, "yaw": 0.0},

    # ── KỆ HÀNG 3 (KE_3) - ID 27 đến 35 ──
    27: {"name": "Kệ 3 - Tầng 1 Cột 1", "x": 1.56, "y": -1.20, "yaw": -1.5708},
    28: {"name": "Kệ 3 - Tầng 1 Cột 2", "x": 1.80, "y": -1.20, "yaw": -1.5708},
    29: {"name": "Kệ 3 - Tầng 1 Cột 3", "x": 2.04, "y": -1.20, "yaw": -1.5708},
    30: {"name": "Kệ 3 - Tầng 2 Cột 1", "x": 1.56, "y": -1.20, "yaw": -1.5708},
    31: {"name": "Kệ 3 - Tầng 2 Cột 2", "x": 1.80, "y": -1.20, "yaw": -1.5708},
    32: {"name": "Kệ 3 - Tầng 2 Cột 3", "x": 2.04, "y": -1.20, "yaw": -1.5708},
    33: {"name": "Kệ 3 - Tầng 3 Cột 1", "x": 1.56, "y": -1.20, "yaw": -1.5708},
    34: {"name": "Kệ 3 - Tầng 3 Cột 2", "x": 1.80, "y": -1.20, "yaw": -1.5708},
    35: {"name": "Kệ 3 - Tầng 3 Cột 3", "x": 2.04, "y": -1.20, "yaw": -1.5708},

    # ── KỆ XUẤT HÀNG 1 (KE_OUT_1) - ID 36 đến 38 ──
    36: {"name": "Kệ Xuất 1 - Cột 1", "x": -2.95, "y": 0.20, "yaw": 3.1416},
    37: {"name": "Kệ Xuất 1 - Cột 2", "x": -2.95, "y": 0.00, "yaw": 3.1416},
    38: {"name": "Kệ Xuất 1 - Cột 3", "x": -2.95, "y": -0.20, "yaw": 3.1416},

    # ── KỆ XUẤT HÀNG 2 (KE_OUT_2) - ID 39 đến 41 ──
    39: {"name": "Kệ Xuất 2 - Cột 1", "x": -1.10, "y": 1.20, "yaw": 1.5708},
    40: {"name": "Kệ Xuất 2 - Cột 2", "x": -1.30, "y": 1.20, "yaw": 1.5708},
    41: {"name": "Kệ Xuất 2 - Cột 3", "x": -1.50, "y": 1.20, "yaw": 1.5708},

    # ── KỆ XUẤT HÀNG 3 (KE_OUT_3) - ID 42 đến 44 ──
    42: {"name": "Kệ Xuất 3 - Cột 1", "x": 0.20, "y": 1.20, "yaw": 1.5708},
    43: {"name": "Kệ Xuất 3 - Cột 2", "x": 0.00, "y": 1.20, "yaw": 1.5708},
    44: {"name": "Kệ Xuất 3 - Cột 3", "x": -0.20, "y": 1.20, "yaw": 1.5708},

    # ── TRẠM SẠC / HOME - ID 45 ──
    45: {"name": "Trạm Sạc Home", "x": -2.70, "y": 1.35, "yaw": 1.5708},
}


def yaw_to_quaternion(yaw: float):
    """Chuyển đổi góc yaw (rad) sang quaternion (z, w)."""
    half = yaw * 0.5
    return math.sin(half), math.cos(half)


class NavigateToTagNode(Node):
    def __init__(self):
        super().__init__(
            "navigate_to_tag_node",
            parameter_overrides=[
                rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)
            ]
        )

        self.declare_parameter("tag_id", -1)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # Đăng ký nhận lệnh từ topic
        self.tag_sub = self.create_subscription(
            Int32, "/goto_tag", self.goto_tag_topic_cb, 10
        )
        self.tag_str_sub = self.create_subscription(
            String, "/goto_tag_name", self.goto_tag_name_cb, 10
        )

        # Đăng ký nhận kết quả nhận diện camera từ aruco_detector_node
        self.vision_sub = self.create_subscription(
            String, "/vision/detected_tags", self.vision_cb, 10
        )

        self.detected_tags = {}
        self.is_navigating = False
        self._current_goal_handle = None
        self._current_tag_id = None

        self.get_logger().info("=== Node Điều Hướng Theo Mã ArUco Sẵn Sàng ===")
        self.get_logger().info("Lắng nghe lệnh trên topic /goto_tag (std_msgs/Int32)")

        # Kiểm tra nếu có tham số truyền lúc khởi chạy
        initial_tag = self.get_parameter("tag_id").value
        if initial_tag >= 0:
            threading.Thread(
                target=self._start_after_init, args=(initial_tag,), daemon=True
            ).start()

    def _start_after_init(self, tag_id: int):
        time.sleep(1.0)
        self.navigate_to_tag_id(tag_id)

    def vision_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            # data là list [{"id": 42, "distance_m": 0.5, ...}]
            for item in data:
                self.detected_tags[item["id"]] = item
        except Exception:
            pass

    def goto_tag_topic_cb(self, msg: Int32):
        self.get_logger().info(f"Nhận lệnh qua topic /goto_tag: ID {msg.data}")
        self.navigate_to_tag_id(msg.data)

    def goto_tag_name_cb(self, msg: String):
        text = msg.data.strip()
        try:
            tid = int(text)
            self.navigate_to_tag_id(tid)
        except ValueError:
            self.get_logger().error(f"Dữ liệu không hợp lệ: '{text}'. Vui lòng gửi số nguyên ID.")

    def navigate_to_tag_id(self, tag_id: int):
        if tag_id not in TAG_DATABASE:
            self.get_logger().error(
                f"[LỖI] Mã ArUco ID {tag_id} không tồn tại trong từ điển kho! (Dải ID hợp lệ: 0 - 45)"
            )
            return False

        if self.is_navigating:
            self.get_logger().warn(f"Đang di chuyển, hủy lộ trình cũ để chuyển sang Tag ID {tag_id}...")
            self.cancel_current_goal()

        tag_info = TAG_DATABASE[tag_id]
        self._current_tag_id = tag_id
        x = tag_info["x"]
        y = tag_info["y"]
        yaw = tag_info["yaw"]
        name = tag_info["name"]

        self.get_logger().info(
            f"\n-------------------------------------------------------------\n"
            f">>> BẮT ĐẦU ĐIỀU HƯỚNG ĐẾN ARUCO ID {tag_id} ({name})\n"
            f"    Tọa độ điểm đón: x = {x:.2f} m, y = {y:.2f} m, yaw = {yaw:.2f} rad\n"
            f"-------------------------------------------------------------"
        )

        threading.Thread(
            target=self._send_nav_goal, args=(tag_id, x, y, yaw), daemon=True
        ).start()
        return True

    def _send_nav_goal(self, tag_id: int, x: float, y: float, yaw: float):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("[LỖI] Không kết nối được Nav2 Action Server ('navigate_to_pose')!")
            return

        self.is_navigating = True

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        qz, qw = yaw_to_quaternion(yaw)
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self.get_logger().info(f"[Nav2] Đã gửi mục tiêu đến Nav2. Robot bắt đầu lăn bánh...")
        send_goal_future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self._nav_feedback_cb
        )

        rclpy.spin_until_future_complete(self, send_goal_future, timeout_sec=5.0)
        goal_handle = send_goal_future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"[LỖI] Nav2 từ chối nhận mục tiêu cho Tag ID {tag_id}!")
            self.is_navigating = False
            return

        self._current_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)

        status = res_future.result().status
        self.is_navigating = False
        self._current_goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"[THÀNH CÔNG] Robot đã tới điểm dừng trước ArUco ID {tag_id}!")
            # Xác thực nhận diện camera
            self._verify_vision_tag(tag_id)
        else:
            self.get_logger().warn(f"[CẢNH BÁO] Quá trình điều hướng Nav2 kết thúc với trạng thái: {status}")

    def _nav_feedback_cb(self, feedback_msg):
        # In tiến trình định kỳ
        fb = feedback_msg.feedback
        # In khoảng cách còn lại
        pass

    def _verify_vision_tag(self, tag_id: int):
        self.get_logger().info(f"[CAMERA] Đang kiểm tra luồng camera xác nhận ArUco Tag ID {tag_id}...")
        found = False
        start_t = time.time()
        while time.time() - start_t < 3.0:
            if tag_id in self.detected_tags:
                tag_data = self.detected_tags[tag_id]
                dist = tag_data.get("distance_m", 0.0)
                self.get_logger().info(
                    f"\n=============================================================\n"
                    f"[XÁC THỰC THÀNH CÔNG] Camera đã nhận diện ArUco ID {tag_id}!\n"
                    f" -> Khoảng cách thực tế: {dist:.2f} m\n"
                    f" -> Tọa độ tương đối 3D: x={tag_data.get('x_m')}m, y={tag_data.get('y_m')}m, z={tag_data.get('z_m')}m\n"
                    f"=============================================================\n"
                )
                found = True
                break
            time.sleep(0.2)

        if not found:
            self.get_logger().info(
                f"[THÔNG BÁO] Robot đã đỗ đúng vị trí thiết kế trước Tag {tag_id}.\n"
                f"(Nếu camera chưa nhận diện, hãy kiểm tra chiều cao kệ hoặc độ nghiêng camera)"
            )

    def cancel_current_goal(self):
        if self._current_goal_handle:
            try:
                self._current_goal_handle.cancel_goal_async()
            except Exception:
                pass


def print_tag_menu():
    print("""
================================================================================
           DANH SÁCH MÃ ARUCO TRONG KHO (DẢI ID: 0 - 45)
================================================================================
 [1] Kệ Nhập Hàng (ke_in):
     - ID  0,  1,  2 : Tầng 1 (Cột 1, 2, 3)
     - ID  3,  4,  5 : Tầng 2 (Cột 1, 2, 3)
     - ID  6,  7,  8 : Tầng 3 (Cột 1, 2, 3)

 [2] Kệ Lưu Kho 1 (ke_1):
     - ID  9, 10, 11 : Tầng 1 (Cột 1, 2, 3)
     - ID 12, 13, 14 : Tầng 2 (Cột 1, 2, 3)
     - ID 15, 16, 17 : Tầng 3 (Cột 1, 2, 3)

 [3] Kệ Lưu Kho 2 (ke_2):
     - ID 18, 19, 20 : Tầng 1 (Cột 1, 2, 3)
     - ID 21, 22, 23 : Tầng 2 (Cột 1, 2, 3)
     - ID 24, 25, 26 : Tầng 3 (Cột 1, 2, 3)

 [4] Kệ Lưu Kho 3 (ke_3):
     - ID 27, 28, 29 : Tầng 1 (Cột 1, 2, 3)
     - ID 30, 31, 32 : Tầng 2 (Cột 1, 2, 3)
     - ID 33, 34, 35 : Tầng 3 (Cột 1, 2, 3)

 [5] Kệ Xuất Hàng (ke_out):
     - Kệ Xuất 1: ID 36, 37, 38 (Cột 1, 2, 3)
     - Kệ Xuất 2: ID 39, 40, 41 (Cột 1, 2, 3)
     - Kệ Xuất 3: ID 42, 43, 44 (Cột 1, 2, 3)

 [6] Vị Trí Sạc / Ban Đầu:
     - ID 45: Trạm Sạc Home (Góc Tây Bắc)
================================================================================
""")


def main(args=None):
    rclpy.init(args=args)
    node = NavigateToTagNode()

    # Chạy ROS spin trong background thread để phục vụ Action Client và Subscribers
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # Kiểm tra nếu đã truyền -p tag_id:=X qua dòng lệnh thì chỉ cần đợi
    initial_tag = node.get_parameter("tag_id").value
    if initial_tag >= 0:
        try:
            while rclpy.ok():
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return

    # Nếu không truyền tham số, mở menu CLI tương tác
    print_tag_menu()
    try:
        while rclpy.ok():
            try:
                user_input = input("\n👉 Nhập ArUco ID bạn muốn robot di chuyển đến (0-45, hoặc 'q' để thoát): ")
            except EOFError:
                break

            user_input = user_input.strip()
            if user_input.lower() in ["q", "exit", "quit"]:
                print("Đang thoát...")
                break

            try:
                tag_id = int(user_input)
                node.navigate_to_tag_id(tag_id)
            except ValueError:
                print("⚠️ Vui lòng nhập số nguyên hợp lệ!")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
