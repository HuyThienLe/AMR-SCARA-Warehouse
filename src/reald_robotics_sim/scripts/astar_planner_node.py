#!/usr/bin/env python3
"""astar_planner_node.py – Node ROS 2 thực thi thuật toán tìm đường A* độc lập.

Chức năng:
1. Nhận bản đồ nhà kho từ topic `/map` (OccupancyGrid).
2. Lắng nghe vị trí đích từ topic `/goal_pose` (2D Goal Pose trong RViz2).
3. Tự động lấy vị trí hiện tại của Robot qua TF (map -> base_footprint).
4. Thực thi thuật toán tìm đường A* (A-Star).
5. Xuất bản đường đi tối ưu lên topic `/astar_path` (nav_msgs/Path) để hiển thị trực quan trong RViz2.
6. Cung cấp ROS 2 Service `/plan_astar` (nav_msgs/srv/GetPlan) cho các node khác gọi tìm đường.
"""

import os
import sys
import time
from typing import Optional, List, Tuple

# Đảm bảo import được astar.py từ cùng thư mục script
script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
import tf2_ros
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from nav_msgs.srv import GetPlan

from astar import AStarPlanner


class AStarPlannerNode(Node):
    def __init__(self):
        super().__init__("astar_planner_node")

        # Khai báo tham số (use_sim_time đã được Node của ROS 2 Humble tự khai báo)
        self.declare_parameter("obstacle_threshold", 50)
        self.threshold = self.get_parameter("obstacle_threshold").value

        # Biến bản đồ & thuật toán
        self.planner: Optional[AStarPlanner] = None
        self.map_received = False
        self.current_map: Optional[OccupancyGrid] = None

        # TF Buffer để đọc vị trí robot hiện tại
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscribers
        self.sub_map = self.create_subscription(
            OccupancyGrid, "/map", self.map_callback, 10
        )
        self.sub_goal = self.create_subscription(
            PoseStamped, "/goal_pose", self.goal_callback, 10
        )

        # Publisher đường đi A*
        self.pub_path = self.create_publisher(Path, "/astar_path", 10)

        # Service GetPlan
        self.srv_plan = self.create_service(
            GetPlan, "/plan_astar", self.handle_get_plan
        )

        self.get_logger().info("A* (A-Star) Planner Node đã khởi động thành công.")
        self.get_logger().info("Lắng nghe /goal_pose và xuất bản đường đi lên /astar_path.")

    def map_callback(self, msg: OccupancyGrid):
        """Nhận và khởi tạo bản đồ cho thuật toán A* (phồng gọn 0.20m sát thân xe để đi lọt khe hẹp)."""
        self.current_map = msg
        res = float(msg.info.resolution) if msg.info.resolution > 0.0 else 0.03
        self.planner = AStarPlanner(
            map_data=msg.data,
            width=msg.info.width,
            height=msg.info.height,
            resolution=res,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            obstacle_threshold=self.threshold,
            inflation_radius_cells=max(1, int(round(0.20 / max(res, 0.01)))),
        )
        if not self.map_received:
            self.get_logger().info(
                f"Đã nạp bản đồ kho: {msg.info.width}x{msg.info.height} ô, "
                f"độ phân giải {msg.info.resolution}m/ô."
            )
            self.map_received = True

    def get_robot_pose(self):
        """Lấy vị trí hiện tại của Robot từ TF (map -> base_footprint)."""
        try:
            trans = self.tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=0.5)
            )
            return (trans.transform.translation.x, trans.transform.translation.y)
        except Exception:
            return None

    def goal_callback(self, goal_msg: PoseStamped):
        """Khi nhận được đích từ RViz2 (2D Goal Pose), tự động tính toán đường đi A*."""
        if not self.planner:
            self.get_logger().warn("Chưa nhận được bản đồ /map, không thể lập lộ trình A*!")
            return

        robot_pos = self.get_robot_pose()
        if not robot_pos:
            self.get_logger().warn("Chưa có TF từ map -> base_footprint, lấy mặc định vị trí HOME (0.00, 0.00)")
            robot_pos = (0.0, 0.0)

        start_x, start_y = robot_pos
        goal_x = goal_msg.pose.position.x
        goal_y = goal_msg.pose.position.y

        self.get_logger().info(
            f"[A* Planner] Bắt đầu tìm đường: Start=({start_x:.2f}, {start_y:.2f}) -> Goal=({goal_x:.2f}, {goal_y:.2f})"
        )

        t0 = time.time()
        path_coords = self.planner.plan((start_x, start_y), (goal_x, goal_y))
        elapsed = (time.time() - t0) * 1000.0

        if path_coords:
            self.get_logger().info(
                f"[A* Planner] Tìm thấy đường đi thành công! Độ dài: {len(path_coords)} điểm, Thời gian tính: {elapsed:.2f}ms"
            )
            self.publish_path(path_coords, goal_msg.header.frame_id or "map")
        else:
            self.get_logger().error(f"[A* Planner] Không tìm thấy đường đi khả thi tới mục tiêu ({goal_x:.2f}, {goal_y:.2f})!")

    def handle_get_plan(self, request: GetPlan.Request, response: GetPlan.Response):
        """Xử lý yêu cầu Service /plan_astar."""
        if not self.planner:
            self.get_logger().warn("Bản đồ chưa sẵn sàng cho service /plan_astar.")
            return response

        start_x = request.start.pose.position.x
        start_y = request.start.pose.position.y
        goal_x = request.goal.pose.position.x
        goal_y = request.goal.pose.position.y

        path_coords = self.planner.plan((start_x, start_y), (goal_x, goal_y))
        if path_coords:
            response.plan = self.build_path_msg(path_coords, request.start.header.frame_id or "map")
        return response

    def build_path_msg(self, coords, frame_id="map") -> Path:
        path_msg = Path()
        path_msg.header.frame_id = frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for (x, y) in coords:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = path_msg.header.stamp
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        return path_msg

    def publish_path(self, coords, frame_id="map"):
        path_msg = self.build_path_msg(coords, frame_id)
        self.pub_path.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
