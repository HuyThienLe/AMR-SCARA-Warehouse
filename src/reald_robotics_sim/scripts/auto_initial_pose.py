#!/usr/bin/env python3
"""auto_initial_pose.py – Tự động phát vị trí khởi tạo trạm sạc HOME cho AMCL."""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros


class AutoInitialPose(Node):
    def __init__(self):
        super().__init__("auto_initial_pose")
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        qos_vol = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.cb_amcl, qos_vol
        )
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 0.0)
        self.declare_parameter("yaw", 0.0)

        self.count = 0
        self.converged = False
        self.timer = self.create_timer(0.35, self.publish_pose)
        self.get_logger().info("AutoInitialPose node khởi động (chờ TF odom -> base_footprint).")

    def cb_amcl(self, msg: PoseWithCovarianceStamped):
        tx = float(self.get_parameter("x").value)
        ty = float(self.get_parameter("y").value)
        tyaw = float(self.get_parameter("yaw").value)
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        pyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        yaw_err = abs(math.atan2(math.sin(tyaw - pyaw), math.cos(tyaw - pyaw)))
        cov = msg.pose.covariance
        if math.hypot(px - tx, py - ty) < 0.18 and yaw_err < 0.10 and (cov[0] + cov[7]) < 0.05:
            if not self.converged and self.count >= 2:
                self.converged = True
                self.timer.cancel()
                self.get_logger().info(
                    f"AMCL đã khóa đúng vị trí & hướng đầu tại HOME ({px:.2f}, {py:.2f}, yaw={math.degrees(pyaw):.1f}°)."
                )

    def publish_pose(self):
        if not self.tf_buffer.can_transform("odom", "base_footprint", rclpy.time.Time()):
            return

        x = float(self.get_parameter("x").value)
        y = float(self.get_parameter("y").value)
        yaw = float(self.get_parameter("yaw").value)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        # Dùng stamp=0 để AMCL tra TF mới nhất, không bị lỗi ngoại suy tương lai
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        cov = [0.0] * 36
        cov[0] = 0.04 * 0.04
        cov[7] = 0.04 * 0.04
        cov[35] = 0.03 * 0.03
        msg.pose.covariance = cov

        self.pub.publish(msg)
        self.count += 1
        self.get_logger().info(f"Đã phát initial pose ({self.count}): x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

        if self.count >= 12:
            self.timer.cancel()
            self.get_logger().info("Hoàn tất phát initial pose cho AMCL.")


def main(args=None):
    rclpy.init(args=args)
    node = AutoInitialPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main()
