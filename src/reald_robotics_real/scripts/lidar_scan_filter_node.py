#!/usr/bin/env python3
"""lidar_scan_filter_node.py – Bộ lọc khử nhiễu & đồng bộ thời gian TF cho RPLidar A1M8.

Chức năng:
1. Cắt bỏ vùng mù thân xe (min_range = 0.16m) và nhiễu xa (max_range = 6.5m).
2. Chặn quét méo khi đang xoay trong lúc SLAM (Anti-Rotation Motion Distortion Gate).
3. Khử nhiễu điểm ma / tia đơn lẻ (Speckle / Flying-Pixel Outlier Filter).
4. Làm mượt Median 3 điểm (3-Point Moving Median) giúp tường thẳng và sắc nét.
5. Đồng bộ timestamp lùi 50ms để TF (odom -> base_footprint -> laser) luôn sẵn sàng trong TF buffer.
"""

import math
import time
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped


class LidarScanFilterNode(Node):
    def __init__(self):
        super().__init__("lidar_scan_filter_node")

        self.declare_parameter("min_range", 0.26)
        self.declare_parameter("max_range", 6.5)
        self.declare_parameter("neighbor_radius", 3)
        self.declare_parameter("neighbor_dist_thresh", 0.22)
        self.declare_parameter("min_neighbors", 1)
        self.declare_parameter("smooth_thresh", 0.08)
        self.declare_parameter("max_angular_vel_for_scan", 0.15)
        self.declare_parameter("rotation_settle_sec", 0.20)
        self.declare_parameter("publish_fallback_scan", False)
        self.declare_parameter("stamp_offset_sec", -0.05)

        self.min_range = float(self.get_parameter("min_range").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.neighbor_radius = int(self.get_parameter("neighbor_radius").value)
        self.neighbor_dist_thresh = float(self.get_parameter("neighbor_dist_thresh").value)
        self.min_neighbors = int(self.get_parameter("min_neighbors").value)
        self.smooth_thresh = float(self.get_parameter("smooth_thresh").value)
        self.max_wz = float(self.get_parameter("max_angular_vel_for_scan").value)
        self.settle_sec = float(self.get_parameter("rotation_settle_sec").value)
        self.publish_fallback = bool(self.get_parameter("publish_fallback_scan").value)
        self.stamp_offset_ns = int(float(self.get_parameter("stamp_offset_sec").value) * 1e9)

        self.start_mono = time.monotonic()
        self.last_rotating_time = 0.0
        self.current_wz = 0.0
        self.last_raw_scan_time = 0.0
        self.received_real_scan = False

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.sub_odom = self.create_subscription(
            Odometry, "/odom", self.odom_callback, qos_sensor
        )
        self.sub = self.create_subscription(
            LaserScan, "/scan_raw", self.scan_callback, qos_sensor
        )
        self.pub = self.create_publisher(LaserScan, "/scan", qos_pub)

        self.sub_initpose_rviz = self.create_subscription(
            PoseWithCovarianceStamped,
            "/initialpose_rviz",
            self.initialpose_rviz_callback,
            10,
        )
        self.pub_initpose = self.create_publisher(
            PoseWithCovarianceStamped,
            "/initialpose",
            10,
        )

        if self.publish_fallback:
            self.fallback_timer = self.create_timer(0.5, self.fallback_scan_callback)

        self.get_logger().info(
            f"LidarScanFilterNode sẵn sàng: min={self.min_range}m, max={self.max_range}m, "
            f"chống méo xoay (|wz|>{self.max_wz} rad/s)."
        )

    def _get_synced_stamp(self, src_stamp=None):
        """Giữ nguyên đồng hồ của cảm biến gốc (/scan_raw trên Pi 4) trừ lùi stamp_offset_sec
        để chạy SLAM từ xa trên Laptop không bao giờ bị lệch đồng hồ giữa Laptop và Pi 4."""
        if src_stamp is not None and (src_stamp.sec > 0 or src_stamp.nanosec > 0):
            total_ns = int(src_stamp.sec) * 1_000_000_000 + int(src_stamp.nanosec) + self.stamp_offset_ns
            if total_ns < 0:
                total_ns = 0
            out_stamp = type(src_stamp)()
            out_stamp.sec = total_ns // 1_000_000_000
            out_stamp.nanosec = total_ns % 1_000_000_000
            return out_stamp
        now = self.get_clock().now()
        if self.stamp_offset_ns < 0:
            synced = now - Duration(nanoseconds=-self.stamp_offset_ns)
        else:
            synced = now
        return synced.to_msg()

    def _publish_empty_scan(self, frame_id="laser"):
        if (time.monotonic() - self.start_mono) < 1.0:
            return
        out = LaserScan()
        out.header.stamp = self._get_synced_stamp()
        out.header.frame_id = frame_id
        out.angle_min = -math.pi
        out.angle_max = math.pi
        out.angle_increment = (2.0 * math.pi) / 360.0
        out.time_increment = 0.0
        out.scan_time = 0.125
        out.range_min = self.min_range
        out.range_max = self.max_range
        out.ranges = [float("inf")] * 360
        out.intensities = [0.0] * 360
        self.pub.publish(out)

    def fallback_scan_callback(self):
        now_mono = time.monotonic()
        if self.publish_fallback and (now_mono - self.last_raw_scan_time) > 2.0:
            self._publish_empty_scan()

    def initialpose_rviz_callback(self, msg: PoseWithCovarianceStamped):
        msg.header.stamp = self._get_synced_stamp()
        if not msg.header.frame_id:
            msg.header.frame_id = "map"
        self.pub_initpose.publish(msg)

    def odom_callback(self, msg: Odometry):
        self.current_wz = msg.twist.twist.angular.z
        if abs(self.current_wz) > self.max_wz:
            self.last_rotating_time = time.monotonic()

    def scan_callback(self, msg: LaserScan):
        now_mono = time.monotonic()
        self.last_raw_scan_time = now_mono
        if not self.received_real_scan:
            self.received_real_scan = True
            self.get_logger().info(
                f"Đã nhận dữ liệu quét thực tế từ RPLidar ({len(msg.ranges)} tia/vòng) -> /scan"
            )

        if (now_mono - self.start_mono) < 0.8:
            return

        if abs(self.current_wz) > self.max_wz or (now_mono - self.last_rotating_time) < self.settle_sec:
            return

        raw = msg.ranges
        n = len(raw)
        if n == 0:
            return

        inf = float("inf")
        min_r = self.min_range
        max_r = self.max_range
        isfinite = math.isfinite

        gated = [
            r if (isfinite(r) and min_r <= r <= max_r) else inf
            for r in raw
        ]

        rad = self.neighbor_radius
        thresh = self.neighbor_dist_thresh
        min_nb = self.min_neighbors
        despeckled = [inf] * n

        for i in range(n):
            ri = gated[i]
            if not isfinite(ri):
                continue
            eff_thresh = thresh if (0.08 * ri) < thresh else (0.08 * ri)
            cnt = 0
            for offset in range(-rad, rad + 1):
                if offset == 0:
                    continue
                rj = gated[(i + offset) % n]
                if isfinite(rj) and abs(ri - rj) <= eff_thresh:
                    cnt += 1
                    if cnt >= min_nb:
                        break
            if cnt >= min_nb:
                despeckled[i] = ri

        sm_thresh = self.smooth_thresh
        smoothed = list(despeckled)
        for i in range(n):
            r0 = despeckled[i]
            if not isfinite(r0):
                continue
            rm = despeckled[(i - 1) % n]
            rp = despeckled[(i + 1) % n]
            if (
                isfinite(rm)
                and isfinite(rp)
                and abs(r0 - rm) <= sm_thresh
                and abs(r0 - rp) <= sm_thresh
            ):
                if rm > r0:
                    rm, r0 = r0, rm
                if r0 > rp:
                    r0 = rp
                if rm > r0:
                    r0 = rm
                smoothed[i] = r0

        out = LaserScan()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp = self._get_synced_stamp(msg.header.stamp)
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = self.min_range
        out.range_max = self.max_range
        out.ranges = smoothed
        out.intensities = msg.intensities

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

