#!/usr/bin/env python3
"""camera_streamer.py – Node đọc Camera 2D USB trên Robot và phát lên ROS 2 (/dock_camera/image_raw)."""

import glob
import os
import threading
import time

os.environ["OPENCV_LOG_LEVEL"] = "FATAL"

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage, CameraInfo

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None


def _autodetect_usb_camera() -> int:
    """Tự động tìm Camera 2D USB gắn ngoài qua sysfs/udev mà KHÔNG mở thử thiết bị (tránh treo chip Jieli UVC)."""
    # 1. Ưu tiên kiểm tra theo /dev/v4l/by-id/*-video-index0 (bỏ qua webcam tích hợp của laptop)
    by_id_paths = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    for p in by_id_paths:
        name_low = os.path.basename(p).lower()
        if "azurewave" not in name_low and "integrated" not in name_low:
            real_dev = os.path.realpath(p)
            if real_dev.startswith("/dev/video"):
                try:
                    return int(real_dev.replace("/dev/video", ""))
                except ValueError:
                    pass

    # 2. Quét /sys/class/video4linux/video* tìm camera USB ngoài (chỉ lấy node đầu của thiết bị)
    v4l_dirs = sorted(glob.glob("/sys/class/video4linux/video*"))
    seen_phys = set()
    fallback_idx = None
    for d in v4l_dirs:
        base = os.path.basename(d)
        try:
            idx = int(base.replace("video", ""))
        except ValueError:
            continue
        phys_dev = os.path.realpath(os.path.join(d, "device"))
        if phys_dev in seen_phys:
            continue
        seen_phys.add(phys_dev)

        name_file = os.path.join(d, "name")
        card_name = ""
        if os.path.exists(name_file):
            try:
                with open(name_file, "r", encoding="utf-8", errors="ignore") as f:
                    card_name = f.read().strip().lower()
            except Exception:
                pass
        if "iriun" in card_name or "loopback" in card_name or "bcm2835" in card_name or "unicam" in card_name:
            continue
        if "azurewave" not in card_name and "uvc webcam" not in card_name:
            return idx
        if fallback_idx is None:
            fallback_idx = idx

    return fallback_idx if fallback_idx is not None else 0


class CameraStreamer(Node):
    def __init__(self):
        super().__init__("camera_streamer")

        self.declare_parameter("device_id", "auto")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 10)
        self.declare_parameter("publish_compressed", True)
        self.declare_parameter("publish_raw", False)
        self.declare_parameter("jpeg_quality", 75)

        self.req_device_id = str(self.get_parameter("device_id").value).strip()
        image_topic = self.get_parameter("image_topic").value
        info_topic = self.get_parameter("camera_info_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.target_w = int(self.get_parameter("width").value)
        self.target_h = int(self.get_parameter("height").value)
        self.fps = int(self.get_parameter("fps").value)
        self.publish_compressed = bool(self.get_parameter("publish_compressed").value)
        self.publish_raw = bool(self.get_parameter("publish_raw").value)
        self.jpeg_quality = max(30, min(95, int(self.get_parameter("jpeg_quality").value)))

        qos_img = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.bridge = CvBridge() if (self.publish_raw and CvBridge is not None) else None
        if self.publish_raw and self.bridge is None:
            self.get_logger().warn("Thiếu cv_bridge -> chỉ phát ảnh nén JPEG (/compressed).")
            self.publish_raw = False
            self.publish_compressed = True

        self.image_pub = self.create_publisher(Image, image_topic, qos_img) if self.publish_raw else None
        self.comp_topic = image_topic.rstrip("/") + "/compressed"
        self.comp_pub = self.create_publisher(CompressedImage, self.comp_topic, qos_img) if self.publish_compressed else None
        self.info_pub = self.create_publisher(CameraInfo, info_topic, qos_img)

        self.cap = None
        self.active_dev = None
        self._last_open_attempt = 0.0
        self._fail_count = 0
        self._latest_frame = None
        self._frame_lock = threading.Lock()
        self._running = True
        self._open_camera()

        self._capture_thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._capture_thread.start()

        timer_period = 1.0 / max(1, self.fps)
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def _open_camera(self):
        now = time.monotonic()
        if now - self._last_open_attempt < 3.0:
            return
        self._last_open_attempt = now

        if self.req_device_id.lower() in ("auto", ""):
            dev_idx = _autodetect_usb_camera()
        else:
            try:
                dev_idx = int(self.req_device_id)
            except ValueError:
                dev_idx = self.req_device_id

        if isinstance(dev_idx, int) and not os.path.exists(f"/dev/video{dev_idx}"):
            return

        cap = cv2.VideoCapture(dev_idx, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(dev_idx)

        if cap.isOpened():
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.target_w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.target_h)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            self.cap = cap
            self.active_dev = dev_idx
            self._fail_count = 0
            self.get_logger().info(
                f"Đã kết nối Camera 2D tại /dev/video{dev_idx} ({self.target_w}x{self.target_h} @ {self.fps}fps) -> {self.get_parameter('image_topic').value}"
            )

    def _capture_loop(self):
        """Luồng grab() liên tục xả bộ đệm V4L2 siêu nhẹ, chỉ retrieve()/giải mã đúng theo FPS mục tiêu."""
        min_decode_dt = 0.85 / max(1, self.fps)
        last_decode = 0.0
        while self._running:
            if self.cap is None or not self.cap.isOpened():
                self._open_camera()
                time.sleep(0.5)
                continue

            if not self.cap.grab():
                self._fail_count += 1
                if self._fail_count >= 15:
                    self.get_logger().warn(f"Mất tín hiệu khung hình từ /dev/video{self.active_dev}, đang kết nối lại...")
                    try:
                        self.cap.release()
                    except Exception:
                        pass
                    self.cap = None
                    self._fail_count = 0
                time.sleep(0.05)
                continue

            self._fail_count = 0
            now = time.monotonic()
            if now - last_decode < min_decode_dt:
                time.sleep(0.005)
                continue

            ret, frame = self.cap.retrieve()
            if not ret or frame is None:
                continue
            last_decode = now

            if self.target_w > 0 and self.target_h > 0:
                if frame.shape[1] != self.target_w or frame.shape[0] != self.target_h:
                    frame = cv2.resize(frame, (self.target_w, self.target_h), interpolation=cv2.INTER_NEAREST)

            with self._frame_lock:
                self._latest_frame = frame

    def timer_callback(self):
        with self._frame_lock:
            if self._latest_frame is None:
                return
            frame = self._latest_frame
            self._latest_frame = None

        stamp = self.get_clock().now().to_msg()

        if self.comp_pub is not None:
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                cmsg = CompressedImage()
                cmsg.header.stamp = stamp
                cmsg.header.frame_id = self.frame_id
                cmsg.format = "jpeg"
                cmsg.data = buf.tobytes()
                self.comp_pub.publish(cmsg)

        if self.image_pub is not None and self.bridge is not None:
            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = self.frame_id
            self.image_pub.publish(img_msg)

        info_msg = CameraInfo()
        info_msg.header.stamp = stamp
        info_msg.header.frame_id = self.frame_id
        h, w = frame.shape[:2]
        info_msg.height = h
        info_msg.width = w
        fx = fy = w / (2.0 * 0.577)
        cx, cy = w / 2.0, h / 2.0
        info_msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info_msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info_msg)

    def destroy_node(self):
        self._running = False
        if self.cap is not None and self.cap.isOpened():
            try:
                self.cap.release()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraStreamer()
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
