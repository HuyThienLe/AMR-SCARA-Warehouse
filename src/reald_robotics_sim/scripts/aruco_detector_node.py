#!/usr/bin/env python3
"""aruco_detector_node.py – Node nhận diện ArUco KỆ + Kiểm tra ROI có vật (Cách 1: không cần ArUco trên hộp).

Chức năng:
1. Đăng ký nhận luồng ảnh từ Camera (/camera/image_raw).
2. Phát hiện ArUco gắn cố định trên các ô kệ (ID 0..5, 12..17, 45) và giải PnP chính xác
   (x_m, y_m, z_m, yaw_deg) theo đúng kích thước marker thực tế (0.045m).
3. Với mỗi mã ArUco kệ (vd: 0..5), chiếu vùng ROI 3D ngay phía trên & sau mặt tag lên ảnh 2D
   bằng cv2.projectPoints để kiểm tra Ô KỆ CÓ VẬT HAY TRỐNG mà hoàn toàn KHÔNG cần ArUco trên hộp!
4. Phát danh sách kết quả (kèm slot_has_box, roi_score, yaw_deg) lên /vision/detected_tags
   và vẽ khung ROI xanh (CÓ HÀNG) / đỏ (TRỐNG) trực tiếp lên ảnh debug /camera/aruco_debug.
"""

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

import time
from typing import Dict, Optional, Tuple

os.environ["OPENCV_LOG_LEVEL"] = "FATAL"

import cv2
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import String
from cv_bridge import CvBridge


def _load_offsets_config() -> Dict:
    candidates = [
        f"{_WS_ROOT}/src/reald_robotics_sim/config/shelf_pick_offsets.yaml",
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "shelf_pick_offsets.yaml"),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(
            0,
            os.path.join(get_package_share_directory("reald_robotics_sim"), "config", "shelf_pick_offsets.yaml"),
        )
    except Exception:
        pass
    for p in candidates:
        if os.path.isfile(p):
            try:
                with open(p, "r", encoding="utf-8") as f:
                    return yaml.safe_load(f) or {}
            except Exception:
                pass
    return {}


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__("aruco_detector_node")

        self.offsets_cfg = _load_offsets_config()
        default_marker_sz = float(self.offsets_cfg.get("marker_size_m", 0.045))

        # Khai báo các tham số linh hoạt
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("marker_size", default_marker_sz)
        self.declare_parameter("show_gui", False)
        self.declare_parameter("publish_debug", True)
        self.declare_parameter("best_effort", False)

        self.image_topic = self.get_parameter("image_topic").value
        self.info_topic = self.get_parameter("camera_info_topic").value
        self.dict_name = self.get_parameter("dictionary").value
        self.marker_size = float(self.get_parameter("marker_size").value)
        self.show_gui = bool(self.get_parameter("show_gui").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)
        self.best_effort = bool(self.get_parameter("best_effort").value)

        # Bản đồ tag_id -> cấu hình roi_check từ shelf_pick_offsets.yaml
        self.roi_cfg_by_tag: Dict[int, Dict] = {}
        for _, grp in (self.offsets_cfg.get("shelf_groups") or {}).items():
            roi_cfg = grp.get("roi_check") or {}
            for tid in grp.get("tag_ids") or []:
                self.roi_cfg_by_tag[int(tid)] = roi_cfg

        # Cấu hình từ điển ArUco (tương thích cả OpenCV 4.5.x mặc định của Ubuntu 22.04 và OpenCV 4.7+)
        aruco_dict_attr = getattr(cv2.aruco, self.dict_name, cv2.aruco.DICT_4X4_50)
        self.aruco_dict = (
            cv2.aruco.getPredefinedDictionary(aruco_dict_attr)
            if hasattr(cv2.aruco, "getPredefinedDictionary")
            else cv2.aruco.Dictionary_get(aruco_dict_attr)
        )
        self.aruco_params = (
            cv2.aruco.DetectorParameters()
            if hasattr(cv2.aruco, "DetectorParameters")
            else cv2.aruco.DetectorParameters_create()
        )
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        else:
            self.detector = None

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = np.zeros(5, dtype=np.float64)

        qos_sub = QoSProfile(
            reliability=(
                ReliabilityPolicy.BEST_EFFORT if self.best_effort else ReliabilityPolicy.RELIABLE
            ),
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, qos_sub
        )
        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback, 10
        )

        # Publishers
        self.debug_pub = self.create_publisher(Image, "/camera/aruco_debug", 5)
        self.pose_array_pub = self.create_publisher(PoseArray, "/vision/detected_poses", 5)
        self.json_pub = self.create_publisher(String, "/vision/detected_tags", 5)
        self.shelf_slots_pub = self.create_publisher(String, "/vision/shelf_slots", 5)

        self._last_log_time = 0.0
        self._last_proc_time = 0.0

        self.get_logger().info("=== Khởi chạy ArUco Detector Node (Cách 1: ArUco Kệ + ROI Kiểm Tra Vật) ===")
        self.get_logger().info(f" -> Lắng nghe Image topic : {self.image_topic}")
        self.get_logger().info(f" -> Từ điển ArUco         : {self.dict_name}")
        self.get_logger().info(f" -> Kích thước marker kệ  : {self.marker_size * 100:.1f} cm")
        self.get_logger().info(f" -> Số ô kệ giám sát ROI  : {len(self.roi_cfg_by_tag)} tags")

    def info_callback(self, msg: CameraInfo):
        """Cập nhật ma trận nội suy camera khi có topic CameraInfo."""
        if self.camera_matrix is None and len(msg.k) == 9:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            if len(msg.d) > 0:
                self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info("Đã nhận thông số CameraInfo thực từ hệ thống!")

    def _inspect_slot_roi(
        self,
        cv_image: np.ndarray,
        tag_id: int,
        rvec: np.ndarray,
        tvec: np.ndarray,
        rmat: np.ndarray,
    ) -> Tuple[Optional[bool], float, Optional[np.ndarray]]:
        """Chiếu 3D vùng đặt hộp ngay phía trên ArUco kệ để kiểm tra có vật hay trống (không cần ArUco trên hộp)."""
        roi_cfg = self.roi_cfg_by_tag.get(int(tag_id))
        if not roi_cfg or not bool(roi_cfg.get("enabled", False)):
            return None, 0.0, None

        h, w = cv_image.shape[:2]
        # Đảm bảo trục +Y của tag hướng LÊN TRÊN trong ảnh (trục +Y camera hướng xuống => rmat[1,1] < 0)
        up_sign = 1.0 if float(rmat[1, 1]) < 0.0 else -1.0
        # Pháp tuyến +Z của tag hướng về phía camera => -Z đi sâu vào lòng kệ
        inward_sign = -1.0 if float(rmat[2, 2]) < 0.0 else 1.0

        z_box = inward_sign * float(roi_cfg.get("box_front_z_into_shelf_m", 0.043))
        y_lo = up_sign * float(roi_cfg.get("roi_y_min_m", 0.026))
        y_hi = up_sign * float(roi_cfg.get("roi_y_max_m", 0.068))
        hw = float(roi_cfg.get("roi_half_w_m", 0.022))

        pts_3d = np.array(
            [
                [-hw, y_hi, z_box],
                [hw, y_hi, z_box],
                [hw, y_lo, z_box],
                [-hw, y_lo, z_box],
            ],
            dtype=np.float32,
        )
        proj, _ = cv2.projectPoints(pts_3d, rvec, tvec, self.camera_matrix, self.dist_coeffs)
        poly = proj.reshape(-1, 2)

        # Kiểm tra vùng ROI có nằm gọn đủ lớn bên trong khung hình hay không
        x0 = max(0, int(np.floor(np.min(poly[:, 0]))))
        x1 = min(w - 1, int(np.ceil(np.max(poly[:, 0]))))
        y0 = max(0, int(np.floor(np.min(poly[:, 1]))))
        y1 = min(h - 1, int(np.ceil(np.max(poly[:, 1]))))
        if (x1 - x0) < 12 or (y1 - y0) < 8:
            return None, 0.0, None

        # Mask đa giác ROI bên trong khung cắt để chỉ đánh giá đúng vùng hộp
        crop = cv_image[y0:y1 + 1, x0:x1 + 1]
        poly_local = np.round(poly - np.array([[x0, y0]], dtype=np.float32)).astype(np.int32)
        mask = np.zeros(crop.shape[:2], dtype=np.uint8)
        cv2.fillConvexPoly(mask, poly_local, 255)
        total_px = int(np.count_nonzero(mask))
        if total_px < 40:
            return None, 0.0, None

        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        h_ch = hsv[:, :, 0]
        s_ch = hsv[:, :, 1]
        v_ch = hsv[:, :, 2]

        # Nền trống của kho/kệ: tường/sàn xám-trắng (S<38, V>125), khung kệ xanh lá (H 42..85) hoặc kệ kho xanh dương (H 95..135)
        is_gray_bg = (s_ch < 38) & (v_ch > 125)
        is_green_rack = (h_ch >= 42) & (h_ch <= 85) & (s_ch >= 42)
        is_blue_rack = (h_ch >= 95) & (h_ch <= 135) & (s_ch >= 45)
        is_object = (~is_gray_bg) & (~is_green_rack) & (~is_blue_rack) & (mask > 0)

        obj_ratio = float(np.count_nonzero(is_object)) / float(total_px)
        thresh = float(roi_cfg.get("non_bg_ratio_thresh", 0.20))
        has_box = bool(obj_ratio >= thresh)

        poly_clipped = np.clip(np.round(poly), [0, 0], [w - 1, h - 1]).astype(np.int32)
        return has_box, round(obj_ratio, 3), poly_clipped

    def image_callback(self, msg: Image):
        now_t = time.time()
        if now_t - self._last_proc_time < 0.10:
            return
        self._last_proc_time = now_t

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"Lỗi chuyển đổi ảnh ROS sang OpenCV: {e}")
            return

        h, w = cv_image.shape[:2]

        if self.camera_matrix is None:
            fov_rad = 0.8726646  # 50 deg horizontal FOV theo real_robot.urdf
            fx = (w / 2.0) / math.tan(fov_rad / 2.0)
            fy = fx
            cx, cy = w / 2.0, h / 2.0
            self.camera_matrix = np.array(
                [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64
            )

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        debug_img = cv_image.copy()
        detected_list = []
        slot_status_map = {}
        pose_array_msg = PoseArray()
        pose_array_msg.header = msg.header

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(debug_img, corners, ids)

            s = self.marker_size / 2.0
            obj_points = np.array(
                [[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], dtype=np.float32
            )

            for i, corner in enumerate(corners):
                tag_id = int(ids[i][0])
                corner_2d = corner[0].astype(np.float32)

                flags = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
                ok, rvec, tvec = cv2.solvePnP(
                    obj_points, corner_2d, self.camera_matrix, self.dist_coeffs, flags=flags
                )

                if ok:
                    tx, ty, tz = tvec.flatten()
                    dist = math.sqrt(tx**2 + ty**2 + tz**2)

                    # Tính góc yaw của mặt tag so với mặt phẳng camera (chuẩn chung với robot thật)
                    rmat, _ = cv2.Rodrigues(rvec)
                    normal = rmat[:, 2].copy()
                    if normal[2] > 0.0:
                        normal = -normal
                    nx, nz = float(normal[0]), float(normal[2])
                    yaw_deg = math.degrees(math.atan2(nx, -nz))

                    try:
                        cv2.drawFrameAxes(
                            debug_img, self.camera_matrix, self.dist_coeffs, rvec, tvec, s * 1.5
                        )
                    except Exception:
                        pass

                    # Kiểm tra ROI 3D ngay phía trên ArUco kệ xem có hộp trơn hay trống
                    has_box, roi_score, roi_poly = self._inspect_slot_roi(
                        cv_image, tag_id, rvec, tvec, rmat
                    )
                    if roi_poly is not None:
                        roi_color = (0, 220, 0) if has_box else (0, 60, 255)
                        cv2.polylines(debug_img, [roi_poly], True, roi_color, 2)
                        roi_txt = f"BOX OK ({int(roi_score * 100)}%)" if has_box else f"EMPTY ({int(roi_score * 100)}%)"
                        rx = int(np.min(roi_poly[:, 0]))
                        ry = max(18, int(np.min(roi_poly[:, 1])) - 6)
                        cv2.putText(
                            debug_img,
                            roi_txt,
                            (rx, ry),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.46,
                            roi_color,
                            1,
                        )
                        slot_status_map[str(tag_id)] = {
                            "tag_id": tag_id,
                            "slot_has_box": has_box,
                            "roi_score": roi_score,
                            "z_m": round(float(tz), 3),
                            "x_m": round(float(tx), 3),
                            "yaw_deg": round(float(yaw_deg), 1),
                        }

                    cx_px = int(np.mean(corner_2d[:, 0]))
                    cy_px = int(np.mean(corner_2d[:, 1]))
                    cx_norm = (float(np.mean(corner_2d[:, 0])) - (w / 2.0)) / max(1.0, w / 2.0)

                    label = f"TAG #{tag_id} | {tz:.2f}m | {yaw_deg:+.0f}deg"
                    cv2.putText(
                        debug_img,
                        label,
                        (max(8, cx_px - 60), min(h - 10, cy_px + 22)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (0, 255, 255),
                        1,
                    )

                    item = {
                        "id": tag_id,
                        "distance_m": round(float(dist), 3),
                        "x_m": round(float(tx), 3),
                        "y_m": round(float(ty), 3),
                        "z_m": round(float(tz), 3),
                        "yaw_deg": round(float(yaw_deg), 1),
                        "cx_norm": round(float(cx_norm), 3),
                        "roi_valid": (has_box is not None),
                        "slot_has_box": has_box,
                        "roi_score": roi_score,
                    }
                    detected_list.append(item)

                    pose_item = Pose()
                    pose_item.position.x = float(tx)
                    pose_item.position.y = float(ty)
                    pose_item.position.z = float(tz)
                    pose_array_msg.poses.append(pose_item)

            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._last_log_time >= 1.5:
                self._last_log_time = now
                parts = []
                for d in detected_list:
                    roi_s = ""
                    if d["roi_valid"]:
                        roi_s = f", {'CO HOP' if d['slot_has_box'] else 'TRONG'} {int(d['roi_score'] * 100)}%"
                    parts.append(f"Tag #{d['id']} ({d['z_m']:.2f}m{roi_s})")
                self.get_logger().info(f"Phát hiện {len(detected_list)} ArUco kệ: {' | '.join(parts)}")

        if detected_list:
            json_msg = String()
            json_msg.data = json.dumps(detected_list)
            self.json_pub.publish(json_msg)
            self.pose_array_pub.publish(pose_array_msg)

        if slot_status_map:
            slot_msg = String()
            slot_msg.data = json.dumps(slot_status_map)
            self.shelf_slots_pub.publish(slot_msg)

        if self.publish_debug:
            try:
                pub_img = debug_img
                if w > 640:
                    new_h = max(1, int(round(h * 640.0 / w)))
                    pub_img = cv2.resize(debug_img, (640, new_h), interpolation=cv2.INTER_AREA)
                debug_msg = self.bridge.cv2_to_imgmsg(pub_img, encoding="bgr8")
                debug_msg.header = msg.header
                self.debug_pub.publish(debug_msg)
            except Exception:
                pass

        if self.show_gui:
            disp_img = debug_img
            if w > 960:
                disp_img = cv2.resize(debug_img, (960, int(960 * h / w)))
            cv2.imshow("Reald Robotics - Shelf ArUco & ROI Box Detector", disp_img)
            cv2.waitKey(1)

    def destroy_node(self):
        if self.show_gui:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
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
