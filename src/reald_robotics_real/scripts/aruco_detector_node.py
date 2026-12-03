#!/usr/bin/env python3
"""aruco_detector_node.py – Node nhận diện ArUco Marker bằng Camera 2D trên Robot (Reald Robotics).

Chức năng:
1. Đăng ký nhận luồng ảnh từ Camera (/camera/image_raw hoặc /dock_camera/image_raw).
2. Sử dụng thư viện OpenCV cv2.aruco để phát hiện marker (Mặc định: DICT_4X4_50).
3. Ước lượng vị trí 3D (x, y, z) và khoảng cách thực tế (mét) từ camera tới từng marker.
4. Phát luồng hình ảnh debug (/camera/aruco_debug) có vẽ bounding box, trục tọa độ 3D và ID marker lên RViz2/Web.
5. Phát danh sách marker phát hiện lên topic /vision/detected_tags.
6. Hỗ trợ hiển thị cửa sổ trực tiếp OpenCV GUI khi truyền tham số: show_gui:=true.
"""

import json
import math
import os
import sys
import time

os.environ["OPENCV_LOG_LEVEL"] = "FATAL"

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import Int32, String
from cv_bridge import CvBridge


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__("aruco_detector_node")

        # Khai báo các tham số linh hoạt
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("compressed_topic", "/camera/image_raw/compressed")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("auto_fallback_dicts", True)
        self.declare_parameter("marker_size", 0.05)  # Kích thước cạnh marker (mét)
        self.declare_parameter("show_gui", False)     # Mở cửa sổ OpenCV GUI trên màn hình
        self.declare_parameter("publish_debug", True) # Phát luồng ảnh debug lên ROS topic
        self.declare_parameter("best_effort", True)   # BEST_EFFORT tối ưu độ trễ thấp qua WiFi

        self.image_topic = self.get_parameter("image_topic").value
        self.compressed_topic = self.get_parameter("compressed_topic").value
        self.info_topic = self.get_parameter("camera_info_topic").value
        self.dict_name = self.get_parameter("dictionary").value
        self.auto_fallback_dicts = bool(self.get_parameter("auto_fallback_dicts").value)
        self.marker_size = float(self.get_parameter("marker_size").value)
        self.show_gui = bool(self.get_parameter("show_gui").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)
        self.best_effort = bool(self.get_parameter("best_effort").value)

        # Cấu hình bộ lọc ArUco tối ưu cho CẢ mã sát cận (15-22cm), mã xa (1.5m), lóa đèn và hơi nhòe chuyển động
        # Tương thích cả OpenCV 4.5.x (Ubuntu 22.04 apt python3-opencv) và OpenCV 4.7+ (pip)
        self.aruco_params = (
            cv2.aruco.DetectorParameters()
            if hasattr(cv2.aruco, "DetectorParameters")
            else cv2.aruco.DetectorParameters_create()
        )
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params.adaptiveThreshWinSizeMin = 5
        self.aruco_params.adaptiveThreshWinSizeMax = 53
        self.aruco_params.adaptiveThreshWinSizeStep = 12
        self.aruco_params.adaptiveThreshConstant = 5
        self.aruco_params.minMarkerPerimeterRate = 0.012
        self.aruco_params.maxMarkerPerimeterRate = 4.0
        self.aruco_params.polygonalApproxAccuracyRate = 0.055
        self.aruco_params.minOtsuStdDev = 2.5
        self.aruco_params.perspectiveRemovePixelPerCell = 8
        self.aruco_params.perspectiveRemoveIgnoredMarginPerCell = 0.18
        self.aruco_params.errorCorrectionRate = 0.85
        self.aruco_params.minDistanceToBorder = 1

        # Bộ tiền xử lý dự phòng chống lóa đèn / thiếu sáng / nhòe nhẹ (chỉ kích hoạt khi pass 1 thiếu mã!)
        self._clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        self._lut_antiglare = np.array(
            [min(255, int(((i / 255.0) ** 2.1) * 255.0)) for i in range(256)], dtype=np.uint8
        )
        self._lut_lowlight = np.array(
            [min(255, int(((i / 255.0) ** 0.55) * 255.0)) for i in range(256)], dtype=np.uint8
        )
        self._wanted_tag_id = -1
        dict_names = [self.dict_name]
        if self.auto_fallback_dicts:
            for alt in ("DICT_5X5_100", "DICT_6X6_250"):
                if alt not in dict_names:
                    dict_names.append(alt)

        self.detectors = []
        for dn in dict_names:
            attr = getattr(cv2.aruco, dn, None)
            if attr is None:
                continue
            ad = cv2.aruco.getPredefinedDictionary(attr)
            det = cv2.aruco.ArucoDetector(ad, self.aruco_params) if hasattr(cv2.aruco, "ArucoDetector") else None
            self.detectors.append((dn, ad, det))

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = np.zeros(5, dtype=np.float64)
        self._received_compressed = False

        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_sub = QoSProfile(
            reliability=(
                ReliabilityPolicy.BEST_EFFORT if self.best_effort else ReliabilityPolicy.RELIABLE
            ),
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions: ưu tiên nhận JPEG nén qua WiFi từ Pi 4, đồng thời hỗ trợ ảnh raw cục bộ
        self.comp_sub = self.create_subscription(
            CompressedImage, self.compressed_topic, self.compressed_callback, qos_be
        )
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, qos_sub
        )
        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback, qos_be
        )
        self.align_status_sub = self.create_subscription(
            String, "/aruco_align/status", self.align_status_callback, 10
        )
        self.target_id_sub = self.create_subscription(
            Int32, "/aruco_align/target_id", self.target_id_callback, 10
        )

        # Publishers
        self.debug_pub = self.create_publisher(Image, "/camera/aruco_debug", 5)
        self.pose_array_pub = self.create_publisher(PoseArray, "/vision/detected_poses", 5)
        self.json_pub = self.create_publisher(String, "/vision/detected_tags", 5)

        self._last_log_time = 0.0
        self._frame_count = 0
        self._align_state = ""
        # Bộ lọc mượt & chống lật nghiệm IPPE theo từng mã tag_id
        self._tag_filter: dict = {}

        self.get_logger().info("=== Khởi chạy ArUco Detector Node ===")
        self.get_logger().info(f" -> Lắng nghe Compressed  : {self.compressed_topic}")
        self.get_logger().info(f" -> Lắng nghe Image raw   : {self.image_topic}")
        self.get_logger().info(f" -> Từ điển ArUco         : {', '.join(d[0] for d in self.detectors)}")
        self.get_logger().info(f" -> Kích thước marker     : {self.marker_size * 100:.1f} cm")
        self.get_logger().info(f" -> Cửa sổ OpenCV GUI     : {'BẬT' if self.show_gui else 'TẮT (xem trên RViz)'}")
        self.get_logger().info(" -> Topic ảnh Debug       : /camera/aruco_debug")

    def info_callback(self, msg: CameraInfo):
        """Cập nhật ma trận nội suy camera khi có topic CameraInfo."""
        if self.camera_matrix is None and len(msg.k) == 9:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            if len(msg.d) > 0:
                self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info("Đã nhận thông số CameraInfo thực từ hệ thống!")

    def align_status_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            self._align_state = str(data.get("state", ""))
        except Exception:
            pass

    def target_id_callback(self, msg: Int32):
        self._wanted_tag_id = int(msg.data)

    def _run_detector_on_gray(self, gray_img, active_dets):
        for dn, ad, det in active_dets:
            if det is not None:
                c, i_arr, _ = det.detectMarkers(gray_img)
            else:
                c, i_arr, _ = cv2.aruco.detectMarkers(gray_img, ad, parameters=self.aruco_params)
            if i_arr is not None and len(i_arr) > 0:
                return list(c), [int(x[0]) for x in i_arr], dn
        return [], [], self.dict_name

    def compressed_callback(self, msg: CompressedImage):
        self._received_compressed = True
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            cv_image = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if cv_image is None:
                return
        except Exception as e:
            self.get_logger().warn(f"Lỗi giải mã ảnh JPEG: {e}")
            return
        self._process_frame(cv_image, msg.header)

    def image_callback(self, msg: Image):
        if self._received_compressed:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"Lỗi chuyển đổi ảnh ROS sang OpenCV: {e}")
            return
        self._process_frame(cv_image, msg.header)

    def _process_frame(self, cv_image, header):
        h, w = cv_image.shape[:2]

        # Khởi tạo ma trận Camera mặc định nếu chưa nhận được CameraInfo
        if self.camera_matrix is None:
            fov_rad = 1.0471975  # ~60 deg horizontal FOV chuẩn webcam USB
            fx = (w / 2.0) / math.tan(fov_rad / 2.0)
            fy = fx
            cx, cy = w / 2.0, h / 2.0
            self.camera_matrix = np.array(
                [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64
            )

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        self._frame_count += 1

        # Pass 1: Quét trực tiếp ảnh xám gốc (nhanh ~1.5ms)
        active_dets = self.detectors if (self._frame_count % 5 == 0) else self.detectors[:1]
        found_corners, found_ids, matched_dict = self._run_detector_on_gray(gray, active_dets)

        # Pass 2 (dự phòng thông minh): CHỈ chạy khi Pass 1 không thấy mã nào HOẶC thiếu đúng mã target_tag_id đang tìm!
        need_rescue = (len(found_ids) == 0) or (self._wanted_tag_id >= 0 and self._wanted_tag_id not in found_ids)
        if need_rescue:
            seen_set = set(found_ids)
            rescue_imgs = [
                # 2A: Chống lóa đèn trần / cháy sáng nền giấy trắng (gamma tối + CLAHE)
                self._clahe.apply(cv2.LUT(gray, self._lut_antiglare)),
                # 2B: Cứu mã trong bóng tối gầm kệ / hơi nhòe chuyển động (gamma sáng + làm nét)
                cv2.addWeighted(
                    cv2.LUT(gray, self._lut_lowlight), 1.65,
                    cv2.GaussianBlur(cv2.LUT(gray, self._lut_lowlight), (0, 0), 1.4), -0.65, 0
                ),
            ]
            # 2C: Triệt tiêu đốm sáng không đều (flat-field) mỗi 2 frame nếu vẫn chưa thấy
            if self._frame_count % 2 == 0:
                bg_blur = cv2.GaussianBlur(gray, (0, 0), 25)
                rescue_imgs.append(cv2.divide(gray, np.maximum(bg_blur, 1), scale=220))

            primary_only = self.detectors[:1]
            for r_img in rescue_imgs:
                rc, rids, rdn = self._run_detector_on_gray(r_img, primary_only)
                for c_item, tid_item in zip(rc, rids):
                    if tid_item not in seen_set:
                        found_corners.append(c_item)
                        found_ids.append(tid_item)
                        seen_set.add(tid_item)
                        matched_dict = rdn
                if len(found_ids) > 0 and (self._wanted_tag_id < 0 or self._wanted_tag_id in seen_set):
                    break

        corners = tuple(found_corners) if found_corners else None
        ids = np.array(found_ids, dtype=np.int32).reshape(-1, 1) if found_ids else None

        debug_img = cv_image.copy()
        detected_list = []
        pose_array_msg = PoseArray()
        pose_array_msg.header = header

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(debug_img, corners, ids)

            s = self.marker_size / 2.0
            obj_points = np.array(
                [[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], dtype=np.float32
            )

            now_mono = time.monotonic()
            for i, corner in enumerate(corners):
                tag_id = int(ids[i][0])
                corner_2d = corner[0].astype(np.float32)

                # Tỷ lệ chiều cao cạnh trái/phải của mã vuông (luôn đúng về phối cảnh, không bị lật nghiệm IPPE):
                # h_left > h_right -> cạnh trái gần hơn -> xe đang đứng bên TRÁI pháp tuyến -> yaw_deg > 0
                h_left = float(np.linalg.norm(corner_2d[3] - corner_2d[0]))
                h_right = float(np.linalg.norm(corner_2d[2] - corner_2d[1]))
                h_avg = max(1.0, 0.5 * (h_left + h_right))
                edge_asym = (h_left - h_right) / h_avg

                prev_f = self._tag_filter.get(tag_id)
                has_prev = prev_f is not None and (now_mono - prev_f["t"]) < 0.45

                ok = False
                rvec = None
                tvec = None

                # Dùng solvePnPGeneric(SOLVEPNP_IPPE_SQUARE) lấy cả 2 nghiệm phẳng và chọn nghiệm vật lý đúng nhất
                if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
                    try:
                        n_sol, rvecs, tvecs, errs = cv2.solvePnPGeneric(
                            obj_points,
                            corner_2d,
                            self.camera_matrix,
                            self.dist_coeffs,
                            flags=cv2.SOLVEPNP_IPPE_SQUARE,
                        )
                        best_cost = 1e9
                        for k in range(min(int(n_sol), len(rvecs))):
                            rv_k = rvecs[k]
                            tv_k = tvecs[k]
                            if float(tv_k[2]) <= 0.02:
                                continue
                            rm_k, _ = cv2.Rodrigues(rv_k)
                            n_k = rm_k[:, 2].copy()
                            if n_k[2] > 0.0:
                                n_k = -n_k
                            yaw_k = math.degrees(math.atan2(float(n_k[0]), float(-n_k[2])))
                            err_k = float(errs[k][0]) if (errs is not None and k < len(errs)) else 0.0
                            # 1) Ưu tiên pháp tuyến nằm ngang (mã dán thẳng đứng trên mặt kệ -> |n_y| nhỏ)
                            cost = 0.05 * err_k + 4.0 * abs(float(n_k[1]))
                            # 2) Phạt nặng nghiệm ngược chiều phối cảnh cạnh trái/phải
                            if abs(edge_asym) > 0.012 and (edge_asym * yaw_k) < 0.0:
                                cost += 6.0
                            # 3) Liên tục theo thời gian tránh nhảy qua lại giữa 2 nghiệm đối xứng
                            if has_prev:
                                cost += 0.04 * abs(yaw_k - prev_f["yaw"])
                            if cost < best_cost:
                                best_cost = cost
                                rvec = rv_k
                                tvec = tv_k
                                ok = True
                    except Exception:
                        ok = False

                if not ok:
                    flags = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
                    ok, rvec, tvec = cv2.solvePnP(
                        obj_points, corner_2d, self.camera_matrix, self.dist_coeffs, flags=flags
                    )

                if ok:
                    raw_tx, raw_ty, raw_tz = [float(v) for v in tvec.flatten()]

                    # Tính pháp tuyến mặt phẳng mã & góc nghiêng yaw_deg so với mặt phẳng camera
                    rmat, _ = cv2.Rodrigues(rvec)
                    normal = rmat[:, 2].copy()
                    if normal[2] > 0.0:
                        normal = -normal
                    raw_yaw = math.degrees(math.atan2(float(normal[0]), float(-normal[2])))
                    # Nếu phối cảnh cạnh trái/phải rất rõ (>3.5%) nhưng solvePnP vẫn trả ngược dấu, chỉnh dấu nhất quán
                    if abs(edge_asym) > 0.035 and (edge_asym * raw_yaw) < 0.0:
                        raw_yaw = -raw_yaw

                    # Chặn xung nhiễu lật nghiệm IPPE 1 khung hình (vd 0.3° nhảy vọt 47° rồi về 0.3°)
                    if has_prev and abs(raw_yaw - prev_f["yaw"]) > 22.0:
                        spike_cnt = prev_f.get("spike_cnt", 0) + 1
                        if spike_cnt < 3:
                            raw_yaw = prev_f["yaw"]
                            prev_f["spike_cnt"] = spike_cnt
                        else:
                            prev_f["spike_cnt"] = 0
                    elif has_prev:
                        prev_f["spike_cnt"] = 0

                    # Lọc EMA nhẹ giúp góc yaw & tọa độ ổn định, không giật khi xe đứng yên đo góc
                    if has_prev and math.hypot(raw_tx - prev_f["tx"], raw_tz - prev_f["tz"]) < 0.15:
                        a_pos = 0.55
                        a_yaw = 0.35
                        tx = a_pos * raw_tx + (1.0 - a_pos) * prev_f["tx"]
                        ty = a_pos * raw_ty + (1.0 - a_pos) * prev_f["ty"]
                        tz = a_pos * raw_tz + (1.0 - a_pos) * prev_f["tz"]
                        yaw_deg = a_yaw * raw_yaw + (1.0 - a_yaw) * prev_f["yaw"]
                    else:
                        tx, ty, tz, yaw_deg = raw_tx, raw_ty, raw_tz, raw_yaw

                    self._tag_filter[tag_id] = {
                        "t": now_mono,
                        "tx": tx,
                        "ty": ty,
                        "tz": tz,
                        "yaw": yaw_deg,
                        "spike_cnt": prev_f.get("spike_cnt", 0) if has_prev else 0,
                    }

                    dist = math.sqrt(tx**2 + ty**2 + tz**2)
                    yaw_rad = math.radians(yaw_deg)
                    nx = float(math.sin(yaw_rad))
                    nz = float(-math.cos(yaw_rad))

                    try:
                        cv2.drawFrameAxes(
                            debug_img, self.camera_matrix, self.dist_coeffs, rvec, tvec, s * 1.5
                        )
                    except Exception:
                        pass

                    cx_px = int(np.mean(corner_2d[:, 0]))
                    cy_px = int(np.mean(corner_2d[:, 1]))
                    cx_norm = (float(np.mean(corner_2d[:, 0])) - (w / 2.0)) / max(1.0, w / 2.0)
                    min_x = float(np.min(corner_2d[:, 0]))
                    max_x = float(np.max(corner_2d[:, 0]))
                    min_y = float(np.min(corner_2d[:, 1]))
                    max_y = float(np.max(corner_2d[:, 1]))
                    edge_x_px = min(min_x, w - max_x)
                    edge_y_px = min(min_y, h - max_y)
                    edge_dist_px = min(edge_x_px, edge_y_px)
                    near_edge_x = bool(edge_x_px < 40.0)
                    near_edge_y = bool(edge_y_px < 18.0)
                    near_edge = bool(near_edge_x or near_edge_y)

                    label = f"ID:{tag_id} | {tz*100:.1f}cm | x:{tx*100:+.1f}cm | yaw:{yaw_deg:+.1f}deg"
                    lbl_color = (0, 255, 0) if (not near_edge and abs(yaw_deg) <= 5.0 and abs(tx) <= 0.015) else (0, 180, 255)
                    cv2.putText(
                        debug_img,
                        label,
                        (max(8, cx_px - 125), max(38, cy_px - 18)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.50,
                        lbl_color,
                        2,
                    )

                    detected_list.append({
                        "id": tag_id,
                        "dict": matched_dict,
                        "distance_m": round(float(dist), 3),
                        "x_m": round(float(tx), 3),
                        "y_m": round(float(ty), 3),
                        "z_m": round(float(tz), 3),
                        "yaw_deg": round(float(yaw_deg), 1),
                        # Dữ liệu log thực tế cho thấy PnP đơn mã bị méo góc tới -36°..-44° khi |x| >= 4cm -> chỉ tin PnP đơn mã khi gần tâm (<3.5cm)
                        "yaw_reliable": bool((not near_edge) and abs(tx) < 0.035 and abs(yaw_deg) < 22.0),
                        "yaw_from_pair": False,
                        "nx": round(nx, 4),
                        "nz": round(nz, 4),
                        "cx_norm": round(cx_norm, 3),
                        "edge_dist_px": round(edge_dist_px, 1),
                        "edge_x_px": round(edge_x_px, 1),
                        "edge_y_px": round(edge_y_px, 1),
                        "near_edge": near_edge,
                        "near_edge_x": near_edge_x,
                        "near_edge_y": near_edge_y,
                    })

                    pose_item = Pose()
                    pose_item.position.x = float(tx)
                    pose_item.position.y = float(ty)
                    pose_item.position.z = float(tz)
                    pose_item.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
                    pose_item.orientation.y = math.sin(math.radians(yaw_deg) / 2.0)
                    pose_array_msg.poses.append(pose_item)

            # Khi thấy CẢ 2 MÃ cùng nằm trên 1 mặt kệ 2 cột (#0 & #1 hoặc #3 & #4):
            # Tính góc mặt kệ bằng hiệu cự ly 2 mã atan2(z_right - z_left, x_right - x_left) — chính xác ±1°, không bao giờ lật IPPE!
            by_id = {d["id"]: d for d in detected_list}
            for left_id, right_id in ((0, 1), (3, 4)):
                if left_id in by_id and right_id in by_id:
                    dl, dr = by_id[left_id], by_id[right_id]
                    dx_pair = float(dr["x_m"]) - float(dl["x_m"])
                    if dx_pair > 0.08:
                        dz_pair = float(dr["z_m"]) - float(dl["z_m"])
                        pair_yaw = max(-40.0, min(40.0, math.degrees(math.atan2(dz_pair, dx_pair))))
                        prad = math.radians(pair_yaw)
                        pnx, pnz = round(float(math.sin(prad)), 4), round(float(-math.cos(prad)), 4)
                        for d_item in (dl, dr):
                            d_item["yaw_deg"] = round(pair_yaw, 1)
                            d_item["nx"] = pnx
                            d_item["nz"] = pnz
                            d_item["yaw_reliable"] = True
                            d_item["yaw_from_pair"] = True

            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._last_log_time >= 1.0:
                self._last_log_time = now
                summary_str = " | ".join(
                    [f"Tag ID={d['id']} (z={d['z_m']}m, x={d['x_m']:+}m, yaw={d['yaw_deg']:+}deg)" for d in detected_list]
                )
                self.get_logger().info(f"Phát hiện {len(detected_list)} ArUco: {summary_str}")

        # Vẽ tâm ngắm căn chỉnh ở chính giữa khung hình
        cv2.line(debug_img, (w // 2 - 14, h // 2), (w // 2 + 14, h // 2), (255, 255, 0), 1)
        cv2.line(debug_img, (w // 2, h // 2 - 14), (w // 2, h // 2 + 14), (255, 255, 0), 1)

        # Thanh trạng thái trên cùng ảnh để luôn biết Camera, ArUco & trạng thái căn chỉnh
        align_tag = (
            f" | {self._align_state}"
            if self._align_state and self._align_state not in ("IDLE", "DISABLED")
            else ""
        )
        if detected_list:
            ids_str = ", ".join(f"#{d['id']}({d['z_m']:.2f}m)" for d in detected_list)
            hud_text = f"ArUco: {ids_str}{align_tag}"
            hud_color = (0, 255, 0) if self._align_state == "ALIGNED" else (0, 255, 160)
        else:
            hud_text = f"Camera LIVE | Dang quet ArUco...{align_tag}"
            hud_color = (0, 220, 255)
        cv2.rectangle(debug_img, (0, 0), (w, 28), (20, 20, 20), -1)
        cv2.putText(debug_img, hud_text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, hud_color, 1, cv2.LINE_AA)

        if detected_list:
            json_msg = String()
            json_msg.data = json.dumps(detected_list)
            self.json_pub.publish(json_msg)
            self.pose_array_pub.publish(pose_array_msg)

        if self.publish_debug:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8")
                debug_msg.header = header
                self.debug_pub.publish(debug_msg)
            except Exception:
                pass

        if self.show_gui:
            disp_img = debug_img
            if w > 960:
                disp_img = cv2.resize(debug_img, (960, int(960 * h / w)))
            cv2.imshow("Reald Robotics - ArUco Marker Tracker", disp_img)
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

