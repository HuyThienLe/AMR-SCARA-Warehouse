#!/usr/bin/env python3
"""esp32_driver_node.py – ROS 2 Node cầu nối phần cứng Robot Mecanum ESP32.

Chức năng:
1. Đăng ký nhận /cmd_vel (geometry_msgs/Twist) từ Nav2 / Teleop / Joy.
2. Truyền lệnh vận tốc xuống ESP32 qua USB Serial (/dev/ttyUSB0) hoặc WiFi UDP (192.168.4.1:8888).
3. Đọc dữ liệu Encoder phản hồi từ ESP32, tính toán động học thuận (Forward Kinematics).
4. Xuất bản topic:
   - /odom (nav_msgs/Odometry): Vị trí & vận tốc cơ cấu bánh phục vụ EKF / SLAM.
   - /joint_states (sensor_msgs/JointState): Trạng thái góc quay 4 bánh cho robot_state_publisher & RViz.
   - TF odom -> base_footprint (Tùy chọn nếu không dùng EKF).
"""

import glob
import math
import os
import time
import socket
import select
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import String
import tf2_ros

try:
    import serial
except ImportError:
    serial = None


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Esp32DriverNode(Node):
    def __init__(self):
        super().__init__("esp32_driver_node")

        # Khai báo thông số Node
        self.declare_parameter("connection_type", "auto")   # "serial", "udp", hoặc "auto"
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("exclude_port", "")          # Cổng USB của LiDAR cần tránh xung đột
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("udp_ip", "192.168.4.1")
        self.declare_parameter("udp_port", 8888)

        # Thông số cơ học robot (đo đạc thực tế: bánh D=68mm, trục trước-sau 10.8cm, bánh trái-phải 26.0cm)
        self.declare_parameter("wheel_radius", 0.034)       # D=68 mm -> r=34 mm
        self.declare_parameter("half_wheelbase", 0.054)     # 108 mm / 2 = 54 mm
        self.declare_parameter("half_trackwidth", 0.130)    # 260 mm / 2 = 130 mm
        self.declare_parameter("encoder_cpr", 897.25)       # Xung trung bình 1 vòng (JGA370 1:20.4)
        self.declare_parameter("wheel_cpr", [893.8, 900.2, 897.6, 897.4]) # CPR riêng FL, FR, RL, RR
        self.declare_parameter("roller_pattern", "x")       # "x" (vân chữ X đỉnh) hoặc "o"

        self.declare_parameter("publish_tf", False)         # Mặc định False vì EKF sẽ phát TF
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("cmd_rate_hz", 20.0)

        # Đọc cấu hình
        self.conn_type = self.get_parameter("connection_type").value.lower()
        self.port_name = self.get_parameter("serial_port").value
        self.exclude_port = self.get_parameter("exclude_port").value.strip()
        self.baud = self.get_parameter("baud_rate").value
        self.udp_ip = self.get_parameter("udp_ip").value
        self.udp_port = self.get_parameter("udp_port").value

        self.r = self.get_parameter("wheel_radius").value
        lx = self.get_parameter("half_wheelbase").value
        ly = self.get_parameter("half_trackwidth").value
        self.L = lx + ly
        self.cpr = self.get_parameter("encoder_cpr").value
        self.wheel_cpr = list(self.get_parameter("wheel_cpr").value)
        self.pattern = self.get_parameter("roller_pattern").value.lower()
        self.publish_tf = self.get_parameter("publish_tf").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.max_lin_vel = 0.95
        self.max_ang_vel = 2.50

        # Biến trạng thái Odometry
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx_base = 0.0
        self.vy_base = 0.0
        self.wz_base = 0.0
        self.imu_gz = 0.0
        self.has_imu_gz = False
        self.last_time = self.get_clock().now()
        self.last_stat_time = self.get_clock().now()

        self.last_cnt = [0, 0, 0, 0]  # FL, FR, RL, RR
        self.has_initial_ticks = False
        self.has_initial_imu = False
        self.last_raw_imu_yaw = 0.0
        self.wheel_positions = [0.0, 0.0, 0.0, 0.0]
        self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
        self.joint_names = [
            "joint_wheel_fl",
            "joint_wheel_fr",
            "joint_wheel_rl",
            "joint_wheel_rr",
            "elevator_joint",
            "lift_joint",
            "shoulder_joint",
            "elbow_joint",
            "wrist_joint",
            "gripper_left_joint",
            "gripper_right_joint",
            "left_finger_joint",
            "right_finger_joint",
        ]

        # Lệnh điều khiển
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_wz = 0.0
        self.last_cmd_time = self.get_clock().now()
        self._last_tx_mono = 0.0
        self._last_tx_cmd = (0.0, 0.0, 0.0)
        self._last_odom_pub_mono = 0.0
        self._rx_buf = bytearray()

        # Cấp phát sẵn covariance & khớp tay máy HOME tránh tạo lại liên tục trên Pi 4
        self._cov_pose = [0.0] * 36
        self._cov_pose[0] = 0.01
        self._cov_pose[7] = 0.02
        self._cov_pose[35] = 0.02
        self._cov_twist = [0.0] * 36
        self._cov_twist[0] = 0.005
        self._cov_twist[7] = 0.010
        self._cov_twist[35] = 0.005
        # Tư thế HOME gập gọn đúng Hình 2 & datn.ino (THU_X=0°, THU_Y=0°, Z=0mm, GRIP_OPEN):
        # vai gập sang PHẢI (-108.39° = -1.8918 rad), khuỷu hướng thẳng VỀ TRƯỚC (+112.57° = +1.9647 rad)
        default_arm_pos = {
            "elevator_joint": 0.000,
            "shoulder_joint": -1.8918,
            "elbow_joint": 1.9647,
            "gripper_left_joint": 0.48,
            "gripper_right_joint": -0.48,
        }
        self._extra_arm_pos = [default_arm_pos.get(name, 0.0) for name in self.joint_names[4:]]
        self._extra_arm_vel = [0.0] * len(self._extra_arm_pos)

        # Kết nối phần cứng
        self.ser: Optional[serial.Serial] = None
        self.udp_sock: Optional[socket.socket] = None
        self._last_serial_retry = 0.0
        self._init_connection()

        # ROS 2 Subscribers & Publishers
        self.sub_cmd = self.create_subscription(
            Twist, "/cmd_vel", self.cmd_vel_callback, 10
        )
        self.sub_raw = self.create_subscription(
            String, "/esp32/raw_cmd", self.raw_cmd_callback, 10
        )
        self.sub_scara_js = self.create_subscription(
            JointState, "/scara/joint_states", self.scara_joint_states_callback, 10
        )
        self.pub_odom = self.create_publisher(Odometry, "/odom", 20)
        self.pub_joints = self.create_publisher(JointState, "/joint_states", 20)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 20)

        if self.publish_tf:
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Timer nhẹ cho Pi 4: đọc 40Hz không block, gửi keep-alive 20Hz, fallback odom 10Hz
        cmd_period = 1.0 / self.get_parameter("cmd_rate_hz").value
        self.timer_cmd = self.create_timer(cmd_period, self.timer_send_cmd)
        self.timer_read = self.create_timer(0.025, self.timer_read_telemetry)
        self.timer_pub_state = self.create_timer(0.10, self.timer_publish_state)

        self.get_logger().info(
            f"ESP32 Driver Node khởi chạy thành công! Kiểu kết nối: '{self.conn_type.upper()}'"
        )

    @staticmethod
    def _get_tty_driver(port: str) -> str:
        """Lấy tên driver kernel (vd: 'ch341-uart' cho ESP32, 'cp210x' cho RPLidar)."""
        try:
            real_tty = os.path.basename(os.path.realpath(port))
            drv_link = f"/sys/class/tty/{real_tty}/device/driver"
            if os.path.exists(drv_link):
                return os.path.basename(os.path.realpath(drv_link)).lower()
        except Exception:
            pass
        return ""

    def _resolve_serial_port(self) -> Optional[str]:
        """Tìm cổng Serial cho ESP32 mà tuyệt đối không chạm vào các cổng exclude_port (LiDAR, Arduino Mega)."""
        if not self.port_name or self.port_name.lower() == "none":
            return None
        excl_set = {
            os.path.realpath(p.strip())
            for p in str(self.exclude_port or "").split(",")
            if p.strip() and p.strip().lower() not in ("auto", "none") and os.path.exists(p.strip())
        }

        if self.port_name != "auto":
            if os.path.exists(self.port_name):
                p_real = os.path.realpath(self.port_name)
                if p_real not in excl_set:
                    return p_real
            return None

        candidates = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        # Ưu tiên 1: Cổng dùng chip CH341 / ACM (không nằm trong danh sách loại trừ)
        for port in candidates:
            p_real = os.path.realpath(port)
            drv = self._get_tty_driver(p_real)
            if p_real not in excl_set and ("ch34" in drv or "acm" in drv):
                return p_real

        # Ưu tiên 2: Cổng bất kỳ khác với exclude_port (hỗ trợ cả ESP32 dùng chip CP2102)
        for port in candidates:
            p_real = os.path.realpath(port)
            if p_real not in excl_set:
                return p_real
        return None

    def _try_open_serial(self):
        if serial is None or self.conn_type == "udp":
            return
        now_sec = time.monotonic()
        if now_sec - self._last_serial_retry < 1.5:
            return
        self._last_serial_retry = now_sec
        target_port = self._resolve_serial_port()
        if not target_port:
            return
        try:
            ser = serial.Serial()
            ser.port = target_port
            ser.baudrate = self.baud
            ser.timeout = 0.05
            # Tranh kich hoat mach auto-reset DTR/RTS (EN/GPIO0) lam ESP32 reboot ~2.2s khi mo ROS 2
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.reset_input_buffer()
            self.ser = ser
            try:
                self.ser.write(b"ZERO_YAW\n")
            except Exception as e:
                self.get_logger().warn(f"Khong gui duoc ZERO_YAW toi ESP32: {e}")
            self.get_logger().info(f"Đã mở cổng Serial ESP32: {target_port} ({self.baud} baud)")
        except Exception as e:
            self.ser = None
            self.get_logger().warn(f"Chua mo duoc cong Serial ESP32 ({target_port}): {e}")

    def _init_connection(self):
        """Khởi tạo kết nối Serial và/hoặc UDP tới ESP32."""
        if self.conn_type in ("serial", "auto"):
            if serial is None:
                self.get_logger().error("Chưa cài thư viện pyserial! Chạy: pip install pyserial")
            else:
                self._try_open_serial()
        if self.conn_type in ("udp", "auto", "serial"):
            try:
                self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.udp_sock.setblocking(False)
                if self.conn_type == "udp" or self.ser is None:
                    self.get_logger().info(
                        f"Sẵn sàng kênh WiFi UDP tới ESP32 ({self.udp_ip}:{self.udp_port})"
                    )
            except Exception as e:
                self.get_logger().error(f"Lỗi khởi tạo UDP: {e}")

    def scara_joint_states_callback(self, msg: JointState):
        """Đồng bộ góc khớp cánh tay SCARA thật (/scara/joint_states) lên /joint_states cho RViz & Web."""
        if not msg.name or not msg.position:
            return
        jmap = dict(zip(msg.name, msg.position))
        arm_names = self.joint_names[4:]
        for idx, name in enumerate(arm_names):
            if name in jmap and math.isfinite(float(jmap[name])):
                self._extra_arm_pos[idx] = float(jmap[name])

    def cmd_vel_callback(self, msg: Twist):
        vx = max(-self.max_lin_vel, min(self.max_lin_vel, float(msg.linear.x)))
        vy = max(-self.max_lin_vel, min(self.max_lin_vel, float(msg.linear.y)))
        wz = max(-self.max_ang_vel, min(self.max_ang_vel, float(msg.angular.z)))

        # 1) Hạn chế đi ngang: chỉ đi ngang khi |vy| >= 0.08 và |vy| > |vx|;
        #    và một khi đã đi ngang thì ép |vy| >= 0.90 m/s để thắng hoàn toàn ma sát con lăn trên L298N!
        if abs(vy) >= 0.08 and abs(vy) > abs(vx):
            vy = max(0.90, abs(vy)) if vy > 0.0 else -max(0.90, abs(vy))
            vx = 0.0
        else:
            # Khi đang đi tiến/lùi hoặc đi vòng cung (vx + wz), triệt vy nhiễu nhỏ để xe không bị khựng
            vy = 0.0
            # Vùng chết |vx| < 0.018 -> 0 để khi xoay tại chỗ không bị giật tiến/lùi;
            # nâng sàn lên 0.075 m/s để lệnh tiến tinh cuối của Nav2 (0.02..0.05 m/s) KHÔNG bị triệt làm xe ì đứng im quanh HOME!
            if abs(vx) < 0.018:
                vx = 0.0
            elif abs(vx) < 0.075:
                vx = 0.075 if vx > 0.0 else -0.075

        # 2) Chống kẹt ma sát tĩnh L298N khi xoay tại chỗ (dữ liệu thực tế cần >=0.88 rad/s mới phá ma sát nền gạch)
        if abs(vx) < 0.03 and abs(vy) < 0.03:
            if abs(wz) < 0.08:
                wz = 0.0
            elif abs(wz) < 0.88:
                wz = 0.88 if wz > 0.0 else -0.88
        self.last_vx = vx
        self.last_vy = vy
        self.last_wz = wz
        self.last_cmd_time = self.get_clock().now()

        # Gửi NGAY LẬP TỨC xuống ESP32 khi lệnh đổi (hoặc >= 30ms) để triệt tiêu độ trễ phản hồi
        now_mono = time.monotonic()
        cmd_tuple = (round(vx, 3), round(vy, 3), round(wz, 3))
        if cmd_tuple != self._last_tx_cmd or (now_mono - self._last_tx_mono) >= 0.03:
            self._send_packet(f"CMD,{vx:.3f},{vy:.3f},{wz:.3f}\n")
            self._last_tx_cmd = cmd_tuple
            self._last_tx_mono = now_mono

    def _send_packet(self, pkt: str):
        sent_serial = False
        if self.conn_type in ("serial", "auto") and self.ser and self.ser.is_open:
            try:
                self.ser.write(pkt.encode("ascii"))
                sent_serial = True
            except Exception as e:
                self.get_logger().warn(f"Lỗi gửi Serial: {e}")
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

        if (self.conn_type == "udp" or not sent_serial) and self.udp_sock:
            try:
                self.udp_sock.sendto(pkt.encode("ascii"), (self.udp_ip, self.udp_port))
            except Exception:
                pass

    def raw_cmd_callback(self, msg: String):
        cmd = msg.data.strip()
        if not cmd:
            return
        upper = cmd.upper()
        if upper.startswith(("ZERO_YAW", "CALIB_IMU")):
            self.has_initial_imu = False
            self.last_raw_imu_yaw = 0.0
        elif upper.startswith("SET_VY,"):
            try:
                vy_val = int(cmd.split(",", 1)[1].strip())
                self.pattern = "x" if vy_val >= 0 else "o"
                self.get_logger().info(
                    f"Đồng bộ động học đi ngang theo ESP32: vy_sign={vy_val:+d} -> pattern='{self.pattern}'"
                )
            except ValueError:
                pass
        self._send_packet(cmd + "\n")
        self.get_logger().info(f"Đã gửi lệnh tới ESP32: {cmd}")

    def timer_send_cmd(self):
        """Gửi lệnh giữ nhịp / dừng watchdog xuống ESP32 (không trùng lặp nếu vừa gửi trong callback)."""
        now = self.get_clock().now()
        dt_cmd = (now - self.last_cmd_time).nanoseconds / 1e9

        # Watchdog timeout: nếu không có lệnh mới trong 0.85s thì gửi 0 (tránh bị khựng do trễ gói WiFi ngắn)
        if dt_cmd > 0.85:
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx = self.last_vx
            vy = self.last_vy
            wz = self.last_wz

        now_mono = time.monotonic()
        cmd_tuple = (round(vx, 3), round(vy, 3), round(wz, 3))
        if cmd_tuple == self._last_tx_cmd and (now_mono - self._last_tx_mono) < 0.045:
            return
        self._send_packet(f"CMD,{vx:.3f},{vy:.3f},{wz:.3f}\n")
        self._last_tx_cmd = cmd_tuple
        self._last_tx_mono = now_mono

    def _publish_odom_and_joints(self, now):
        """Xuất bản /odom và /joint_states liên tục đảm bảo cây TF luôn thông suốt."""
        self._last_odom_pub_mono = time.monotonic()
        dt_stat = (now - self.last_stat_time).nanoseconds / 1e9
        if dt_stat > 0.35:
            self.vx_base = 0.0
            self.vy_base = 0.0
            self.wz_base = 0.0
            self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]

        stamp_msg = now.to_msg()
        q_yaw = yaw_to_quaternion(self.yaw)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp_msg
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = float(self.x)
        odom_msg.pose.pose.position.y = float(self.y)
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation = q_yaw
        odom_msg.pose.covariance = self._cov_pose

        odom_msg.twist.twist.linear.x = float(self.vx_base)
        odom_msg.twist.twist.linear.y = float(self.vy_base)
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.z = float(self.wz_base)
        odom_msg.twist.covariance = self._cov_twist

        self.pub_odom.publish(odom_msg)

        js_msg = JointState()
        js_msg.header.stamp = stamp_msg
        js_msg.name = self.joint_names
        js_msg.position = self.wheel_positions + self._extra_arm_pos
        js_msg.velocity = self.wheel_velocities + self._extra_arm_vel
        self.pub_joints.publish(js_msg)

        # Chỉ xuất bản /imu/data khi có node đăng ký nhận (vd: ekf_filter_node)
        if self.pub_imu.get_subscription_count() > 0:
            imu_msg = Imu()
            imu_msg.header.stamp = stamp_msg
            imu_msg.header.frame_id = "imu_link"
            imu_msg.orientation = q_yaw
            imu_msg.angular_velocity.z = float(self.imu_gz if self.has_imu_gz else self.wz_base)
            imu_msg.orientation_covariance = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.005]
            imu_msg.angular_velocity_covariance = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.005]
            self.pub_imu.publish(imu_msg)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp_msg
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = float(self.x)
            t.transform.translation.y = float(self.y)
            t.transform.translation.z = 0.0
            t.transform.rotation = q_yaw
            self.tf_broadcaster.sendTransform(t)

    def timer_publish_state(self):
        """Fallback 10 Hz giữ nhịp /odom và TF khi chưa có gói STAT từ ESP32 (không phát trùng lặp)."""
        if (time.monotonic() - self._last_odom_pub_mono) >= 0.085:
            self._publish_odom_and_joints(self.get_clock().now())

    def timer_read_telemetry(self):
        """Đọc chuỗi STAT từ ESP32 (không block) và cập nhật Odometry."""
        line = None
        if self.conn_type in ("serial", "auto"):
            if self.ser is None or not self.ser.is_open:
                self._try_open_serial()
            if self.ser and self.ser.is_open:
                try:
                    waiting = self.ser.in_waiting
                    if waiting > 0:
                        self._rx_buf.extend(self.ser.read(waiting))
                        while b"\n" in self._rx_buf:
                            raw_bytes, _, rest = self._rx_buf.partition(b"\n")
                            self._rx_buf = bytearray(rest)
                            raw_line = raw_bytes.decode("ascii", errors="ignore").strip()
                            if raw_line.startswith("STAT,"):
                                line = raw_line
                            elif raw_line.startswith(("[IMU", "[DIR", "[PID", "[READY", "[WARN", "[ALERT")):
                                self.get_logger().info(f"ESP32: {raw_line}")
                        if len(self._rx_buf) > 1024:
                            self._rx_buf.clear()
                except Exception:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                    self._rx_buf.clear()

        if not line and self.udp_sock:
            try:
                ready = select.select([self.udp_sock], [], [], 0.0)
                if ready[0]:
                    data, _ = self.udp_sock.recvfrom(256)
                    raw_line = data.decode("ascii", errors="ignore").strip()
                    if raw_line.startswith("STAT,"):
                        line = raw_line
            except Exception:
                pass

        if not line:
            return

        # Phân tích dữ liệu: "STAT,c0,c1,c2,c3,v0,v1,v2,v3"
        parts = line.split(",")
        if len(parts) < 5:
            return

        try:
            c_fl = int(parts[1])
            c_fr = int(parts[2])
            c_rl = int(parts[3])
            c_rr = int(parts[4])
            current_cnt = [c_fl, c_fr, c_rl, c_rr]
        except ValueError:
            return

        now = self.get_clock().now()
        self.last_stat_time = now
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        if not self.has_initial_ticks:
            self.last_cnt = current_cnt
            self.has_initial_ticks = True
            if len(parts) >= 10:
                try:
                    self.last_raw_imu_yaw = float(parts[9])
                    self.has_initial_imu = True
                except ValueError:
                    pass
            return

        if dt <= 0.001 or dt > 1.0:
            dt = 0.02

        # Tính toán delta xung
        delta_cnt = [current_cnt[i] - self.last_cnt[i] for i in range(4)]
        self.last_cnt = current_cnt

        # Bỏ qua nếu bước nhảy xung quá bất thường (do tràn số hoặc reset)
        if any(abs(d) > 10000 for d in delta_cnt):
            return

        # Kiểm tra xe đang đứng yên tuyệt đối (Zero-Velocity Update - ZUPT):
        # Nếu cả 4 bánh xe không quay (|delta_cnt| <= 1 xung), khóa cứng vận tốc và góc Yaw
        # để triệt tiêu 100% hiện tượng trôi Gyro làm robot tự xoay vòng tròn trên RViz!
        wheels_stationary = all(abs(d) <= 1 for d in delta_cnt)

        raw_imu_yaw = None
        if len(parts) >= 10:
            try:
                raw_imu_yaw = float(parts[9])
            except ValueError:
                raw_imu_yaw = None

        raw_imu_gz = None
        if len(parts) >= 11:
            try:
                raw_imu_gz = float(parts[10])
            except ValueError:
                raw_imu_gz = None

        if wheels_stationary:
            self.vx_base = 0.0
            self.vy_base = 0.0
            self.wz_base = 0.0
            self.imu_gz = 0.0
            self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
            if raw_imu_yaw is not None:
                # Hấp thụ toàn bộ độ trôi tĩnh của IMU khi bánh xe đứng yên
                self.last_raw_imu_yaw = raw_imu_yaw
                self.has_initial_imu = True
        else:
            if raw_imu_gz is not None:
                self.imu_gz = raw_imu_gz
                self.has_imu_gz = True
            # Đổi xung ra góc quay radian bánh xe (sử dụng CPR riêng từng bánh)
            delta_theta = [
                delta_cnt[i] * (2.0 * math.pi / self.wheel_cpr[i]) for i in range(4)
            ]
            wheel_w = [d / dt for d in delta_theta]

            # Cập nhật vị trí góc từng bánh xe (tích lũy cho joint_states)
            for i in range(4):
                self.wheel_positions[i] = (
                    (self.wheel_positions[i] + delta_theta[i] + math.pi)
                    % (2.0 * math.pi)
                    - math.pi
                )
                self.wheel_velocities[i] = wheel_w[i]

            # ĐỘNG HỌC THUẬN (FORWARD KINEMATICS)
            # Bánh: FL (0), FR (1), RL (2), RR (3)
            w0, w1, w2, w3 = delta_theta

            dx = (self.r / 4.0) * (w0 + w1 + w2 + w3)

            if self.pattern == "x":
                # Với cấu hình con lăn chữ X nhìn từ trên xuống (FL \, FR /, RL /, RR \):
                # Đi ngang trái (+y) -> [-FL, +FR, +RL, -RR]
                dy = (self.r / 4.0) * (-w0 + w1 + w2 - w3)
            else:
                # Với cấu hình con lăn chữ O nhìn từ trên xuống:
                dy = (self.r / 4.0) * (w0 - w1 - w2 + w3)

            dyaw_enc = (self.r / (4.0 * self.L)) * (-w0 + w1 - w2 + w3)
            dyaw = dyaw_enc

            if raw_imu_yaw is not None:
                if not self.has_initial_imu:
                    self.last_raw_imu_yaw = raw_imu_yaw
                    self.has_initial_imu = True
                else:
                    dyaw_imu = math.atan2(
                        math.sin(raw_imu_yaw - self.last_raw_imu_yaw),
                        math.cos(raw_imu_yaw - self.last_raw_imu_yaw),
                    )
                    self.last_raw_imu_yaw = raw_imu_yaw
                    # Ưu tiên 98% góc quay từ Gyro MPU6050 vì bánh Mecanum trượt/kẹt 1 bên mạnh khi xoay
                    if abs(dyaw_imu) < 0.45:
                        dyaw = 0.98 * dyaw_imu + 0.02 * dyaw_enc

            # Nếu lệnh chỉ đang xoay tại chỗ (|vx|,|vy| ~ 0) mà 1 bên bánh bị kẹt làm xuất hiện dx, dy giả,
            # triệt giảm 80% dx, dy giả để tránh nhảy vị trí Odometry 30-40cm khi xoay
            if abs(self.last_vx) < 0.025 and abs(self.last_vy) < 0.025 and abs(self.last_wz) > 0.05:
                dx *= 0.20
                dy *= 0.20
            else:
                # Nếu không chủ đích đi ngang (|last_vy| < 0.05), triệt 90% dy trượt ngang giả
                # (chặn tình trạng trôi y = -3.5m khi 1 bánh trượt hoặc kẹt)
                if abs(self.last_vy) < 0.05:
                    dy *= 0.10
                # Phát hiện 1 bên cầu H L298N bị kẹt/ngắt nhiệt (cả 2 bánh trái HOẶC cả 2 bánh phải = 0 trong khi bên kia quay)
                left_moving = (abs(delta_cnt[0]) >= 3 or abs(delta_cnt[2]) >= 3)
                right_moving = (abs(delta_cnt[1]) >= 3 or abs(delta_cnt[3]) >= 3)
                left_stalled = (abs(delta_cnt[0]) <= 1 and abs(delta_cnt[2]) <= 1)
                right_stalled = (abs(delta_cnt[1]) <= 1 and abs(delta_cnt[3]) <= 1)
                if abs(self.last_vx) > 0.03 and ((left_moving and right_stalled) or (right_moving and left_stalled)):
                    # Chỉ quay 1 bên -> xe thực tế đang xoay trượt tại chỗ chứ không tiến thẳng, tránh nổ Odometry!
                    dx *= 0.15
                    dy = 0.0

            # Vận tốc tịnh tiến khung base
            self.vx_base = dx / dt
            self.vy_base = dy / dt
            self.wz_base = dyaw / dt

            # Tích phân vị trí trong hệ tọa độ Odom
            yaw_mid = self.yaw + dyaw / 2.0
            self.x += dx * math.cos(yaw_mid) - dy * math.sin(yaw_mid)
            self.y += dx * math.sin(yaw_mid) + dy * math.cos(yaw_mid)
            self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))

        # Xuất bản ngay lập tức khi có gói STAT mới
        self._publish_odom_and_joints(now)

    def destroy_node(self):
        try:
            self._send_packet("CMD,0.000,0.000,0.000\n")
            self._send_packet("STOP\n")
        except Exception:
            pass
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        if self.udp_sock:
            try:
                self.udp_sock.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32DriverNode()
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
