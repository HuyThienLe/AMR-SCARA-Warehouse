#!/usr/bin/env python3
"""
keyboard_teleop_node.py - Dieu khien robot Mecanum 4 banh bang ban phim qua ROS 2 (/cmd_vel).

Ho tro ca phim WASD, phim mui ten (Tien/Lui/Ngang Trai/Ngang Phai), Q/E (Xoay),
Space/X (Dung khan cap), R/F hoac +/- (Chinh toc do), M (Doi che do Bam giu / Chay lien tuc).
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


HELP_TEXT = """
====================================================================
       DIEU KHIEN ROBOT MECANUM BANG BAN PHIM (ROS 2 /cmd_vel)
====================================================================
  Di chuyen:
    W  hoac  Mui ten LEN   : Tien (+vx)
    S  hoac  Mui ten XUONG : Lui  (-vx)
    A  hoac  Mui ten TRAI  : Di ngang TRAI (+vy)
    D  hoac  Mui ten PHAI  : Di ngang PHAI (-vy)
    Q                      : Xoay tai cho TRAI (+wz)
    E                      : Xoay tai cho PHAI (-wz)
    J  /  L                : Di VONG CUNG Tien-Trai (+vx,+wz) / Tien-Phai (+vx,-wz)
    N  /  .                : Di VONG CUNG Lui-Trai  (-vx,-wz) / Lui-Phai  (-vx,+wz)

  Dung, IMU & Dieu chinh:
    Space / K / X          : DUNG KHAN CAP (0, 0, 0)
    Z                      : RESET IMU (Dat Yaw = 0 deg)
    C                      : CALIB LAI IMU (De xe dung yen ~3s)
    B                      : Bat / Tat khoa huong IMU (IMU_LOCK)
    H                      : Doi chieu bu huong IMU (heading_corr_sign)
    U                      : Dao chieu truc Z IMU (imu_yaw_sign)
    V                      : Doi chieu di ngang Trai <-> Phai (vy_sign)
    P                      : Bat / Tat PID vong kin (PID_ON: so sanh PID vs PWM truc tiep)
    I                      : In trang thai IMU (IMU_STAT trong driver log)
    R / +                  : Tang toc do tinh tien (+0.05 m/s)
    F / -                  : Giam toc do tinh tien (-0.05 m/s)
    T / G                  : Tang / Giam toc do xoay (+/-0.20 rad/s)
    M                      : Doi che do [Bam giu] <-> [Chay lien tuc]

  Canh tay & Kep gap (/arm/command):
    1 / 2                  : Nang / Ha truc (elevator_joint)
    3 / 4                  : Xoay vai +/- (shoulder_joint)
    5 / 6                  : Xoay khuyu +/- (elbow_joint)
    7 / 8                  : Mo / Dong tay kep (gripper)
    9 / 0                  : Tu dong GAP vat (pick) / THA vat (place)
    Ctrl+C                 : Dung xe va thoat
====================================================================
"""


class MecanumKeyboardTeleop(Node):
    def __init__(self):
        super().__init__("mecanum_keyboard_teleop")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("linear_speed", 0.20)
        self.declare_parameter("strafe_min_speed", 0.90)
        self.declare_parameter("angular_speed", 0.55)
        self.declare_parameter("max_linear_speed", 0.95)
        self.declare_parameter("max_angular_speed", 2.50)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("hold_timeout_sec", 0.85)
        self.declare_parameter("latch_mode", False)

        topic = str(self.get_parameter("cmd_vel_topic").value)
        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.strafe_min_speed = float(self.get_parameter("strafe_min_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.max_linear = float(self.get_parameter("max_linear_speed").value)
        self.max_angular = float(self.get_parameter("max_angular_speed").value)
        self.rate_hz = max(5.0, float(self.get_parameter("publish_rate_hz").value))
        self.hold_timeout = max(0.15, float(self.get_parameter("hold_timeout_sec").value))
        self.latch_mode = bool(self.get_parameter("latch_mode").value)

        self.pub = self.create_publisher(Twist, topic, 10)
        self.pub_raw = self.create_publisher(String, "/esp32/raw_cmd", 10)
        self.pub_arm = self.create_publisher(String, "/arm/command", 10)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_motion_key_time = 0.0
        self.active_label = "DUNG"
        self.imu_lock_on = True
        self.pid_on = True
        self.vy_sign_val = 1
        self.status_note = ""

    def send_raw_cmd(self, cmd: str, note: str):
        msg = String()
        msg.data = cmd
        self.pub_raw.publish(msg)
        self.status_note = note

    def send_arm_cmd(self, cmd: str, note: str):
        msg = String()
        msg.data = cmd
        self.pub_arm.publish(msg)
        self.status_note = note

    def publish_cmd(self, vx: float, vy: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def stop_robot(self):
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.active_label = "DUNG"
        for _ in range(3):
            self.publish_cmd(0.0, 0.0, 0.0)

    def set_motion(self, vx_dir: float, vy_dir: float, wz_dir: float, label: str):
        self.vx = vx_dir * self.linear_speed
        # Đi ngang (vy_dir != 0) luôn đảm bảo tốc độ >= strafe_min_speed (0.90 m/s) theo yêu cầu
        vy_spd = max(self.linear_speed, self.strafe_min_speed) if abs(vy_dir) > 0.0 else self.linear_speed
        self.vy = vy_dir * vy_spd
        self.wz = wz_dir * self.angular_speed
        self.active_label = label
        self.last_motion_key_time = time.monotonic()
        self.publish_cmd(self.vx, self.vy, self.wz)

    def handle_key(self, key: str) -> bool:
        """Xu ly 1 phim nhan. Tra ve False neu yeu cau thoat."""
        if key == "\x03":  # Ctrl+C
            return False

        k = key.lower() if len(key) == 1 else key

        if k in ("w", "\x1b[A"):
            self.set_motion(1.0, 0.0, 0.0, "TIEN")
        elif k in ("s", "\x1b[B"):
            self.set_motion(-1.0, 0.0, 0.0, "LUI")
        elif k in ("a", "\x1b[D"):
            self.set_motion(0.0, 1.0, 0.0, "NGANG TRAI")
        elif k in ("d", "\x1b[C"):
            self.set_motion(0.0, -1.0, 0.0, "NGANG PHAI")
        elif k == "q":
            self.set_motion(0.0, 0.0, 1.0, "XOAY TRAI")
        elif k == "e":
            self.set_motion(0.0, 0.0, -1.0, "XOAY PHAI")
        elif k == "j":
            self.set_motion(1.0, 0.0, 0.75, "CUNG T-TRAI")
        elif k == "l":
            self.set_motion(1.0, 0.0, -0.75, "CUNG T-PHAI")
        elif k == "n":
            self.set_motion(-1.0, 0.0, -0.75, "CUNG L-TRAI")
        elif k in (".", ">"):
            self.set_motion(-1.0, 0.0, 0.75, "CUNG L-PHAI")
        elif k in (" ", "k", "x"):
            self.stop_robot()
        elif k in ("r", "+", "="):
            self.linear_speed = min(self.max_linear, round(self.linear_speed + 0.05, 2))
        elif k in ("f", "-", "_"):
            self.linear_speed = max(0.05, round(self.linear_speed - 0.05, 2))
        elif k == "t":
            self.angular_speed = min(self.max_angular, round(self.angular_speed + 0.20, 2))
        elif k == "g":
            self.angular_speed = max(0.20, round(self.angular_speed - 0.20, 2))
        elif k == "m":
            self.latch_mode = not self.latch_mode
            self.stop_robot()
        elif k == "z":
            self.send_raw_cmd("ZERO_YAW", "Da Reset Yaw IMU = 0")
        elif k == "c":
            self.stop_robot()
            self.send_raw_cmd("CALIB_IMU", "Dang Calib IMU (~3s, giu xe dung yen)")
        elif k == "b":
            self.imu_lock_on = not self.imu_lock_on
            self.send_raw_cmd(
                f"IMU_LOCK,{1 if self.imu_lock_on else 0}",
                f"Khoa huong IMU: {'BAT' if self.imu_lock_on else 'TAT'}",
            )
        elif k == "h":
            self.send_raw_cmd("IMU_CORR,FLIP", "Da dao chieu bu huong IMU (heading_corr_sign)")
        elif k == "u":
            self.send_raw_cmd("IMU_SIGN,FLIP", "Da dao chieu truc Z IMU (imu_yaw_sign) & Zero Yaw")
        elif k == "i":
            self.send_raw_cmd("IMU_STAT", "Da gui yeu cau in IMU_STAT")
        elif k == "v":
            self.vy_sign_val = -1 if self.vy_sign_val == 1 else 1
            self.send_raw_cmd(
                f"SET_VY,{self.vy_sign_val}",
                f"Doi chieu ngang vy_sign={self.vy_sign_val:+d}",
            )
        elif k == "p":
            self.pid_on = not self.pid_on
            self.send_raw_cmd(
                f"PID_ON,{1 if self.pid_on else 0}",
                f"Che do PID: {'BAT' if self.pid_on else 'TAT (PWM truc tiep)'}",
            )
        elif k == "1":
            self.send_arm_cmd("elev:+0.02", "Tay: Nang truc (+0.02m)")
        elif k == "2":
            self.send_arm_cmd("elev:-0.02", "Tay: Ha truc (-0.02m)")
        elif k == "3":
            self.send_arm_cmd("sh:+0.15", "Tay: Vai +0.15 rad")
        elif k == "4":
            self.send_arm_cmd("sh:-0.15", "Tay: Vai -0.15 rad")
        elif k == "5":
            self.send_arm_cmd("el:+0.15", "Tay: Khuyu +0.15 rad")
        elif k == "6":
            self.send_arm_cmd("el:-0.15", "Tay: Khuyu -0.15 rad")
        elif k == "7":
            self.send_arm_cmd("open", "Tay: MO kep")
        elif k == "8":
            self.send_arm_cmd("close", "Tay: DONG kep")
        elif k == "9":
            self.stop_robot()
            self.send_arm_cmd("pick", "Tay: Tu dong GAP vat (pick)")
        elif k == "0":
            self.stop_robot()
            self.send_arm_cmd("place", "Tay: THA vat (place)")

        return True

    def tick(self):
        is_moving = (self.vx != 0.0 or self.vy != 0.0 or self.wz != 0.0)
        if not is_moving:
            # Khi dang DUNG (khong bam phim), KHONG phat (0,0,0) lien tuc de tranh de len /cmd_vel cua Nav2!
            return
        if not self.latch_mode and (time.monotonic() - self.last_motion_key_time > self.hold_timeout):
            self.stop_robot()
        else:
            self.publish_cmd(self.vx, self.vy, self.wz)

    def format_status(self) -> str:
        mode_str = "CHAY LIEN TUC (Space=Dung)" if self.latch_mode else "BAM GIU (Tha=Dung)"
        subs = self.pub.get_subscription_count()
        conn_str = f"ESP32: OK ({subs})" if subs > 0 else "CANH BAO: Chua bat esp32_driver_node!"
        note_str = f" | {self.status_note}" if self.status_note else ""
        return (
            f"\r[{mode_str}]  v={self.linear_speed:.2f}  w={self.angular_speed:.2f}  |  "
            f"{self.active_label:<10s} (vx={self.vx:+.2f}, vy={self.vy:+.2f}, wz={self.wz:+.2f})  |  {conn_str}{note_str}   "
        )


def read_key_nonblocking(fd: int, timeout: float):
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return None
    ch = os.read(fd, 1).decode("utf-8", errors="ignore")
    if ch == "\x1b":
        # Doc tiep ma mui ten neu co (vd: \x1b[A)
        r2, _, _ = select.select([fd], [], [], 0.01)
        if r2:
            ch2 = os.read(fd, 1).decode("utf-8", errors="ignore")
            ch += ch2
            if ch2 in ("[", "O"):
                r3, _, _ = select.select([fd], [], [], 0.01)
                if r3:
                    ch += os.read(fd, 1).decode("utf-8", errors="ignore")
    return ch


def main(args=None):
    if not sys.stdin.isatty():
        print("LOI: keyboard_teleop_node.py can chay trong terminal tuong tac (TTY).", file=sys.stderr)
        sys.exit(1)

    rclpy.init(args=args)
    node = MecanumKeyboardTeleop()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    period = 1.0 / node.rate_hz

    try:
        tty.setraw(fd)
        sys.stdout.write(HELP_TEXT.replace("\n", "\r\n"))
        sys.stdout.write(node.format_status())
        sys.stdout.flush()

        last_pub = time.monotonic()
        running = True
        while running and rclpy.ok():
            now = time.monotonic()
            wait_sec = max(0.005, period - (now - last_pub))
            key = read_key_nonblocking(fd, wait_sec)
            if key is not None:
                running = node.handle_key(key)
                sys.stdout.write(node.format_status())
                sys.stdout.flush()

            now = time.monotonic()
            if now - last_pub >= period:
                prev_label = node.active_label
                node.tick()
                last_pub = now
                if node.active_label != prev_label:
                    sys.stdout.write(node.format_status())
                    sys.stdout.flush()

            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        for _ in range(5):
            node.stop_robot()
            time.sleep(0.02)
        sys.stdout.write("\r\nDa dung robot an toan.\r\n")
        sys.stdout.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
