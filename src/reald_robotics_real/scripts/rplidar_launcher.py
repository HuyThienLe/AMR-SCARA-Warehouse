#!/usr/bin/env python3
"""rplidar_launcher.py – Reset cứng RPLidar A1M8 rồi khởi chạy rplidar_node.

Mỗi lần (re)start đều gửi RESET (0xA5 0x40) + STOP (0xA5 0x25) và đặt DTR=False để bật motor,
giúp tránh lỗi SL_RESULT_OPERATION_TIMEOUT trên Raspberry Pi 4 / Linux.

Cách dùng: rplidar_launcher.py <serial_port> <baudrate> <frame_id> [scan_mode]
"""

import glob
import os
import signal
import subprocess
import sys
import time


def _get_tty_driver(port: str) -> str:
    try:
        real_tty = os.path.basename(os.path.realpath(port))
        drv_link = f"/sys/class/tty/{real_tty}/device/driver"
        if os.path.exists(drv_link):
            return os.path.basename(os.path.realpath(drv_link)).lower()
    except Exception:
        pass
    return ""


def _resolve_live_port(requested_port: str) -> str:
    """Nếu cổng được truyền vào không tồn tại (vd USB vừa rút cắm nhảy ttyUSB0 -> ttyUSB1)
    hoặc đang là 'auto' / cổng CH340 của ESP32, tự động tìm lại cổng cp210x đang sống."""
    if (
        requested_port
        and requested_port != "auto"
        and os.path.exists(requested_port)
        and "ch34" not in _get_tty_driver(requested_port)
    ):
        return requested_port
    for p in sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")):
        if "cp210" in _get_tty_driver(p):
            if requested_port and requested_port != "auto" and requested_port != p:
                print(
                    f"[rplidar_launcher] Cổng {requested_port} không còn, tự chuyển sang CP2102 tại {p}",
                    flush=True,
                )
            return p
    return ""


def _find_rplidar_binary() -> str:
    candidates = []
    try:
        from ament_index_python.packages import get_package_prefix
        for pkg, exe in (
            ("rplidar_ros", "rplidar_node"),
            ("rplidar_ros", "rplidar_composition"),
            ("sllidar_ros2", "sllidar_node"),
        ):
            try:
                prefix = get_package_prefix(pkg)
                candidates.append(os.path.join(prefix, "lib", pkg, exe))
            except Exception:
                pass
    except Exception:
        pass
    home = os.path.expanduser("~")
    candidates.extend([
        os.path.join(home, "ros2_ws", "install", "rplidar_ros", "lib", "rplidar_ros", "rplidar_node"),
        "/opt/ros/humble/lib/rplidar_ros/rplidar_node",
        "/opt/ros/humble/lib/rplidar_ros/rplidar_composition",
        "/opt/ros/humble/lib/sllidar_ros2/sllidar_node",
    ])
    for path in candidates:
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return candidates[0]


def _check_pi_undervoltage() -> str:
    try:
        import subprocess
        res = subprocess.run(
            ["vcgencmd", "get_throttled"],
            capture_output=True, text=True, timeout=1.5, check=False
        )
        out = res.stdout.strip()
        if "=" in out:
            val = int(out.split("=", 1)[1], 16)
            if val & 0x1:
                return f"SỤT ÁP NGUỒN 5V ĐANG XẢY RA ({out})!"
            if val & 0x10000:
                return f"Đã từng sụt áp 5V ({out})"
    except Exception:
        pass
    return ""


def reset_lidar(port: str, baud: int):
    try:
        import serial
        import termios
    except ImportError:
        print("[rplidar_launcher] Thiếu pyserial, bỏ qua bước reset.", flush=True)
        return
    try:
        # Tắt HUPCL để khi đóng cổng không bị nhả DTR (tắt motor RPLidar A1M8)
        try:
            with open(port, "rb+") as f:
                attrs = termios.tcgetattr(f.fileno())
                attrs[2] &= ~termios.HUPCL
                termios.tcsetattr(f.fileno(), termios.TCSANOW, attrs)
        except Exception:
            pass

        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 0.4
        s.dtr = False  # DTR=LOW bật motor RPLidar A1M8
        s.rts = False
        s.open()
        time.sleep(0.15)

        # Thử gửi STOP + GET_DEVICE_INFO trước; chỉ RESET cứng nếu chưa phản hồi
        s.write(b"\xa5\x25")  # STOP
        time.sleep(0.08)
        s.reset_input_buffer()
        s.write(b"\xa5\x50")  # GET_INFO
        resp = s.read(27)
        if b"\xa5\x5a" in resp:
            s.reset_input_buffer()
            s.close()
            print(f"[rplidar_launcher] RPLidar A1M8 phản hồi OK tại {port} @ {baud}", flush=True)
            return

        # Chưa phản hồi -> gửi RESET cứng (0xA5 0x40)
        s.write(b"\xa5\x40")
        time.sleep(1.8)
        s.reset_input_buffer()
        s.write(b"\xa5\x25")
        time.sleep(0.15)
        s.reset_input_buffer()
        s.write(b"\xa5\x50")
        resp2 = s.read(27)
        s.reset_input_buffer()
        s.close()
        if b"\xa5\x5a" in resp2:
            print(f"[rplidar_launcher] Đã reset và đánh thức RPLidar OK tại {port} @ {baud}", flush=True)
        else:
            uv = _check_pi_undervoltage()
            uv_hint = f" | {uv}" if uv else ""
            print(
                f"[rplidar_launcher] CẢNH BÁO: {port} @ {baud} nhận 0 byte sau RESET{uv_hint}. "
                f"Kiểm tra nguồn 5V Pi 4 và cáp 7-pin giữa mạch CP2102 <-> RPLidar A1M8!",
                flush=True,
            )
    except Exception as e:
        print(f"[rplidar_launcher] Không reset được {port}: {e}", flush=True)


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(2)
    req_port = sys.argv[1]
    baud = int(sys.argv[2])
    frame_id = sys.argv[3]
    scan_mode = sys.argv[4] if len(sys.argv) > 4 else ""

    rplidar_bin = _find_rplidar_binary()
    if not os.path.isfile(rplidar_bin):
        print(
            f"[rplidar_launcher] LỖI: Không tìm thấy {rplidar_bin}! Hãy cài: sudo apt install ros-humble-rplidar-ros",
            file=sys.stderr,
            flush=True,
        )
        sys.exit(1)

    proc = None
    stopping = False

    def _forward_sig(signum, _frame):
        nonlocal stopping
        stopping = True
        if proc is not None and proc.poll() is None:
            try:
                proc.send_signal(signum)
            except OSError:
                pass

    signal.signal(signal.SIGINT, _forward_sig)
    signal.signal(signal.SIGTERM, _forward_sig)

    last_wait_log = 0.0
    port = _resolve_live_port(req_port)
    while not port or not os.path.exists(port):
        if stopping:
            sys.exit(0)
        now = time.monotonic()
        if now - last_wait_log >= 15.0:
            print("[rplidar_launcher] Đang chờ cắm RPLidar A1M8 (CP2102)...", flush=True)
            last_wait_log = now
        time.sleep(1.0)
        port = _resolve_live_port(req_port)

    if stopping:
        sys.exit(0)

    reset_lidar(port, baud)

    try:
        st0 = os.stat(port)
        orig_dev_id = (st0.st_ino, st0.st_rdev)
    except OSError:
        orig_dev_id = None

    args = [
        rplidar_bin,
        "--ros-args",
        "-r", "__node:=rplidar_node",
        "-p", "channel_type:=serial",
        "-p", f"serial_port:={port}",
        "-p", f"serial_baudrate:={baud}",
        "-p", f"frame_id:={frame_id}",
        "-p", "inverted:=false",
        "-p", "angle_compensate:=true",
    ]
    # Luân phiên thử chế độ mật độ cao (Sensitivity 8kHz / mặc định) và dự phòng Standard (2kHz) nếu nguồn yếu
    try_file = "/tmp/rplidar_launcher_try_count"
    try_idx = 0
    try:
        with open(try_file, "r") as f:
            try_idx = int(f.read().strip() or "0")
    except Exception:
        try_idx = 0
    try:
        with open(try_file, "w") as f:
            f.write(str(try_idx + 1))
    except Exception:
        pass
    mode_seq = [scan_mode, "", "Standard"] if scan_mode else ["", "Standard"]
    chosen_mode = mode_seq[try_idx % len(mode_seq)]
    if chosen_mode:
        args += ["-p", f"scan_mode:={chosen_mode}"]
        print(f"[rplidar_launcher] Khởi chạy rplidar_node với scan_mode='{chosen_mode}'", flush=True)
    else:
        print("[rplidar_launcher] Khởi chạy rplidar_node với scan_mode mặc định của LiDAR (8kHz Sensitivity)", flush=True)
    args += ["-r", "scan:=/scan_raw"]

    # Chờ motor LiDAR đạt tốc độ ổn định trước khi bắt đầu quét
    time.sleep(1.5)

    proc = subprocess.Popen(args)

    try:
        while True:
            rc = proc.poll()
            if rc is not None:
                sys.exit(rc)
            if not stopping and orig_dev_id is not None:
                try:
                    st = os.stat(port)
                    if (st.st_ino, st.st_rdev) != orig_dev_id:
                        raise FileNotFoundError("device re-enumerated")
                except OSError:
                    print(
                        f"[rplidar_launcher] Cổng USB {port} bị ngắt/nhảy cổng -> khởi động lại rplidar_node!",
                        flush=True,
                    )
                    proc.terminate()
                    try:
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                    sys.exit(1)
            time.sleep(0.5)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    main()

