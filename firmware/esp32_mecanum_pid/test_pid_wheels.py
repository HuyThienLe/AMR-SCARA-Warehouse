#!/usr/bin/env python3
"""
test_pid_wheels.py - Nhan dang mo hinh dong co & Auto-Tune PID chuan tung banh (1 kHz)
                     + danh gia do bam van toc dong hoc Mecanum 4 banh.

Quy trinh 3 giai doan:
  1) System Identification (--identify / --tune): Quet PWM vong ho (RAW,w,pwm) 2 chieu +/-
     de do chinh xac duong dac tinh PWM -> omega(rad/s): MinPWM (vung chet), Kff (do doc),
     hang so thoi gian co hoc tau (s), van toc toi da va do lech 2 chieu cho tung banh.
  2) IMC + Closed-Loop Auto-Tune (--tune): Khoi tao PID theo mo hinh IMC (tau_c = 0.12s),
     sau do tinh chinh vong kin tren nhieu muc toc do (+/-8, +/-14 rad/s) doc du lieu 50Hz
     PIDDBG (target, measured, PWM) -> toi uu Rise Time, Overshoot, Steady Error, RMSE va luu Flash.
  3) Kinematic Tracking Benchmark (--with-cmd): Kiem tra ca 4 banh bam van toc dong hoc
     Mecanum (TIEN, LUI, TRAI, PHAI, XOAY) dong thoi, in RMSE & PWM tung banh.

Su dung (NHAC BANH XE KHOI SAN cho --identify / --tune):
  python3 test_pid_wheels.py --tune --with-cmd         # Full 3 giai doan & luu Flash
  python3 test_pid_wheels.py --identify                # Chi do dac tinh 4 motor (vong ho)
  python3 test_pid_wheels.py --with-cmd                # Chi test bam van toc PID hien tai
  python3 test_pid_wheels.py --check-wheels            # Quay tung banh kiem tra goc & chieu
"""

import argparse
import json
import math
import select
import socket
import statistics
import sys
import time
import urllib.request

try:
    import serial
except ImportError:
    serial = None


WHEEL_NAMES = ["FL", "FR", "RL", "RR"]
WHEEL_RADIUS = 0.034
HALF_WHEELBASE = 0.054
HALF_TRACKWIDTH = 0.130
L_SUM = HALF_WHEELBASE + HALF_TRACKWIDTH  # 0.184 m (khop main.cpp & esp32_driver_node.py)


def linear_regression(xs, ys):
    """Hoi quy tuyen tinh y = a + b*x. Tra ve (a, b, r2)."""
    n = len(xs)
    if n < 2:
        return 0.0, 6.0, 0.0
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx < 1e-9:
        return my, 6.0, 0.0
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx
    a = my - b * mx
    ss_tot = sum((y - my) ** 2 for y in ys)
    ss_res = sum((y - (a + b * x)) ** 2 for x, y in zip(xs, ys))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-9 else 1.0
    return a, b, r2


class Esp32PidTester:
    def __init__(self, mode: str, port: str, baud: int, udp_ip: str, udp_port: int):
        self.mode = mode
        self.udp_ip = udp_ip
        self.udp_port = udp_port
        self.ser = None
        self.sock = None
        self.latest_stat = None
        self.pids = [[6.5, 16.0, 0.15, 6.0, 38] for _ in range(4)]
        self.has_piddbg = False

        if mode == "serial":
            if serial is None:
                raise RuntimeError("Chua cai pyserial (pip3 install pyserial)")
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.03
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.reset_input_buffer()
            self.ser = ser
        else:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)

    def close(self):
        try:
            self.send("PIDDBG,0")
            self.send("STOP")
            time.sleep(0.08)
        except Exception:
            pass
        if self.ser:
            self.ser.close()
        if self.sock:
            self.sock.close()

    def send(self, cmd: str):
        payload = (cmd.strip() + "\n").encode("ascii")
        if self.mode == "serial":
            self.ser.write(payload)
        else:
            self.sock.sendto(payload, (self.udp_ip, self.udp_port))

    def _poll_line(self, timeout: float = 0.03):
        if self.mode == "serial":
            return self.ser.readline().decode("utf-8", errors="ignore").strip()
        r, _, _ = select.select([self.sock], [], [], timeout)
        if not r:
            return ""
        try:
            data, _ = self.sock.recvfrom(512)
            return data.decode("utf-8", errors="ignore").strip()
        except Exception:
            return ""

    def _drain_input(self):
        if self.mode == "serial":
            self.ser.reset_input_buffer()
        else:
            while True:
                r, _, _ = select.select([self.sock], [], [], 0.0)
                if not r:
                    break
                try:
                    self.sock.recvfrom(512)
                except Exception:
                    break

    def wait_ready(self, timeout: float = 6.0):
        target = self.ser.port if self.mode == "serial" else f"UDP {self.udp_ip}:{self.udp_port}"
        print(f"Dang ket noi ESP32 qua {target} (toi da {timeout:.0f}s)...")
        self.send("PIDDBG,0")
        self.send("STOP")
        t0 = time.monotonic()
        stat_ok = 0
        last_ping = 0.0
        while time.monotonic() - t0 < timeout:
            if self.mode == "udp" and time.monotonic() - last_ping >= 0.2:
                self.send("PING")
                last_ping = time.monotonic()
            raw = self._poll_line(0.06)
            if not raw:
                continue
            if raw.startswith("STAT,"):
                stat_ok += 1
                self._parse_stat(raw)
                if stat_ok >= 2:
                    return True
            elif raw.startswith("PIDDBG,"):
                self.send("PIDDBG,0")
                stat_ok += 1
                if stat_ok >= 2:
                    return True
            else:
                print(f"  [ESP32] {raw}")
        return stat_ok > 0

    def enable_piddbg(self, enable: bool):
        if self.mode != "serial":
            self.has_piddbg = False
            return False
        self.send(f"PIDDBG,{1 if enable else 0}")
        if not enable:
            time.sleep(0.06)
            self._drain_input()
            return True
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.45:
            raw = self._poll_line(0.04)
            if raw.startswith("PIDDBG,"):
                self.has_piddbg = True
                return True
        self.has_piddbg = False
        return False

    def _parse_stat(self, line: str):
        parts = line.split(",")
        if len(parts) >= 9:
            try:
                cnts = [int(parts[i]) for i in range(1, 5)]
                vels = [float(parts[i]) for i in range(5, 9)]
                yaw = float(parts[9]) if len(parts) >= 10 else 0.0
                gz = float(parts[10]) if len(parts) >= 11 else 0.0
                self.latest_stat = (time.monotonic(), cnts, vels, yaw, gz)
                return self.latest_stat
            except ValueError:
                pass
        return None

    @staticmethod
    def _parse_piddbg(line: str):
        parts = line.split(",")
        if len(parts) >= 14:
            try:
                t_ms = int(parts[1])
                tgts = [float(parts[i]) for i in range(2, 6)]
                meas = [float(parts[i]) for i in range(6, 10)]
                pwms = [int(parts[i]) for i in range(10, 14)]
                return t_ms, tgts, meas, pwms
            except ValueError:
                pass
        return None

    def read_pids(self):
        if self.mode == "udp":
            try:
                with urllib.request.urlopen(f"http://{self.udp_ip}/get_pids", timeout=2.0) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                    for i, w in enumerate(data.get("wheels", [])[:4]):
                        self.pids[i] = [
                            float(w["kp"]), float(w["ki"]), float(w["kd"]),
                            float(w["kff"]), int(w["mp"]),
                        ]
                    return self.pids
            except Exception as e:
                print(f"  [CANH BAO] Khong doc duoc HTTP /get_pids ({e}).")
                return self.pids

        self.enable_piddbg(False)
        self._drain_input()
        self.send("GET_PID")
        t0 = time.monotonic()
        found = 0
        while time.monotonic() - t0 < 1.2 and found < 4:
            raw = self._poll_line(0.05)
            if not raw.startswith("[PID] "):
                continue
            for idx, name in enumerate(WHEEL_NAMES):
                if raw.startswith(f"[PID] {name}:"):
                    tokens = raw.replace("=", " ").split()
                    vals = {}
                    for i in range(len(tokens) - 1):
                        if tokens[i] in ("Kp", "Ki", "Kd", "Kff", "MinPWM"):
                            vals[tokens[i]] = float(tokens[i + 1])
                    if len(vals) == 5:
                        self.pids[idx] = [
                            vals["Kp"], vals["Ki"], vals["Kd"], vals["Kff"], int(vals["MinPWM"])
                        ]
                        found += 1
        return self.pids

    def set_wheel_pid(self, w: int, kp: float, ki: float, kd: float, kff: float, min_pwm: int):
        kp = round(max(1.5, min(20.0, kp)), 2)
        ki = round(max(4.0, min(45.0, ki)), 2)
        kd = round(max(0.0, min(0.60, kd)), 3)
        kff = round(max(2.0, min(16.0, kff)), 2)
        min_pwm = int(max(15, min(95, round(min_pwm))))
        self.pids[w] = [kp, ki, kd, kff, min_pwm]
        self.send(f"PID,{w},{kp:.2f},{ki:.2f},{kd:.3f},{kff:.2f},{min_pwm}")
        time.sleep(0.04)

    def run_raw_step(self, w: int, pwm: int, duration: float = 1.1):
        """Chay vong ho PWM co dinh cho 1 banh va do omega on dinh + hang so thoi gian tau."""
        self._drain_input()
        samples = []
        t0 = time.monotonic()
        last_ping = -1.0
        while time.monotonic() - t0 < duration:
            now = time.monotonic()
            if now - last_ping >= 0.25:
                self.send(f"RAW,{w},{pwm}")
                last_ping = now
            raw = self._poll_line(0.03)
            if not raw:
                continue
            if raw.startswith("PIDDBG,"):
                parsed = self._parse_piddbg(raw)
                if parsed:
                    samples.append((time.monotonic() - t0, parsed[2][w], parsed[3][w]))
            elif raw.startswith("STAT,"):
                st = self._parse_stat(raw)
                if st:
                    samples.append((st[0] - t0, st[2][w], pwm))

        self.send("STOP")
        time.sleep(0.35)
        self._drain_input()

        if len(samples) < 5:
            return None

        steady = [v for t, v, _ in samples if t >= duration * 0.50]
        if not steady:
            steady = [v for _, v, _ in samples[-5:]]
        avg_v = sum(steady) / len(steady)
        sign = 1.0 if pwm >= 0 else -1.0
        thr_63 = 0.632 * abs(avg_v)
        tau = None
        if abs(avg_v) > 2.0:
            for t, v, _ in samples:
                if v * sign >= thr_63:
                    tau = t
                    break
        return {"avg": avg_v, "tau": tau, "n": len(samples)}

    def identify_wheel(self, w: int, pwm_levels=(65, 95, 130, 170, 240)):
        """Do dac tinh tinh & dong (PWM -> omega) 2 chieu +/- cho tung banh o 1 kHz.
        Hoi quy Kff/MinPWM tap trung vao vung lam viec (65..170 PWM) de khong bi meo boi bao hoa PWM=240.
        """
        pos_pts, neg_pts = [], []
        taus = []
        max_pos, max_neg = 0.0, 0.0

        for pwm in pwm_levels:
            rp = self.run_raw_step(w, +pwm, duration=1.05)
            rn = self.run_raw_step(w, -pwm, duration=1.05)
            if rp and rp["avg"] > 1.5:
                if pwm <= 190:
                    pos_pts.append((rp["avg"], float(pwm)))
                max_pos = max(max_pos, rp["avg"])
                if pwm == 130 and rp["tau"] is not None:
                    taus.append(rp["tau"])
            if rn and rn["avg"] < -1.5:
                if pwm <= 190:
                    neg_pts.append((abs(rn["avg"]), float(pwm)))
                max_neg = max(max_neg, abs(rn["avg"]))
                if pwm == 130 and rn["tau"] is not None:
                    taus.append(rn["tau"])

        all_pts = pos_pts + neg_pts
        if len(all_pts) < 3:
            print(f"  [LOI] Banh {WHEEL_NAMES[w]} khong thu duoc du diem vong ho! Kiem tra firmware/day.")
            return None

        a_all, b_all, r2 = linear_regression([p[0] for p in all_pts], [p[1] for p in all_pts])
        _, b_pos, _ = linear_regression([p[0] for p in pos_pts], [p[1] for p in pos_pts]) if len(pos_pts) >= 2 else (a_all, b_all, 0.0)
        _, b_neg, _ = linear_regression([p[0] for p in neg_pts], [p[1] for p in neg_pts]) if len(neg_pts) >= 2 else (a_all, b_all, 0.0)

        tau_est = sum(taus) / len(taus) if taus else 0.12
        tau_est = max(0.05, min(0.30, tau_est))
        asym_pct = (abs(max_pos - max_neg) / max(0.1, 0.5 * (max_pos + max_neg))) * 100.0

        info = {
            "min_pwm_fit": max(18.0, min(85.0, a_all)),
            "kff_fit": max(2.5, min(15.0, b_all)),
            "kff_pos": b_pos,
            "kff_neg": b_neg,
            "r2": r2,
            "tau": tau_est,
            "max_pos": max_pos,
            "max_neg": max_neg,
            "asym_pct": asym_pct,
        }
        print(
            f"  {WHEEL_NAMES[w]}: Kff={info['kff_fit']:.2f} (+:{b_pos:.2f} / -:{b_neg:.2f}) | "
            f"MinPWM_fit={info['min_pwm_fit']:.1f} | R2={r2:.3f} | tau={tau_est*1000:.0f}ms | "
            f"max@240=(+{max_pos:.1f} / -{max_neg:.1f}) rad/s (lech {asym_pct:.1f}%)"
        )
        return info

    def test_single_wheel(self, w: int, target_rad_s: float, duration: float = 1.8):
        self._drain_input()
        samples = []  # (t, tgt, meas, pwm)
        alerts = []
        t0 = time.monotonic()
        last_ping = -1.0
        ping_interval = 0.04 if self.mode == "udp" else 0.25

        while time.monotonic() - t0 < duration:
            now = time.monotonic()
            if now - last_ping >= ping_interval:
                self.send(f"TUNE,{w},{target_rad_s:.2f}")
                last_ping = now
            raw = self._poll_line(0.03)
            if not raw:
                continue
            if raw.startswith("PIDDBG,"):
                parsed = self._parse_piddbg(raw)
                if parsed:
                    samples.append((time.monotonic() - t0, parsed[1][w], parsed[2][w], parsed[3][w]))
            elif raw.startswith("STAT,"):
                st = self._parse_stat(raw)
                if st:
                    samples.append((st[0] - t0, target_rad_s, st[2][w], 0))
            elif "[ALERT]" in raw or "[WARN]" in raw:
                alerts.append(raw)

        self.send("STOP")
        time.sleep(0.32)
        self._drain_input()

        if len(samples) < 5:
            return {"ok": False, "reason": "Khong nhan duoc du lieu tu ESP32", "alerts": alerts}

        steady = [(t, m, p) for t, _, m, p in samples if t >= max(0.70, duration * 0.48)]
        if not steady:
            steady = [(t, m, p) for t, _, m, p in samples[len(samples) // 2:]]

        meas_ss = [m for _, m, _ in steady]
        pwms_ss = [p for _, _, p in steady]
        avg = sum(meas_ss) / len(meas_ss)
        err = avg - target_rad_s
        std = statistics.pstdev(meas_ss) if len(meas_ss) > 1 else 0.0
        rmse_ss = math.sqrt(sum((m - target_rad_s) ** 2 for m in meas_ss) / len(meas_ss))
        pwm_avg = sum(pwms_ss) / len(pwms_ss) if pwms_ss else 0.0
        pwm_std = statistics.pstdev(pwms_ss) if len(pwms_ss) > 1 else 0.0
        pwm_peak = max((abs(p) for _, _, _, p in samples), default=0)

        sign = 1.0 if target_rad_s >= 0 else -1.0
        peak_signed = max((m * sign for _, _, m, _ in samples), default=0.0)
        overshoot = max(0.0, peak_signed - abs(target_rad_s))
        overshoot_pct = (overshoot / max(0.5, abs(target_rad_s))) * 100.0

        rise_t = None
        thr = 0.90 * abs(target_rad_s)
        for t, _, m, _ in samples:
            if m * sign >= thr:
                rise_t = t
                break

        return {
            "ok": len(alerts) == 0,
            "avg": avg,
            "err": err,
            "std": std,
            "rmse": rmse_ss,
            "peak": peak_signed * sign,
            "overshoot": overshoot,
            "overshoot_pct": overshoot_pct,
            "rise_t": rise_t,
            "pwm_avg": pwm_avg,
            "pwm_std": pwm_std,
            "pwm_peak": pwm_peak,
            "n": len(samples),
            "alerts": alerts,
        }

    def auto_tune_wheel(self, w: int, id_info=None, max_iters: int = 6):
        """IMC initialization + tinh chinh vong kin da toc do (+/-8 va +/-14 rad/s)."""
        print(f"\n--- AUTO-TUNE BANH {WHEEL_NAMES[w]} ---")
        if id_info is not None:
            # 2-DOF Model-Reference IMC Init:
            # Feedforward tu vung lam viec (65..170 PWM) -> khong du/thieu luc,
            # cho phep Kp=9..12 va Ki=28..38 khang tai san manh ma overshoot < 5%!
            kff = id_info["kff_fit"]
            mp = int(round(max(16.0, min(55.0, id_info["min_pwm_fit"] * 0.95))))
            tau = id_info["tau"]
            kp = max(8.0, min(13.0, kff * 1.25))
            ki = max(24.0, min(38.0, kff * 4.2))
            kd = max(0.08, min(0.22, kp * 0.012))
            print(f"  [2-DOF IMC Init] Kp={kp:.2f} Ki={ki:.2f} Kd={kd:.3f} Kff={kff:.2f} MinPWM={mp} (tau={tau*1000:.0f}ms)")
        else:
            kp, ki, kd, kff, mp = self.pids[w]
            kp = max(8.0, min(12.0, kp))
            ki = max(24.0, min(38.0, ki))
            kd = max(0.08, min(0.20, kd))

        self.set_wheel_pid(w, kp, ki, kd, kff, mp)
        best_score = 1e9
        best_pid = list(self.pids[w])

        v_hi = 14.0
        if id_info is not None:
            v_cap = min(id_info["max_pos"], id_info["max_neg"]) * 0.72
            v_hi = round(max(10.0, min(16.0, v_cap)), 1)
        v_lo = 6.0

        for it in range(1, max_iters + 1):
            kp, ki, kd, kff, mp = self.pids[w]
            r_lo_p = self.test_single_wheel(w, +v_lo, duration=1.5)
            r_lo_n = self.test_single_wheel(w, -v_lo, duration=1.5)
            r_hi_p = self.test_single_wheel(w, +v_hi, duration=1.5)
            r_hi_n = self.test_single_wheel(w, -v_hi, duration=1.5)

            runs = [r_lo_p, r_lo_n, r_hi_p, r_hi_n]
            if not all(r["ok"] for r in runs):
                print(f"  [LOI] {runs}")
                return False

            err_lo = 0.5 * ((abs(r_lo_p["avg"]) - v_lo) + (abs(r_lo_n["avg"]) - v_lo))
            err_hi = 0.5 * ((abs(r_hi_p["avg"]) - v_hi) + (abs(r_hi_n["avg"]) - v_hi))
            mean_rmse = sum(r["rmse"] for r in runs) / 4.0
            max_over_pct = max(r["overshoot_pct"] for r in runs)
            max_std = max(r["std"] for r in runs)
            max_pwm_std = max(r["pwm_std"] for r in runs)
            rise_list = [r["rise_t"] for r in runs if r["rise_t"] is not None]
            avg_rise = sum(rise_list) / len(rise_list) if rise_list else 1.5

            score = (
                mean_rmse * 5.0
                + max(0.0, max_over_pct - 4.0) * 0.25
                + max_std * 2.0
                + max(0.0, avg_rise - 0.22) * 3.0
                + max(0.0, max_pwm_std - 15.0) * 0.05
            )
            if score < best_score:
                best_score = score
                best_pid = [kp, ki, kd, kff, mp]

            print(
                f"  Lan {it} (Kp={kp:.2f} Ki={ki:.2f} Kd={kd:.3f} Kff={kff:.2f} Min={mp}): "
                f"err@{v_lo:.0f}={err_lo:+.2f} err@{v_hi:.0f}={err_hi:+.2f} | "
                f"RMSE={mean_rmse:.2f} over={max_over_pct:.1f}% rise={avg_rise:.2f}s "
                f"std={max_std:.2f} pwm_std={max_pwm_std:.1f}"
            )

            if (
                mean_rmse <= 0.16
                and abs(err_lo) <= 0.10
                and abs(err_hi) <= 0.15
                and max_over_pct <= 5.0
                and avg_rise <= 0.28
                and max_std <= 0.25
            ):
                print(f"  => DAT CHUAN XUAT SAC cho banh {WHEEL_NAMES[w]}!")
                break

            # Tinh chinh tach biet Kff (do doc toc do cao) & MinPWM (bu vung chet toc do thap)
            if abs(err_hi - err_lo) > 0.10:
                kff -= (err_hi - err_lo) / (v_hi - v_lo) * 1.2
            if abs(err_lo) > 0.10:
                mp = int(round(mp - err_lo * 2.5))

            # Tinh chinh phan ung dong (ca Kp, Ki, Kd)
            if max_over_pct > 7.0:
                ki = max(16.0, ki - 4.0)
                kff -= 0.15
                kd += 0.025
            elif max_over_pct > 4.5:
                ki = max(18.0, ki - 2.0)
                kd += 0.015
            elif avg_rise > 0.28 and max_over_pct < 3.0:
                kp = min(14.0, kp + 0.8)
                ki = min(40.0, ki + 2.5)

            if max_std > 0.30 or max_pwm_std > 18.0:
                kp = max(5.0, kp - 0.8)
                kd = max(0.04, kd - 0.02)

            self.set_wheel_pid(w, kp, ki, kd, kff, mp)

        # Khôi phục bộ tốt nhất tìm được
        self.set_wheel_pid(w, *best_pid)
        print(
            f"  [CHOT {WHEEL_NAMES[w]}] Kp={best_pid[0]:.2f}, Ki={best_pid[1]:.2f}, "
            f"Kd={best_pid[2]:.3f}, Kff={best_pid[3]:.2f}, MinPWM={best_pid[4]} (score={best_score:.2f})"
        )
        return True

    def test_cmd_motion(self, label: str, vx: float, vy: float, w: float, duration: float = 1.8):
        self._drain_input()
        samples = []  # (tgts, meas, pwms)
        t0 = time.monotonic()
        last_ping = -1.0
        while time.monotonic() - t0 < duration:
            now = time.monotonic()
            if now - last_ping >= 0.04:
                self.send(f"CMD,{vx:.3f},{vy:.3f},{w:.3f}")
                last_ping = now
            raw = self._poll_line(0.03)
            if not raw:
                continue
            dt_now = time.monotonic() - t0
            if raw.startswith("PIDDBG,"):
                parsed = self._parse_piddbg(raw)
                if parsed and dt_now >= 0.55:
                    samples.append((parsed[1], parsed[2], parsed[3]))
            elif raw.startswith("STAT,"):
                st = self._parse_stat(raw)
                if st and (st[0] - t0) >= 0.65:
                    exp = [
                        (vx - vy - L_SUM * w) / WHEEL_RADIUS,
                        (vx + vy + L_SUM * w) / WHEEL_RADIUS,
                        (vx + vy - L_SUM * w) / WHEEL_RADIUS,
                        (vx - vy + L_SUM * w) / WHEEL_RADIUS,
                    ]
                    samples.append((exp, st[2], [0, 0, 0, 0]))

        self.send("STOP")
        time.sleep(0.4)

        if not samples:
            print(f"  {label:15s}: KHONG CO DU LIEU")
            return

        avg_tgt = [round(sum(s[0][i] for s in samples) / len(samples), 2) for i in range(4)]
        avg_meas = [round(sum(s[1][i] for s in samples) / len(samples), 2) for i in range(4)]
        rmses = [
            round(math.sqrt(sum((s[1][i] - s[0][i]) ** 2 for s in samples) / len(samples)), 2)
            for i in range(4)
        ]
        avg_pwm = [int(round(sum(s[2][i] for s in samples) / len(samples))) for i in range(4)]
        print(f"  {label:15s} | Dat={avg_tgt} | Thuc={avg_meas} | RMSE={rmses} | PWM={avg_pwm}")


def main():
    parser = argparse.ArgumentParser(
        description="System ID & Auto-Tune PID chuan tung banh (1 kHz) cho Robot Mecanum ESP32"
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Cong Serial ESP32 (mac dinh /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--udp", action="store_true", help="Dung WiFi UDP 192.168.4.1:8888 thay cho USB")
    parser.add_argument("--udp-ip", default="192.168.4.1")
    parser.add_argument("--udp-port", type=int, default=8888)
    parser.add_argument("--identify", action="store_true", help="Chi chay buoc 1: Do dac tinh vong ho 4 motor")
    parser.add_argument("--tune", action="store_true", help="Chay du Buoc 1 (Identify) + Buoc 2 (IMC Auto-Tune) va luu Flash")
    parser.add_argument("--no-identify", action="store_true", help="Bo qua Buoc 1 vong ho khi dung --tune")
    parser.add_argument("--targets", type=float, nargs="+", default=[6.0, -6.0, 12.0, -12.0],
                        help="Cac muc van toc rad/s de kiem thu tung banh")
    parser.add_argument("--with-cmd", action="store_true", help="Chay Buoc 3: Test bam van toc dong hoc 4 banh (TIEN/LUI/TRAI/PHAI/XOAY)")
    parser.add_argument("--check-wheels", action="store_true", help="Quay lan luot FL->FR->RL->RR (+6 rad/s) kiem tra goc & chieu")
    parser.add_argument("--yes", action="store_true", help="Bo qua cau hoi xac nhan nhac xe len khoi san")
    args = parser.parse_args()

    if not args.yes:
        print("=================================================================")
        print("  CANH BAO AN TOAN: Script se quay tung banh xe de do & tune PID!")
        print("  Hay NHAC / KE XE LEN KHOI MAT SAN (4 banh quay tu do) truoc.")
        print("=================================================================")
        ans = input("Ban da ke xe len khoi san chua? Nhan Enter de tiep tuc (Ctrl+C de huy): ")
        _ = ans

    mode = "udp" if args.udp else "serial"
    try:
        tester = Esp32PidTester(mode, args.port, args.baud, args.udp_ip, args.udp_port)
    except Exception as e:
        print(f"Loi ket noi ({mode}): {e}", file=sys.stderr)
        print("Goi y: Hay dung esp32_driver_node.py va dong Serial Monitor Arduino IDE truoc khi chay.", file=sys.stderr)
        sys.exit(1)

    try:
        if not tester.wait_ready(timeout=6.0):
            print("CANH BAO: ESP32 chua phan hoi. Kiem tra ket noi/nguon ESP32.")
            sys.exit(1)

        if args.check_wheels:
            desc = ["TRUOC TRAI (FL)", "TRUOC PHAI (FR)", "SAU TRAI (RL)", "SAU PHAI (RR)"]
            print("\n=== KIEM TRA VI TRI & CHIEU QUAY TIEN TUNG BANH ===")
            for w in range(4):
                input(f"\nNhan Enter de quay thu {WHEEL_NAMES[w]} - {desc[w]} (+6.0 rad/s trong 2s)...")
                res = tester.test_single_wheel(w, +6.0, duration=2.0)
                print(f"  => {WHEEL_NAMES[w]}: avg={res.get('avg', 0):+.2f} rad/s")
            return

        pids = tester.read_pids()
        print("\n=== THONG SO PID HIEN TAI TRONG ESP32 ===")
        for i, p in enumerate(pids):
            print(f"  {WHEEL_NAMES[i]}: Kp={p[0]:.2f}, Ki={p[1]:.2f}, Kd={p[2]:.3f}, Kff={p[3]:.2f}, MinPWM={p[4]}")

        # Bat luong 50Hz PIDDBG (neu firmware moi ho tro)
        piddbg_ok = tester.enable_piddbg(True)
        print(f"\n[Telemetry] Che do 50Hz PIDDBG (co Target/Meas/PWM): {'BAT' if piddbg_ok else 'KHONG HO TRO (dung STAT 20Hz)'}")

        id_results = [None] * 4
        if args.identify or (args.tune and not args.no_identify):
            print("\n=== BUOC 1: NHAN DANG MO HINH DONG CO (VONG HO PWM 1 kHz) ===")
            if not piddbg_ok:
                print("  [LUU Y] Firmware hien tai chua co lenh RAW/PIDDBG moi -> se thu chay RAW va doc STAT.")
            for w in range(4):
                id_results[w] = tester.identify_wheel(w)
            if args.identify and not args.tune:
                return

        if args.tune:
            print("\n=== BUOC 2: AUTO-TUNE PID VONG KIN TUNG BANH (IMC + DA TOC DO) ===")
            for w in range(4):
                tester.auto_tune_wheel(w, id_info=id_results[w], max_iters=6)

            # Dong bo Heading PID len muc hop ly & luu Flash
            tester.send("IMU_PID,3.00,0.12,0.10")
            time.sleep(0.05)
            tester.send("SAVE_PID")
            time.sleep(0.25)

            print("\n=== DA LUU BO PID CHUAN MOI VAO FLASH ESP32 ===")
            for i, p in enumerate(tester.read_pids()):
                print(f"  {WHEEL_NAMES[i]}: Kp={p[0]:.2f}, Ki={p[1]:.2f}, Kd={p[2]:.3f}, Kff={p[3]:.2f}, MinPWM={p[4]}")
            tester.enable_piddbg(True)

        print("\n=== KIEM THU DO BAM VAN TOC TUNG BANH ===")
        for w in range(4):
            for tgt in args.targets:
                res = tester.test_single_wheel(w, tgt, duration=1.6)
                if res["ok"]:
                    rt = f"{res['rise_t']:.2f}s" if res["rise_t"] is not None else "N/A"
                    print(
                        f"  {WHEEL_NAMES[w]} target={tgt:+6.2f} -> "
                        f"avg={res['avg']:+6.2f} (err={res['err']:+.2f}, RMSE={res['rmse']:.2f}), "
                        f"over={res['overshoot_pct']:4.1f}%, rise={rt}, PWM={res['pwm_avg']:+5.0f}"
                    )
                else:
                    print(f"  {WHEEL_NAMES[w]} target={tgt:+6.2f} -> LOI: {res}")

        if args.with_cmd:
            print("\n=== BUOC 3: KIEM THU DONG HOC MECANUM 4 BANH (L_SUM=0.184m, IMU_LOCK=0) ===")
            tester.send("IMU_LOCK,0")
            tester.send("STRAFE_LOCK,0")
            time.sleep(0.08)
            tester.test_cmd_motion("TIEN  vx=+0.30", +0.30, 0.0, 0.0)
            tester.test_cmd_motion("LUI   vx=-0.30", -0.30, 0.0, 0.0)
            tester.test_cmd_motion("TRAI  vy=+0.35", 0.0, +0.35, 0.0)
            tester.test_cmd_motion("PHAI  vy=-0.35", 0.0, -0.35, 0.0)
            tester.test_cmd_motion("XOAY  wz=+1.20", 0.0, 0.0, +1.20)
            tester.send("IMU_LOCK,1")
            tester.send("STRAFE_LOCK,1")
    finally:
        tester.close()


if __name__ == "__main__":
    main()
