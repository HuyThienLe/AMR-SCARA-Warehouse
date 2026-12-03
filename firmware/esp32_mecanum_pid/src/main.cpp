// ============================================================================
//  FIRMWARE ESP32 ROBOT MECANUM 4 BÁNH - PID ĐỘC LẬP TỪNG BÁNH + IMU MPU6050
//  Phần cứng: ESP32 DevKit + 2x L298N + 4x Motor JGA370 Encoder + MPU6050
//  Giao tiếp: ROS 2 Bridge (USB Serial 115200 / WiFi UDP 8888) + Web Tuning UI
// ============================================================================
//  Sơ đồ chân ESP32:
//    L298N #1 (TRÁI) : FL IN3=27 IN4=14 | RL IN1=25 IN2=26
//    L298N #2 (PHẢI) : FR IN1=32 IN2=33 | RR IN3=13 IN4=5
//    Encoder TRÁI    : FL A=18 B=19     | RL A=16 B=17
//    Encoder PHẢI    : FR A=34 B=35     | RR A=23 B=4
//    IMU MPU6050     : SDA=15 SCL=22 (AD0 -> GND -> 0x68)
// ============================================================================

#include "driver/gpio.h"
#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ====================== CẤU HÌNH MẠNG & WATCHDOG ======================
#define USE_AP 1 // 1: ESP32 phát WiFi AP | 0: Kết nối WiFi Router (STA)
const char *AP_SSID = "Robot-ESP32";
const char *AP_PASS = "12345678";
const char *STA_SSID = "TEN_WIFI_NHA";
const char *STA_PASS = "MAT_KHAU";

const uint16_t UDP_PORT = 8888;
const uint32_t CMD_TIMEOUT_MS = 700; // Mất lệnh > 700ms -> phanh an toàn

// ====================== THÔNG SỐ CƠ KHÍ & ENCODER ======================
enum { FL = 0, FR = 1, RL = 2, RR = 3, N = 4 };
const char *NAME[N] = {"FL", "FR", "RL", "RR"};

// Chiều quay động cơ & dấu encoder đã cân chuẩn theo xe thực tế:
//   MOTOR_DIR = {1, -1, 1, -1} (speed > 0 -> bánh quay TIẾN)
//   ENC_SIGN  = {1, -1, 1, -1} (quay TIẾN -> encoder đếm DƯƠNG +)
int8_t MOTOR_DIR[N] = {1, -1, 1, -1};
int8_t ENC_SIGN[N]  = {1, -1, 1, -1};
const float WHEEL_CPR[N] = {893.8f, 900.2f, 897.6f, 897.4f}; // JGA370 1:20.4

int vy_sign = 1; // +1: con lăn chữ X nhìn từ trên xuống (FL \, FR /, RL /, RR \) | -1: chữ O trên đỉnh (FL /, FR \, RL \, RR /)
float STRAFE_GAIN = 1.0f;
int w_sign = 1;

const float WHEEL_RADIUS = 0.034f;    // D=68mm -> r=0.034m
const float HALF_WHEELBASE = 0.054f;  // 108mm / 2
const float HALF_TRACKWIDTH = 0.130f; // 260mm / 2
const float L_SUM = HALF_WHEELBASE + HALF_TRACKWIDTH; // 0.184m
const float MAX_WHEEL_LIN_V = 0.95f;  // ~27.9 rad/s (~267 RPM) — không kìm trần PWM 255 khi đi ngang tải nặng

// ====================== CHÂN GPIO & PWM 1 kHz (tối ưu L298N) ======================
//                         FL  FR  RL  RR
const uint8_t PIN_FWD[N] = {27, 32, 25, 13};
const uint8_t PIN_REV[N] = {14, 33, 26, 5};
const uint8_t ENC_A[N]   = {18, 34, 16, 23};
const uint8_t ENC_B[N]   = {19, 35, 17, 4};

const uint32_t PWM_FREQ = 1000;
const uint8_t PWM_BITS = 8;
const int MAX_PWM_STEP = 50; // Đề-pa nhanh ~0.1s chạm 255 giúp 4 bánh cùng thắng ma sát tĩnh khi đi ngang

#if ESP_ARDUINO_VERSION_MAJOR < 3
const uint8_t CH_FWD[N] = {0, 1, 2, 3};
const uint8_t CH_REV[N] = {4, 5, 6, 7};
#endif

// ====================== CẤU HÌNH IMU MPU6050 ======================
#define SDA_PIN 15
#define SCL_PIN 22
uint8_t MPU_ADDR = 0x68;

const float FS_HZ = 100.0f;
const uint32_t IMU_PERIOD_US = 10000; // 100 Hz
const float FC_ACC_HZ = 10.0f;
const float FC_GYRO_HZ = 20.0f;
const float MAHONY_KP = 2.0f;
const float MAHONY_KI = 0.005f;
const float GYRO_DEADBAND_RADS = 0.002f;
const float ACC_LSB = 16384.0f;
const float GYRO_LSB = 65.5f;
const float SQRT2 = 1.41421356f;

class Butterworth2 {
public:
  void init(float fs, float fc) {
    float k = 2.0f * fs;
    float Wc = k * tanf(PI * fc / fs);
    float D = Wc * Wc + SQRT2 * k * Wc + k * k;
    b0 = Wc * Wc / D;
    b1 = 2.0f * b0;
    b2 = b0;
    a1 = 2.0f * (Wc * Wc - k * k) / D;
    a2 = (Wc * Wc - SQRT2 * k * Wc + k * k) / D;
    primed = false;
  }
  float update(float x) {
    if (!primed) {
      x1 = x2 = y1 = y2 = x;
      primed = true;
    }
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return y;
  }
  void reset() { primed = false; }

private:
  float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  bool primed = false;
};

Butterworth2 fAx, fAy, fAz, fGx, fGy, fGz;

int16_t raw_mpu[7];
float biasGx = 0, biasGy = 0, biasGz = 0;
float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
float eIntX = 0, eIntY = 0, eIntZ = 0;
float rollQ = 0, pitchQ = 0, yawQ = 0;
float Rm[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
uint32_t lastImuUs = 0;
bool imu_connected = false;
bool useButterworth = true;

uint8_t mpu_who = 0x00;
int8_t imu_yaw_sign = 1;
int8_t heading_corr_sign = 1;
bool imu_enabled = true;
bool imu_heading_lock = true;
bool field_oriented_mode = false;

const float DEFAULT_H_KP = 3.5f;
const float DEFAULT_H_KI = 0.15f;
const float DEFAULT_H_KD = 0.12f;
float kp_heading = DEFAULT_H_KP;
float ki_heading = DEFAULT_H_KI;
float kd_heading = DEFAULT_H_KD;
const float MAX_W_CORR = 2.5f;
const float HEADING_DEADBAND_RAD = 0.004f;

float current_yaw = 0.0f;
float current_yaw_deg = 0.0f;
float target_yaw = 0.0f;
float target_yaw_deg = 0.0f;
float heading_err = 0.0f;
float heading_integral = 0.0f;
float home_yaw = 0.0f;
bool heading_locked = false;

// ====================== LỆNH ĐỘNG HỌC & MẠNG ======================
float cmd_vx = 0.0f, cmd_vy = 0.0f, cmd_w = 0.0f;
float tgt_vx = 0.0f, tgt_vy = 0.0f, tgt_w = 0.0f;
const float ACCEL_LIN = 2.5f;
const float ACCEL_ANG = 6.0f;
String ros_source = "";

WebServer server(80);
WiFiUDP udp;
uint32_t lastCmd = 0;
uint32_t lastTunePing = 0;

// ====================== ENCODER & PID TỪNG BÁNH ======================
volatile int32_t cnt[N] = {0, 0, 0, 0};
volatile uint8_t prevSt[N] = {0, 0, 0, 0};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

bool use_pid = true;

// Thông số PID mặc định đã nhận dạng & 2-DOF auto-tune ở 1 kHz: FL (0), FR (1), RL (2), RR (3)
const float DEFAULT_KP[N]  = {10.50f, 10.50f, 10.00f, 10.50f};
const float DEFAULT_KI[N]  = {36.00f, 36.00f, 34.00f, 36.00f};
const float DEFAULT_KD[N]  = {0.120f, 0.120f, 0.120f, 0.120f};
const float DEFAULT_KFF[N] = {8.20f, 7.90f, 7.80f, 8.00f};
const int   DEFAULT_MIN_PWM[N] = {18, 18, 18, 18};

float Kp[N]  = {10.50f, 10.50f, 10.00f, 10.50f};
float Ki[N]  = {36.00f, 36.00f, 34.00f, 36.00f};
float Kd[N]  = {0.120f, 0.120f, 0.120f, 0.120f};
float Kff[N] = {8.20f, 7.90f, 7.80f, 8.00f};
int min_pwm[N] = {18, 18, 18, 18};

float target_speed[N] = {0, 0, 0, 0};
float ref_speed[N] = {0, 0, 0, 0}; // Mô hình tham chiếu 2-DOF (tau=0.105s) triệt vọt lố tích phân
float prev_target_speed[N] = {0, 0, 0, 0};
float measured_speed[N] = {0, 0, 0, 0};
float prev_meas_speed[N] = {0, 0, 0, 0};
float d_filt[N] = {0, 0, 0, 0};
float integral_err[N] = {0, 0, 0, 0};
int last_pwm_out[N] = {0, 0, 0, 0};
int32_t last_cnt[N] = {0, 0, 0, 0};
uint16_t stiction_ms[N] = {0, 0, 0, 0};
int32_t strafe_start_cnt[N] = {0, 0, 0, 0};
uint32_t strafe_start_ms = 0;
uint32_t strafe_kick_until_ms = 0;
bool strafe_kick_armed = true;
bool is_pure_strafing = false;
bool strafe_drift_lock = false; // Mặc định tắt để không giảm lực 2 bánh khi đi ngang (bật bằng STRAFE_LOCK,1 nếu cần)
bool raw_pwm_mode = false;
int raw_pwm_cmd[N] = {0, 0, 0, 0};
bool pid_debug_stream = false;
uint32_t stall_start_ms[N] = {0, 0, 0, 0};
uint32_t pos_fb_ms[N] = {0, 0, 0, 0};

bool is_tuning_mode = false;
int tuning_wheel = 0;
float tuning_target_vel = 0.0f;
bool serial_plot_enabled = false;
bool running = false;

bool step_test_running = false;
uint32_t step_test_start = 0;
float step_target_val = 10.0f;

uint32_t lastPidTime = 0;
uint32_t lastTelemetryTime = 0;
const uint32_t PID_INTERVAL_MS = 20; // 50 Hz

// Forward declarations
void handleRoot();
void handleCmd();
void handleWheel();
void handleStop();
void handleStatus();
void handleReset();
void handleResetWheel();
void handleTogglePattern();
void handleToggleWSign();
void handleFlipFwd();
void handleFlipEnc();
void handleTogglePID();
void handleTuneSet();
void handleTuneStep();
void handleTunePID();
void handleTuneSave();
void handleTuneReset();
void handleGetPids();
void handleTunePlot();
void handleTuneData();
void handleImuToggleLock();
void handleImuToggleField();
void handleImuToggleSign();
void handleImuToggleCorrSign();
void handleImuZero();
void handleImuCalib();
void handleTuneHeadingPID();

// ====================== TIỆN ÍCH GÓC & LƯU FLASH ======================
inline float wrapPi(float a) {
  while (a > PI) a -= 2.0f * PI;
  while (a <= -PI) a += 2.0f * PI;
  return a;
}

void saveVySign() {
  Preferences prefs;
  prefs.begin("robot", false);
  prefs.putChar("vy_sign", (int8_t)vy_sign);
  prefs.end();
}

void saveDirs() {
  Preferences prefs;
  prefs.begin("robot_dir", false);
  prefs.putChar("vy_sign", (int8_t)vy_sign);
  prefs.putChar("w_sign", (int8_t)w_sign);
  prefs.putChar("imu_ys", (int8_t)imu_yaw_sign);
  prefs.putChar("imu_cs", (int8_t)heading_corr_sign);
  for (int i = 0; i < N; i++) {
    prefs.putChar(("md" + String(i)).c_str(), MOTOR_DIR[i]);
    prefs.putChar(("es" + String(i)).c_str(), ENC_SIGN[i]);
  }
  prefs.end();
  Serial.printf("[DIR] Saved MD={%d,%d,%d,%d} ES={%d,%d,%d,%d} vy=%d w=%d imu_ys=%d imu_cs=%d\n",
                MOTOR_DIR[0], MOTOR_DIR[1], MOTOR_DIR[2], MOTOR_DIR[3],
                ENC_SIGN[0], ENC_SIGN[1], ENC_SIGN[2], ENC_SIGN[3],
                vy_sign, w_sign, imu_yaw_sign, heading_corr_sign);
}

void loadDirs() {
  Preferences prefs;
  prefs.begin("robot_dir", true);
  vy_sign = prefs.getChar("vy_sign", vy_sign);
  w_sign  = prefs.getChar("w_sign", w_sign);
  imu_yaw_sign = prefs.getChar("imu_ys", imu_yaw_sign);
  heading_corr_sign = prefs.getChar("imu_cs", heading_corr_sign);
  if (imu_yaw_sign != -1) imu_yaw_sign = 1;
  if (heading_corr_sign != -1) heading_corr_sign = 1;
  for (int i = 0; i < N; i++) {
    MOTOR_DIR[i] = prefs.getChar(("md" + String(i)).c_str(), MOTOR_DIR[i]);
    ENC_SIGN[i]  = prefs.getChar(("es" + String(i)).c_str(), ENC_SIGN[i]);
  }
  prefs.end();
}

void savePidConfig() {
  Preferences prefs;
  prefs.begin("robot_pid", false);
  for (int i = 0; i < N; i++) {
    String idx = String(i);
    prefs.putFloat(("kp" + idx).c_str(), Kp[i]);
    prefs.putFloat(("ki" + idx).c_str(), Ki[i]);
    prefs.putFloat(("kd" + idx).c_str(), Kd[i]);
    prefs.putFloat(("kf" + idx).c_str(), Kff[i]);
    prefs.putInt(("mp" + idx).c_str(), min_pwm[i]);
  }
  prefs.putFloat("h_kp", kp_heading);
  prefs.putFloat("h_ki", ki_heading);
  prefs.putFloat("h_kd", kd_heading);
  prefs.end();
  Serial.println("[PID] Da luu thong so PID 4 banh & IMU vao Flash!");
}

void loadPidConfig() {
  Preferences prefs;
  prefs.begin("robot_pid", true);
  for (int i = 0; i < N; i++) {
    String idx = String(i);
    Kp[i] = prefs.getFloat(("kp" + idx).c_str(), DEFAULT_KP[i]);
    Ki[i] = prefs.getFloat(("ki" + idx).c_str(), DEFAULT_KI[i]);
    Kd[i] = prefs.getFloat(("kd" + idx).c_str(), DEFAULT_KD[i]);
    Kff[i] = prefs.getFloat(("kf" + idx).c_str(), DEFAULT_KFF[i]);
    min_pwm[i] = prefs.getInt(("mp" + idx).c_str(), DEFAULT_MIN_PWM[i]);
  }
  kp_heading = prefs.getFloat("h_kp", DEFAULT_H_KP);
  ki_heading = prefs.getFloat("h_ki", DEFAULT_H_KI);
  kd_heading = prefs.getFloat("h_kd", DEFAULT_H_KD);
  prefs.end();
}

void resetPidConfig() {
  for (int i = 0; i < N; i++) {
    Kp[i] = DEFAULT_KP[i];
    Ki[i] = DEFAULT_KI[i];
    Kd[i] = DEFAULT_KD[i];
    Kff[i] = DEFAULT_KFF[i];
    min_pwm[i] = DEFAULT_MIN_PWM[i];
    integral_err[i] = 0.0f;
    d_filt[i] = 0.0f;
  }
  kp_heading = DEFAULT_H_KP;
  ki_heading = DEFAULT_H_KI;
  kd_heading = DEFAULT_H_KD;
  savePidConfig();
  Serial.println("[PID] Da khoi phuc PID 4 banh ve mac dinh & luu Flash.");
}

// ====================== XUẤT PWM & ĐỌC ENCODER ======================
inline void pwmWrite(uint8_t pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void setMotorDirect(int i, int speed) {
  int s = speed * MOTOR_DIR[i];
  s = constrain(s, -255, 255);
  int f = s > 0 ? s : 0;
  int r = s < 0 ? -s : 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  pwmWrite(PIN_FWD[i], 0, f);
  pwmWrite(PIN_REV[i], 0, r);
#else
  pwmWrite(PIN_FWD[i], CH_FWD[i], f);
  pwmWrite(PIN_REV[i], CH_REV[i], r);
#endif
}

void stopAll() {
  for (int i = 0; i < N; i++) {
    setMotorDirect(i, 0);
    last_pwm_out[i] = 0;
    ref_speed[i] = 0.0f;
    integral_err[i] = 0.0f;
    d_filt[i] = 0.0f;
    stall_start_ms[i] = 0;
    stiction_ms[i] = 0;
  }
  strafe_kick_until_ms = 0;
  strafe_kick_armed = true;
}

void IRAM_ATTR isrEnc(void *arg) {
  int i = (int)(intptr_t)arg;
  uint8_t cur = (gpio_get_level((gpio_num_t)ENC_A[i]) << 1) |
                gpio_get_level((gpio_num_t)ENC_B[i]);
  uint8_t old = prevSt[i];
  if (cur == old) return;
  cnt[i] += QDEC[(old << 2) | cur] * ENC_SIGN[i];
  prevSt[i] = cur;
}

int32_t readCnt(int i) {
  portENTER_CRITICAL(&mux);
  int32_t c = cnt[i];
  portEXIT_CRITICAL(&mux);
  return c;
}

// ====================== IMU MPU6050 ======================
void eulerToQuat(float r, float p, float y) {
  float cr = cosf(r / 2), sr = sinf(r / 2);
  float cp = cosf(p / 2), sp = sinf(p / 2);
  float cy = cosf(y / 2), sy = sinf(y / 2);
  q0 = cr * cp * cy + sr * sp * sy;
  q1 = sr * cp * cy - cr * sp * sy;
  q2 = cr * sp * cy + sr * cp * sy;
  q3 = cr * cp * sy - sr * sp * cy;
}

void quatToRPY(float &r, float &p, float &y) {
  r = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
  float sp = 2.0f * (q0 * q2 - q3 * q1);
  p = asinf(constrain(sp, -1.0f, 1.0f));
  y = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

void mahonyUpdate(float wx, float wy, float wz, float a_x, float a_y, float a_z, float dt) {
  float n = sqrtf(a_x * a_x + a_y * a_y + a_z * a_z);
  if (n > 0.7f && n < 1.3f) {
    a_x /= n;
    a_y /= n;
    a_z /= n;
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    float ex = a_y * vz - a_z * vy;
    float ey = a_z * vx - a_x * vz;
    eIntX += ex * MAHONY_KI * dt;
    eIntY += ey * MAHONY_KI * dt;
    wx += MAHONY_KP * ex + eIntX;
    wy += MAHONY_KP * ey + eIntY;
  }
  wx *= 0.5f * dt;
  wy *= 0.5f * dt;
  wz *= 0.5f * dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * wx - qc * wy - q3 * wz);
  q1 += (qa * wx + qc * wz - q3 * wy);
  q2 += (qa * wy - qb * wz + q3 * wx);
  q3 += (qa * wz + qb * wy - qc * wx);
  float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (qn > 0.0001f) {
    q0 /= qn;
    q1 /= qn;
    q2 /= qn;
    q3 /= qn;
  }
}

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) == 0 &&
      Wire.requestFrom((int)MPU_ADDR, (int)n, (int)true) == n) {
    for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  }
  // Fallback dung STOP truoc khi doc (tuong thich mot so module MPU clone)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n, (int)true) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void recoverI2CBus() {
  // Giai phong SDA neu MPU6050 bi treo giu SDA o muc LOW giua chung
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(10);
  int sda0 = digitalRead(SDA_PIN);
  int scl0 = digitalRead(SCL_PIN);
  if (sda0 == LOW) {
    for (int i = 0; i < 16 && digitalRead(SDA_PIN) == LOW; i++) {
      digitalWrite(SCL_PIN, LOW);
      delayMicroseconds(10);
      digitalWrite(SCL_PIN, HIGH);
      delayMicroseconds(10);
    }
    pinMode(SDA_PIN, OUTPUT);
    digitalWrite(SDA_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(SDA_PIN, HIGH);
    delayMicroseconds(10);
  }
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  Serial.printf("[IMU] I2C recover (truoc=%d/%d, sau=%d/%d)\n",
                sda0, scl0, digitalRead(SDA_PIN), digitalRead(SCL_PIN));
}

bool readAllMPU() {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  for (int i = 0; i < 7; i++) raw_mpu[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}

void resetIMUFilters() {
  fAx.init(FS_HZ, FC_ACC_HZ);
  fAy.init(FS_HZ, FC_ACC_HZ);
  fAz.init(FS_HZ, FC_ACC_HZ);
  fGx.init(FS_HZ, FC_GYRO_HZ);
  fGy.init(FS_HZ, FC_GYRO_HZ);
  fGz.init(FS_HZ, FC_GYRO_HZ);
}

void wakeMPU() {
  mpuWrite(0x6B, 0x00); // Thoat che do Sleep, dung xung noi (tuong thich MPU6050/6500/clone 0x72)
  delay(20);
  mpuWrite(0x6C, 0x00); // Bat tat ca 6 truc Accel + Gyro
  delay(10);
  mpuWrite(0x1A, 0x03); // DLPF ~44Hz
  mpuWrite(0x19, 9);    // Sample rate 100Hz
  mpuWrite(0x1B, 0x08); // Gyro +-500 dps
  mpuWrite(0x1C, 0x00); // Accel +-2g
  delay(20);
}

void calibrateIMU() {
  Serial.println("[IMU] Hieu chuan gyro: DE ROBOT DUNG YEN ~2.5 giay...");
  const int N_SAMPLES = 250;
  bool ok = false;
  for (int attempt = 1; attempt <= 2 && !ok; attempt++) {
    double sx = 0, sy = 0, sz = 0, sa = 0;
    int n = 0;
    int fail_streak = 0;
    uint32_t t_attempt = millis();
    int16_t mn[3] = {32767, 32767, 32767}, mx[3] = {-32768, -32768, -32768};
    for (int i = 0; i < N_SAMPLES; i++) {
      if (millis() - t_attempt > 2500) {
        Serial.println("[IMU] Qua thoi gian doc I2C (2.5s) -> bo qua lan nay!");
        break;
      }
      if (readAllMPU()) {
        fail_streak = 0;
        sa += fabsf((float)raw_mpu[0]) + fabsf((float)raw_mpu[1]) + fabsf((float)raw_mpu[2]);
        sx += raw_mpu[4];
        sy += raw_mpu[5];
        sz += raw_mpu[6];
        n++;
        for (int k = 0; k < 3; k++) {
          mn[k] = min(mn[k], raw_mpu[4 + k]);
          mx[k] = max(mx[k], raw_mpu[4 + k]);
        }
      } else {
        fail_streak++;
        if (fail_streak >= 10) {
          Serial.println("[IMU] Mat I2C lien tiep 10 lan -> ngat hieu chuan som!");
          break;
        }
      }
      delay(5);
    }
    if (n < N_SAMPLES / 2 || sa < 100.0) {
      Serial.printf("[IMU] Lan %d: Sensor chua ra du lieu (n=%d, sa=%.0f) -> danh thuc lai...\n", attempt, n, sa);
      wakeMPU();
      delay(150);
      continue;
    }
    bool steady = (mx[0] - mn[0] < 450) && (mx[1] - mn[1] < 450) && (mx[2] - mn[2] < 450);
    biasGx = sx / n;
    biasGy = sy / n;
    biasGz = sz / n;
    Serial.printf("[IMU] Lan %d: bias %.1f %.1f %.1f (sa=%.0f) | %s\n", attempt, biasGx, biasGy, biasGz,
                  sa / n, steady ? "OK" : "XE DANG RUNG -> thu lai");
    ok = steady;
    if (!ok) delay(300);
  }
  if (!ok) {
    imu_connected = false;
    Serial.println("[IMU] CANH BAO: Khong hieu chuan duoc IMU -> tat tam IMU, van cho phep lai xe bang Encoder!");
  }
  resetIMUFilters();
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Rm[i][j] = (i == j) ? 1.0f : 0.0f;
  q0 = 1; q1 = 0; q2 = 0; q3 = 0;
  rollQ = pitchQ = yawQ = 0;
  current_yaw = current_yaw_deg = 0.0f;
  target_yaw = target_yaw_deg = 0.0f;
  home_yaw = 0.0f;
  heading_err = heading_integral = 0.0f;
  heading_locked = false;
  eIntX = eIntY = eIntZ = 0;
  lastImuUs = micros();
  lastPidTime = millis();
  Serial.println("[IMU] Hieu chuan hoan tat. Yaw = 0.0 deg");
}

void zeroYaw() {
  current_yaw = current_yaw_deg = 0.0f;
  target_yaw = target_yaw_deg = 0.0f;
  home_yaw = 0.0f;
  heading_err = heading_integral = 0.0f;
  heading_locked = false;
  q0 = 1; q1 = 0; q2 = 0; q3 = 0;
  rollQ = pitchQ = yawQ = 0;
  eIntX = eIntY = eIntZ = 0;
  Serial.println("[IMU] Da dat Yaw ve 0");
}

uint8_t imu_err_streak = 0;
uint32_t lastImuRecoverMs = 0;

void setupIMU();

void updateIMU() {
  if (!imu_connected) {
    if (millis() - lastImuRecoverMs > 3000) {
      lastImuRecoverMs = millis();
      Wire.beginTransmission(MPU_ADDR);
      if (Wire.endTransmission() == 0) {
        Serial.println("[IMU] Phat hien MPU da ket noi lai -> khoi tao...");
        setupIMU();
      }
    }
    return;
  }
  uint32_t nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (dt <= 0.0001f) dt = 0.005f;
  if (dt > 0.1f) dt = 0.05f;
  if (!readAllMPU() || (raw_mpu[0] == 0 && raw_mpu[1] == 0 && raw_mpu[2] == 0 && raw_mpu[6] == 0)) {
    imu_err_streak++;
    if (imu_err_streak >= 15 && millis() - lastImuRecoverMs > 1500) {
      lastImuRecoverMs = millis();
      imu_err_streak = 0;
      Serial.println("[IMU] I2C mat phan hoi -> khoi phuc bus Wire & wakeMPU...");
      recoverI2CBus();
      Wire.begin(SDA_PIN, SCL_PIN);
      Wire.setClock(100000);
      Wire.setTimeOut(20);
      wakeMPU();
    }
    return;
  }
  imu_err_streak = 0;

  float rax = raw_mpu[0] / ACC_LSB;
  float ray = raw_mpu[1] / ACC_LSB;
  float raz = raw_mpu[2] / ACC_LSB;
  float rgx = (raw_mpu[4] - biasGx) / GYRO_LSB * DEG_TO_RAD;
  float rgy = (raw_mpu[5] - biasGy) / GYRO_LSB * DEG_TO_RAD;
  float rgz = (raw_mpu[6] - biasGz) / GYRO_LSB * DEG_TO_RAD;

  if (useButterworth) {
    ax = fAx.update(rax); ay = fAy.update(ray); az = fAz.update(raz);
    gx = fGx.update(rgx); gy = fGy.update(rgy); gz = fGz.update(rgz);
  } else {
    ax = rax; ay = ray; az = raz;
    gx = rgx; gy = rgy; gz = rgz;
  }

  if (fabsf(gx) < GYRO_DEADBAND_RADS) gx = 0.0f;
  if (fabsf(gy) < GYRO_DEADBAND_RADS) gy = 0.0f;
  if (fabsf(gz) < GYRO_DEADBAND_RADS) gz = 0.0f;
  gz *= (float)imu_yaw_sign;

  current_yaw = wrapPi(current_yaw + gz * dt);
  current_yaw_deg = current_yaw * RAD_TO_DEG;
  target_yaw_deg = target_yaw * RAD_TO_DEG;
  heading_err = wrapPi(target_yaw - current_yaw);

  mahonyUpdate(gx, gy, gz, ax, ay, az, dt);
  quatToRPY(rollQ, pitchQ, yawQ);
}

void setupIMU() {
  recoverI2CBus();
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000); // 100kHz on dinh hon voi day cam va MPU clone 0x72
  Wire.setTimeOut(20);
  delay(80);

  uint8_t who = 0;
  MPU_ADDR = 0x68;
  if (!mpuRead(0x75, &who, 1) || (who != 0x68 && who != 0x70 && who != 0x72 && who != 0x71 && who != 0x73)) {
    MPU_ADDR = 0x69;
    mpuRead(0x75, &who, 1);
  }
  mpu_who = who;

  if (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x73) {
    imu_connected = true;
    imu_err_streak = 0;
    Serial.printf("[IMU] Tim thay MPU tai 0x%02X (WHO_AM_I=0x%02X)\n", MPU_ADDR, who);
    mpuWrite(0x6B, 0x80);
    delay(150);
    wakeMPU();
    uint8_t pwr = 0xFF;
    mpuRead(0x6B, &pwr, 1);
    Serial.printf("[IMU] PWR_MGMT_1=0x%02X\n", pwr);
    calibrateIMU();
  } else {
    MPU_ADDR = 0x68;
    imu_connected = false;
    Serial.printf("[IMU] CANH BAO: Khong thay MPU6050/6500 (WHO=0x%02X, SDA=%d[%d], SCL=%d[%d]). Chay che do khong IMU.\n",
                  who, SDA_PIN, digitalRead(SDA_PIN), SCL_PIN, digitalRead(SCL_PIN));
  }
}

// ====================== ĐỘNG HỌC MECANUM & PID 4 BÁNH ======================
void computeKinematics(float dt) {
  if (is_tuning_mode || raw_pwm_mode) return;

  if (!running) {
    cmd_vx = cmd_vy = cmd_w = 0.0f;
    tgt_vx = tgt_vy = tgt_w = 0.0f;
  } else {
    float dv = ACCEL_LIN * dt;
    float dw = ACCEL_ANG * dt;

    if (fabsf(tgt_vx) < 0.005f || (tgt_vx * cmd_vx < 0.0f)) cmd_vx = 0.0f;
    else cmd_vx += constrain(tgt_vx - cmd_vx, -dv, dv);

    if (fabsf(tgt_vy) < 0.005f || (tgt_vy * cmd_vy < 0.0f)) {
      cmd_vy = 0.0f;
      strafe_kick_until_ms = 0;
      strafe_kick_armed = true;
    } else if (fabsf(cmd_vy) < 0.01f && fabsf(tgt_vy) >= 0.10f) {
      // Nhảy đề-pa ngay lập tức khi bắt đầu đi ngang + kích xung phá ma sát tĩnh 200ms đồng loạt 4 bánh
      cmd_vy = (tgt_vy > 0.0f) ? min(tgt_vy, 0.55f) : max(tgt_vy, -0.55f);
      if (strafe_kick_armed) {
        strafe_kick_until_ms = millis() + 200;
        strafe_kick_armed = false;
      }
    } else {
      cmd_vy += constrain(tgt_vy - cmd_vy, -dv, dv);
    }

    if (fabsf(tgt_w) < 0.005f || (tgt_w * cmd_w < 0.0f)) cmd_w = 0.0f;
    else cmd_w += constrain(tgt_w - cmd_w, -dw, dw);
  }

  if (!running || (fabsf(cmd_vx) < 0.005f && fabsf(cmd_vy) < 0.005f &&
                   fabsf(cmd_w) < 0.005f && fabsf(tgt_vx) < 0.005f &&
                   fabsf(tgt_vy) < 0.005f && fabsf(tgt_w) < 0.005f)) {
    heading_integral = 0.0f;
    heading_locked = false;
    is_pure_strafing = false;
    strafe_kick_until_ms = 0;
    strafe_kick_armed = true;
    for (int i = 0; i < N; i++) target_speed[i] = 0.0f;
    return;
  }

  float vx_used = cmd_vx;
  float vy_used = cmd_vy;
  float w_used = cmd_w;

  // Khóa cân bằng xung dọc khi đi ngang thuần túy (chờ 150ms đề-pa, giới hạn tối đa 25% |vy| để không triệt lực bánh)
  bool want_pure_strafe = (strafe_drift_lock && !field_oriented_mode && fabsf(tgt_vx) < 0.005f &&
                           fabsf(tgt_vy) > 0.01f && fabsf(tgt_w) < 0.05f);
  if (want_pure_strafe) {
    if (!is_pure_strafing || (tgt_vy * vy_used <= 0.0f)) {
      for (int i = 0; i < N; i++) strafe_start_cnt[i] = readCnt(i);
      strafe_start_ms = millis();
      is_pure_strafing = true;
    }
    if (millis() - strafe_start_ms >= 150) {
      float sum_dtheta = 0.0f, sum_omega = 0.0f;
      for (int i = 0; i < N; i++) {
        int32_t dc = readCnt(i) - strafe_start_cnt[i];
        sum_dtheta += (float)dc * (2.0f * PI / WHEEL_CPR[i]);
        sum_omega += measured_speed[i];
      }
      float drift_x = (WHEEL_RADIUS * 0.25f) * sum_dtheta;
      float vel_x = (WHEEL_RADIUS * 0.25f) * sum_omega;
      float max_vx_corr = min(0.18f, 0.25f * fabsf(vy_used));
      vx_used = constrain(-2.5f * drift_x - 0.35f * vel_x, -max_vx_corr, max_vx_corr);
    } else {
      vx_used = 0.0f;
    }
  } else {
    is_pure_strafing = false;
  }

  // Lái Field-Oriented (nếu bật)
  if (field_oriented_mode && imu_connected) {
    float rel_yaw = wrapPi(current_yaw - home_yaw) * (float)heading_corr_sign;
    float cos_a = cosf(rel_yaw), sin_a = sinf(rel_yaw);
    float nx = vx_used * cos_a + vy_used * sin_a;
    float ny = -vx_used * sin_a + vy_used * cos_a;
    vx_used = nx;
    vy_used = ny;
  }

  // Khóa góc Heading Lock khi chạy thẳng / ngang / xiên với wz == 0
  if (imu_enabled && imu_heading_lock && imu_connected) {
    if (fabsf(cmd_w) > 0.05f) {
      target_yaw = current_yaw;
      heading_integral = 0.0f;
      heading_locked = false;
      w_used = cmd_w;
    } else {
      if (!heading_locked) {
        target_yaw = current_yaw;
        heading_integral = 0.0f;
        heading_locked = true;
      }
      heading_err = wrapPi(target_yaw - current_yaw);
      float eff_err = (fabsf(heading_err) < HEADING_DEADBAND_RAD) ? 0.0f : heading_err;
      if (fabsf(eff_err) > 0.0f) {
        heading_integral = constrain(heading_integral + eff_err * dt, -0.4f, 0.4f);
      } else {
        heading_integral *= 0.95f;
      }
      float w_corr = ((kp_heading * eff_err) + (ki_heading * heading_integral) - (kd_heading * gz)) *
                     (float)heading_corr_sign;
      float lin_v = sqrtf(vx_used * vx_used + vy_used * vy_used);
      float max_w_allowed = MAX_W_CORR;
      if (lin_v > 0.03f) {
        // Không để L_SUM * w_corr vượt quá 45% lin_v -> tránh đảo chiều / xóa tích phân 2 bánh khi đi ngang
        max_w_allowed = max(0.25f, min(MAX_W_CORR, (lin_v / L_SUM) * 0.45f));
      }
      w_used = constrain(w_corr, -max_w_allowed, max_w_allowed);
    }
  } else {
    heading_locked = false;
    heading_integral = 0.0f;
    w_used = cmd_w;
  }

  // Động học ngược Mecanum -> vận tốc góc đặt cho từng bánh (rad/s)
  vy_used *= STRAFE_GAIN * (float)vy_sign;
  w_used *= (float)w_sign;

  float v[N];
  v[FL] = vx_used - vy_used - (L_SUM * w_used);
  v[FR] = vx_used + vy_used + (L_SUM * w_used);
  v[RL] = vx_used + vy_used - (L_SUM * w_used);
  v[RR] = vx_used - vy_used + (L_SUM * w_used);

  float vmax = 0.0f;
  for (int i = 0; i < N; i++) vmax = max(vmax, fabsf(v[i]));
  if (vmax > MAX_WHEEL_LIN_V) {
    float k = MAX_WHEEL_LIN_V / vmax;
    for (int i = 0; i < N; i++) v[i] *= k;
  }

  for (int i = 0; i < N; i++) {
    target_speed[i] = use_pid ? (v[i] / WHEEL_RADIUS)
                              : constrain((v[i] / MAX_WHEEL_LIN_V) * 255.0f, -255.0f, 255.0f);
  }
}

void updatePID() {
  uint32_t now = millis();
  if (lastPidTime == 0) {
    lastPidTime = now;
    for (int i = 0; i < N; i++) last_cnt[i] = readCnt(i);
    return;
  }
  uint32_t dt_ms = now - lastPidTime;
  if (dt_ms < PID_INTERVAL_MS) return;
  lastPidTime = now;
  float dt = constrain((float)dt_ms / 1000.0f, 0.005f, 0.06f);

  computeKinematics(dt);

  for (int i = 0; i < N; i++) {
    int32_t current_c = readCnt(i);
    int32_t delta_c = current_c - last_cnt[i];
    last_cnt[i] = current_c;

    float raw_omega = ((float)delta_c / dt) * (2.0f * PI / WHEEL_CPR[i]);
    measured_speed[i] = 0.45f * measured_speed[i] + 0.55f * raw_omega;
    if (delta_c == 0 && fabsf(measured_speed[i]) < 0.12f) {
      measured_speed[i] = 0.0f;
    }

    if (raw_pwm_mode) {
      int spd = constrain(raw_pwm_cmd[i], -255, 255);
      last_pwm_out[i] = spd;
      setMotorDirect(i, spd);
      prev_meas_speed[i] = measured_speed[i];
      continue;
    }

    if (!use_pid) {
      int spd = (int)target_speed[i];
      if (spd > 0) spd = map(spd, 1, 255, min_pwm[i], 255);
      else if (spd < 0) spd = map(spd, -255, -1, -255, -min_pwm[i]);
      last_pwm_out[i] = spd;
      setMotorDirect(i, spd);
      prev_meas_speed[i] = measured_speed[i];
      continue;
    }

    // Dừng hoàn toàn nếu setpoint ~ 0
    if (fabsf(target_speed[i]) < 0.05f) {
      ref_speed[i] = 0.0f;
      integral_err[i] = 0.0f;
      d_filt[i] = 0.0f;
      last_pwm_out[i] = 0;
      prev_target_speed[i] = 0.0f;
      prev_meas_speed[i] = measured_speed[i];
      stall_start_ms[i] = 0;
      stiction_ms[i] = 0;
      setMotorDirect(i, 0);
      continue;
    }

    // Xóa tích phân & mô hình tham chiếu khi bánh đảo chiều đột ngột
    if (target_speed[i] * prev_target_speed[i] < 0.0f) {
      ref_speed[i] = 0.0f;
      integral_err[i] = 0.0f;
      d_filt[i] = 0.0f;
      last_pwm_out[i] = 0;
      stiction_ms[i] = 0;
    }
    prev_target_speed[i] = target_speed[i];

    // 2-DOF Model-Reference PID:
    // - Feedforward dùng trực tiếp target_speed (nghịch đảo động học bậc 1 của motor tau ~ 0.11s)
    // - Sai số hồi tiếp dùng ref_speed (lọc bậc 1 tau_m = 0.105s) -> triệt vọt lố tích phân,
    //   cho phép đặt Kp/Ki cao để kháng tải sàn cực tốt mà không bị vọt lố!
    const float TAU_REF_MODEL = 0.105f;
    ref_speed[i] += (dt / (TAU_REF_MODEL + dt)) * (target_speed[i] - ref_speed[i]);
    float err = ref_speed[i] - measured_speed[i];

    // Thành phần D tính trên vận tốc đo (Derivative-on-Measurement) + LPF -> không giật khi nhảy bước
    float raw_d = (measured_speed[i] - prev_meas_speed[i]) / dt;
    prev_meas_speed[i] = measured_speed[i];
    d_filt[i] = 0.55f * d_filt[i] + 0.45f * raw_d;

    float ff = target_speed[i] * Kff[i];
    // Bù ma sát con lăn khi đi ngang: đi thẳng giữ nguyên min_pwm (~17), đi ngang tự cộng thêm ~95 PWM
    // để bánh không bị hụt lực sau pha đề-pa (không ảnh hưởng chế độ tuning hay đi thẳng W/S/Q/E)
    float strafe_ratio = 0.0f;
    if (!is_tuning_mode && fabsf(cmd_vy) > 0.05f) {
      strafe_ratio = fabsf(cmd_vy) / (fabsf(cmd_vx) + fabsf(cmd_vy) + 0.01f);
    }
    float eff_min_pwm = (float)min_pwm[i] + 95.0f * strafe_ratio;
    float db = (target_speed[i] > 0.0f) ? eff_min_pwm : -eff_min_pwm;

    float p_term = Kp[i] * err;
    float i_term = Ki[i] * integral_err[i];
    float d_term = -Kd[i] * d_filt[i];
    float pre_out = ff + db + p_term + i_term + d_term;

    // Anti-windup có điều kiện + tăng tốc phá ma sát tĩnh CHỈ KHI bánh thực sự bị kẹt >= 80ms
    bool sat_high = (pre_out >= 255.0f && err > 0.0f);
    bool sat_low  = (pre_out <= -255.0f && err < 0.0f);
    if (fabsf(target_speed[i]) > 1.5f && fabsf(measured_speed[i]) < 0.8f) {
      if (stiction_ms[i] < 1000) stiction_ms[i] += (uint16_t)dt_ms;
    } else {
      stiction_ms[i] = 0;
    }
    float i_boost = (stiction_ms[i] >= 80) ? 2.5f : 1.0f;
    if (!sat_high && !sat_low) {
      integral_err[i] = constrain(integral_err[i] + err * dt * i_boost, -45.0f, 45.0f);
    }

    float out = ff + db + p_term + (Ki[i] * integral_err[i]) + d_term;
    int pwm_target = constrain((int)roundf(out), -255, 255);

    // Xung phá ma sát tĩnh 200ms đầu khi bắt đầu đi ngang: xuất thẳng ±255 đồng loạt 4 bánh
    // (giống hệt bản test đi ngang max) cho tới khi bánh đạt >= 85% tốc độ đặt rồi chuyển mượt sang 2-DOF PID
    bool kick_active = (!is_tuning_mode && !raw_pwm_mode && strafe_kick_until_ms != 0 &&
                        (int32_t)(strafe_kick_until_ms - now) > 0);
    float tgt_sgn = (target_speed[i] > 0.0f) ? 1.0f : -1.0f;
    if (kick_active && fabsf(target_speed[i]) > 2.0f &&
        (measured_speed[i] * tgt_sgn) < 0.85f * fabsf(target_speed[i])) {
      last_pwm_out[i] = (target_speed[i] > 0.0f) ? 255 : -255;
      ref_speed[i] = measured_speed[i];
    } else {
      // Slew-Rate Limiter mượt PWM tránh trượt con lăn Mecanum
      if (pwm_target > last_pwm_out[i] + MAX_PWM_STEP) {
        last_pwm_out[i] += MAX_PWM_STEP;
      } else if (pwm_target < last_pwm_out[i] - MAX_PWM_STEP) {
        last_pwm_out[i] -= MAX_PWM_STEP;
      } else {
        last_pwm_out[i] = pwm_target;
      }
    }
    setMotorDirect(i, last_pwm_out[i]);

    // Cảnh báo kẹt bánh / đứt dây encoder (PWM cao mà xung đứng im > 1s)
    if (abs(last_pwm_out[i]) >= 180 && delta_c == 0) {
      if (stall_start_ms[i] == 0) stall_start_ms[i] = now;
      else if (now - stall_start_ms[i] > 1000) {
        stall_start_ms[i] = now;
        Serial.printf("[WARN] Banh %s PWM=%d nhung Encoder=0! Kiem tra day/nguon.\n",
                      NAME[i], last_pwm_out[i]);
      }
    } else {
      stall_start_ms[i] = 0;
    }

    // Chống vọt ngược do ngược dấu Encoder thật sự (chỉ ngắt motor khi đang tune,
    // không cắt điện oan khi bánh bị sàn đẩy trượt nhẹ lúc đi ngang!)
    if (abs(last_pwm_out[i]) >= 180 && (target_speed[i] * measured_speed[i] < 0.0f) &&
        fabsf(measured_speed[i]) > 4.0f) {
      if (pos_fb_ms[i] == 0) pos_fb_ms[i] = now;
      else if (now - pos_fb_ms[i] > 1000) {
        pos_fb_ms[i] = 0;
        if (is_tuning_mode) {
          integral_err[i] = 0.0f;
          last_pwm_out[i] = 0;
          setMotorDirect(i, 0);
        }
        Serial.printf("[ALERT] Banh %s quay nguoc (tgt=%.1f meas=%.1f)! Kiem tra encoder/tai.\n",
                      NAME[i], target_speed[i], measured_speed[i]);
      }
    } else {
      pos_fb_ms[i] = 0;
    }
  }

  if (strafe_kick_until_ms != 0 && (int32_t)(strafe_kick_until_ms - now) <= 0) {
    strafe_kick_until_ms = 0;
  }

  if (pid_debug_stream) {
    Serial.printf("PIDDBG,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d\n",
                  (unsigned long)now,
                  target_speed[0], target_speed[1], target_speed[2], target_speed[3],
                  measured_speed[0], measured_speed[1], measured_speed[2], measured_speed[3],
                  last_pwm_out[0], last_pwm_out[1], last_pwm_out[2], last_pwm_out[3]);
  }
}

void setRosCmd(float vx, float vy, float w) {
  bool was_stopped = !running || (fabsf(tgt_vx) < 0.005f && fabsf(tgt_vy) < 0.005f && fabsf(tgt_w) < 0.005f);
  if (was_stopped) {
    heading_locked = false;
    heading_integral = 0.0f;
    is_pure_strafing = false;
  }
  tgt_vx = vx;
  tgt_vy = vy;
  tgt_w = w;
}

void drive(float vx, float vy, float w, int pwm) {
  float max_lin_v = MAX_WHEEL_LIN_V * ((float)pwm / 255.0f);
  setRosCmd(vx * max_lin_v, vy * max_lin_v, w * (max_lin_v / L_SUM));
}

// ====================== GIAO DIỆN WEB ESP32 ======================
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Robot Mecanum - PID Từng Bánh</title>
<style>
:root{--bg:#0f172a;--card:#1e293b;--border:#334155;--accent:#38bdf8;--green:#4ade80;--amber:#fbbf24;--red:#f87171;--txt:#f8fafc;--muted:#94a3b8}
body{font-family:system-ui,-apple-system,sans-serif;margin:0;padding:12px;background:var(--bg);color:var(--txt);-webkit-user-select:none;user-select:none;touch-action:manipulation}
h2{margin:4px 0 6px;font-size:18px;text-align:center;color:var(--accent)}
.tabs{display:flex;gap:6px;max-width:400px;margin:0 auto 10px;background:var(--card);padding:4px;border-radius:10px;border:1px solid var(--border)}
.tab-btn{flex:1;padding:8px 0;font-size:12px;font-weight:600;border:0;border-radius:6px;background:transparent;color:var(--muted);cursor:pointer}
.tab-btn.active{background:var(--accent);color:#0f172a}
.tab-content{display:none;max-width:400px;margin:0 auto}
.tab-content.active{display:block}
.tag{display:inline-block;padding:3px 8px;border-radius:12px;font-size:11px;background:var(--card);color:var(--muted);margin-bottom:8px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:10px}
.row{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-bottom:10px}
.w{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:6px}
button{padding:14px 0;font-size:20px;border:0;border-radius:10px;background:var(--card);color:var(--accent);box-shadow:0 3px 5px rgba(0,0,0,0.3);touch-action:none;cursor:pointer}
button:active,button.on{background:#0284c7;color:#fff}
.stop{background:var(--red);color:#fff}
.small{padding:10px 0;font-size:13px;font-weight:600}
.box{margin-bottom:10px;padding:12px;background:var(--card);border-radius:10px;font-size:13px;border:1px solid var(--border)}
input[type=range]{width:100%;accent-color:var(--accent);margin:6px 0}
input[type=number]{width:66px;background:#0f172a;border:1px solid var(--border);color:var(--txt);padding:4px 6px;border-radius:6px;font-family:monospace;font-size:13px}
code{color:var(--accent);font-weight:bold;font-family:monospace}
.badge{padding:2px 6px;border-radius:6px;font-size:11px;background:#334155}
.flex{display:flex;justify-content:space-between;align-items:center}
.btn-toggle{padding:6px 10px;font-size:12px;border-radius:6px;background:#334155;color:var(--txt);cursor:pointer;border:0}
.btn-action{padding:8px 10px;font-size:12px;font-weight:600;border-radius:6px;border:0;cursor:pointer}
.wheel-sel{display:grid;grid-template-columns:repeat(5,1fr);gap:5px;margin-bottom:10px}
.wheel-sel button{padding:8px 0;font-size:12px;font-weight:bold;border-radius:6px;border:1px solid var(--border)}
.wheel-sel button.sel{background:var(--accent);color:#0f172a;border-color:var(--accent)}
.stat-pill{background:#0f172a;border:1px solid var(--border);padding:6px 8px;border-radius:6px;font-size:11px;margin-bottom:6px;display:flex;justify-content:space-between}
canvas{background:#0f172a;border-radius:8px;border:1px solid var(--border);display:block;width:100%;height:175px}
.pid-row{display:grid;grid-template-columns:54px 1fr 66px;gap:8px;align-items:center;margin:4px 0;font-size:12px}
.quick-btns{display:grid;grid-template-columns:repeat(6,1fr);gap:4px;margin:6px 0}
.quick-btns button{padding:6px 0;font-size:11px;border-radius:6px;background:#334155;color:#f8fafc}
</style></head><body>

<h2>🤖 Robot Mecanum ESP32 - PID Từng Bánh</h2>
<div style="text-align:center"><span class="tag" id="status-tag">Đang kết nối...</span></div>

<div class="tabs">
  <button class="tab-btn active" onclick="switchTab(0)">🕹️ Điều Khiển</button>
  <button class="tab-btn" onclick="switchTab(1)">📈 PID Từng Bánh</button>
  <button class="tab-btn" onclick="switchTab(2)">🎯 Đo CPR</button>
</div>

<div class="tab-content active" id="tab0">
  <div class="grid" id="dpad"></div>
  <div class="row" id="rot"></div>
  <div class="box">
    <div class="flex"><span>Tốc độ: <b id="pv">130</b> / 255</span><span class="badge" id="mode-badge">PID: BẬT</span></div>
    <input id="pwm" type="range" min="40" max="255" value="130">
  </div>
  <div class="box" style="border:1px solid #0284c7">
    <div class="flex"><span><b>🧭 IMU & Heading Lock</b></span><span class="badge" id="imu-status-badge">IMU</span></div>
    <div style="font-size:12px;margin:6px 0">
      Yaw: <b id="dsp-yaw">0.0°</b> | Target: <b id="dsp-target-yaw">0.0°</b> | Gz: <span id="dsp-gz">0.00</span> rad/s
    </div>
    <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px">
      <button class="btn-toggle" id="btn-imu-lock" onclick="toggleImuLock()">🧭 Bù Góc: BẬT</button>
      <button class="btn-toggle" onclick="zeroYaw()">🎯 Đặt Yaw = 0°</button>
      <button class="btn-toggle" onclick="calibIMU()">⚖️ Calib Gyro</button>
      <button class="btn-toggle" onclick="togglePID()">⚙️ Bật/Tắt PID</button>
    </div>
  </div>
  <div class="box">Thử PID từng bánh (nhấn giữ):
    <div class="w" id="wf"></div><div class="w" id="wb"></div>
    <div style="display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px;margin-top:8px">
      <button class="btn-toggle" onclick="flipFwd()">⇄ Đảo Tiến/Lùi</button>
      <button class="btn-toggle" onclick="flipVy()">⇄ Đổi Trái/Phải</button>
      <button class="btn-toggle" onclick="flipW()">⇄ Đổi Xoay</button>
    </div>
  </div>
  <div class="box">
    <div class="flex"><span><b>Encoder & Vận tốc (rad/s)</b></span><button class="btn-toggle" onclick="fetch('/reset')">Reset</button></div>
    <div style="margin-top:6px;font-size:12px;line-height:1.6">
      FL: <code id="c0">0</code> (<span id="s0">0.0</span>) | FR: <code id="c1">0</code> (<span id="s1">0.0</span>)<br>
      RL: <code id="c2">0</code> (<span id="s2">0.0</span>) | RR: <code id="c3">0</code> (<span id="s3">0.0</span>)
    </div>
  </div>
</div>

<div class="tab-content" id="tab1">
  <div class="box" style="padding:10px">
    <div class="flex" style="margin-bottom:8px">
      <span><b>Chọn bánh:</b></span>
      <span class="badge" style="background:#0284c7;color:#fff" id="tune-wheel-name">BÁNH FL</span>
    </div>
    <div class="wheel-sel">
      <button class="sel" onclick="selTuneWheel(0)" id="tw0">FL</button>
      <button onclick="selTuneWheel(1)" id="tw1">FR</button>
      <button onclick="selTuneWheel(2)" id="tw2">RL</button>
      <button onclick="selTuneWheel(3)" id="tw3">RR</button>
      <button onclick="selTuneWheel(4)" id="tw4">ALL</button>
    </div>
    <canvas id="pidCanvas" width="376" height="175"></canvas>
    <div class="stat-pill" style="margin-top:8px">
      <span>Đặt: <b id="dsp-target" style="color:var(--green)">0.0</b></span>
      <span>Đo: <b id="dsp-meas" style="color:var(--accent)">0.0</b> rad/s</span>
      <span>PWM: <b id="dsp-pwm" style="color:var(--amber)">0</b></span>
    </div>
  </div>

  <div class="box">
    <div class="flex">
      <span><b>Setpoint:</b> <code id="vel-txt">0.0 rad/s</code></span>
      <button class="btn-action" style="background:var(--red);color:#fff" onclick="stopTune()">🛑 Dừng</button>
    </div>
    <input type="range" id="vel-slider" min="-20" max="20" step="0.5" value="0" oninput="onVelSlider(this.value)">
    <div class="quick-btns">
      <button onclick="setTuneVel(0)">0</button>
      <button onclick="setTuneVel(5)">5</button>
      <button onclick="setTuneVel(8)">8</button>
      <button onclick="setTuneVel(10)">10</button>
      <button onclick="setTuneVel(14)">14</button>
      <button onclick="setTuneVel(17)">17</button>
    </div>
    <button class="btn-action" style="background:var(--accent);color:#0f172a;width:100%;margin-top:6px" onclick="runStepTest()">
      ⚡ Test Bước Nhảy (Step 0 ➔ 10 rad/s)
    </button>
  </div>

  <div class="box">
    <div class="flex" style="margin-bottom:6px">
      <span><b>PID bánh <span id="pid-target-wheel">FL</span>:</b></span>
      <span class="badge" id="pid-live-badge" style="background:#10b981;color:#0f172a">⚡ Live</span>
    </div>
    <div class="pid-row"><span>Kp:</span><input type="range" id="kp-slide" min="0" max="25" step="0.1" oninput="syncPID('kp',this.value)"><input type="number" id="kp-num" step="0.1" onchange="syncPID('kp',this.value)"></div>
    <div class="pid-row"><span>Ki:</span><input type="range" id="ki-slide" min="0" max="25" step="0.1" oninput="syncPID('ki',this.value)"><input type="number" id="ki-num" step="0.1" onchange="syncPID('ki',this.value)"></div>
    <div class="pid-row"><span>Kd:</span><input type="range" id="kd-slide" min="0" max="1.0" step="0.01" oninput="syncPID('kd',this.value)"><input type="number" id="kd-num" step="0.01" onchange="syncPID('kd',this.value)"></div>
    <div class="pid-row"><span>Kff:</span><input type="range" id="kff-slide" min="0" max="15" step="0.1" oninput="syncPID('kff',this.value)"><input type="number" id="kff-num" step="0.1" onchange="syncPID('kff',this.value)"></div>
    <div class="pid-row"><span>MinPWM:</span><input type="range" id="mp-slide" min="0" max="100" step="1" oninput="syncPID('mp',this.value)"><input type="number" id="mp-num" step="1" onchange="syncPID('mp',this.value)"></div>

    <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:8px">
      <button class="btn-action" style="background:var(--green);color:#0f172a" onclick="saveFlash()">💾 Lưu Vào Flash</button>
      <button class="btn-action" style="background:#475569;color:#fff" onclick="resetFlash()">↺ Mặc Định</button>
    </div>
  </div>
</div>

<div class="tab-content" id="tab2">
  <div class="box">
    <b>Đo xung 1 vòng (CPR)</b>
    <div style="display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:8px 0">
      <button class="btn-toggle" onclick="selCalibWheel(0)" id="wb0">FL</button>
      <button class="btn-toggle" onclick="selCalibWheel(1)" id="wb1">FR</button>
      <button class="btn-toggle" onclick="selCalibWheel(2)" id="wb2">RL</button>
      <button class="btn-toggle" onclick="selCalibWheel(3)" id="wb3">RR</button>
    </div>
    <div style="text-align:center;font-size:24px;margin:8px 0"><b id="calib-val">0</b> ticks</div>
    <button class="btn-toggle" style="width:100%" onclick="fetch('/reset_wheel?i='+calibWheel)">Reset Bánh Này</button>
  </div>
</div>

<script>
const $=id=>document.getElementById(id);
let activeTab=0, timer=null, targetTuneWheel=0, calibWheel=0, pollBusy=false;
let pidConfig=[
  {kp:5.5,ki:12.0,kd:0.12,kff:5.8,mp:36},
  {kp:5.5,ki:12.0,kd:0.12,kff:5.8,mp:36},
  {kp:5.5,ki:12.0,kd:0.12,kff:5.8,mp:36},
  {kp:5.5,ki:12.0,kd:0.12,kff:5.8,mp:36}
];

function loadFromEsp(){
  fetch('/get_pids').then(r=>r.json()).then(d=>{
    if(d.wheels && d.wheels.length===4){
      pidConfig=d.wheels;
      loadWheelPIDUI(targetTuneWheel===4?0:targetTuneWheel);
    }
  }).catch(()=>{});
}

function switchTab(idx){
  activeTab=idx;
  document.querySelectorAll('.tab-btn').forEach((b,i)=>b.classList.toggle('active',i===idx));
  document.querySelectorAll('.tab-content').forEach((c,i)=>c.classList.toggle('active',i===idx));
  if(idx===1) loadWheelPIDUI(targetTuneWheel===4?0:targetTuneWheel);
}

const pwm=$('pwm'); pwm.oninput=()=>$('pv').textContent=pwm.value;
function hold(el,urlFn){
  let busy=false;
  const go=()=>{ if(busy) return; busy=true; fetch(urlFn(),{keepalive:true}).catch(()=>{}).finally(()=>{busy=false;}); };
  el.addEventListener('pointerdown',e=>{e.preventDefault();go();clearInterval(timer);timer=setInterval(go,100);});
  const up=()=>{clearInterval(timer);timer=null;fetch('/stop').catch(()=>{});};
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>el.addEventListener(ev,up));
}

[['↖',1,1,0],['↑',1,0,0],['↗',1,-1,0],['←',0,1,0],['■',0,0,0],['→',0,-1,0],['↙',-1,1,0],['↓',-1,0,0],['↘',-1,-1,0]].forEach(([t,a,b,c])=>{
  const el=document.createElement('button');el.textContent=t;
  if(t==='■'){el.className='stop';el.onclick=()=>fetch('/stop');}
  else hold(el,()=>`/cmd?vx=${a}&vy=${b}&w=${c}&pwm=${pwm.value}`);
  $('dpad').appendChild(el);
});
[['⟲ Xoay trái',1],['Xoay phải ⟳',-1]].forEach(([t,w])=>{
  const el=document.createElement('button');el.textContent=t;el.className='small';
  hold(el,()=>`/cmd?vx=0&vy=0&w=${w}&pwm=${pwm.value}`);
  $('rot').appendChild(el);
});
['FL','FR','RL','RR'].forEach((n,i)=>{
  [['wf',1,'▲'],['wb',-1,'▼']].forEach(([box,d,s])=>{
    const el=document.createElement('button');el.textContent=n+' '+s;el.className='small';
    hold(el,()=>`/wheel?i=${i}&d=${d}&pwm=${pwm.value}`);
    $(box).appendChild(el);
  });
});

function togglePID(){ fetch('/toggle_pid').then(r=>r.json()).then(j=>{$('mode-badge').textContent=j.pid?'PID: BẬT':'PID: TẮT';}); }
function flipFwd(){ fetch('/flip_fwd').then(()=>alert('Đã đảo chiều Tiến/Lùi + Encoder và lưu Flash!')); }
function flipVy(){ fetch('/toggle_pattern').then(r=>r.json()).then(j=>alert('Đã đổi chiều Trái/Phải (vy_sign='+j.vy_sign+')')); }
function flipW(){ fetch('/toggle_w_sign').then(r=>r.json()).then(j=>alert('Đã đổi chiều Xoay (w_sign='+j.w_sign+')')); }
function toggleImuLock(){ fetch('/imu_toggle_lock').then(r=>r.json()).then(j=>{$('btn-imu-lock').textContent=j.lock?'🧭 Bù Góc: BẬT':'🧭 Bù Góc: TẮT';}); }
function zeroYaw(){ fetch('/imu_zero'); }
function calibIMU(){ if(confirm('Để robot đứng yên 3 giây?')) fetch('/imu_calib'); }

function selTuneWheel(i){
  targetTuneWheel=i;
  for(let k=0;k<5;k++) $('tw'+k).classList.toggle('sel',k===i);
  $('tune-wheel-name').textContent=['BÁNH FL','BÁNH FR','BÁNH RL','BÁNH RR','TẤT CẢ 4 BÁNH'][i];
  $('pid-target-wheel').textContent=(i===4)?'ALL':['FL','FR','RL','RR'][i];
  loadWheelPIDUI(i===4?0:i);
  const v=parseFloat($('vel-slider').value)||0;
  if(v!==0) setTuneVel(v);
}
function loadWheelPIDUI(w){
  const c=pidConfig[w];
  $('kp-slide').value=c.kp; $('kp-num').value=c.kp;
  $('ki-slide').value=c.ki; $('ki-num').value=c.ki;
  $('kd-slide').value=c.kd; $('kd-num').value=c.kd;
  $('kff-slide').value=c.kff; $('kff-num').value=c.kff;
  $('mp-slide').value=c.mp; $('mp-num').value=c.mp;
}
let pidTimer=null;
function syncPID(p,v){
  v=parseFloat(v); if(isNaN(v)) return;
  $(p+'-slide').value=v; $(p+'-num').value=v;
  const w=(targetTuneWheel===4)?0:targetTuneWheel;
  pidConfig[w][p]=v;
  clearTimeout(pidTimer);
  pidTimer=setTimeout(()=>{
    const c=pidConfig[w];
    fetch(`/tune_pid?w=${targetTuneWheel}&kp=${c.kp}&ki=${c.ki}&kd=${c.kd}&kff=${c.kff}&min_pwm=${c.mp}`)
      .then(()=>{$('pid-live-badge').textContent='✓ Đã nạp RAM';});
  },100);
}
function saveFlash(){
  fetch('/tune_save').then(()=>{$('pid-live-badge').textContent='💾 Đã lưu Flash';});
}
function resetFlash(){
  if(confirm('Khôi phục PID 4 bánh về mặc định?'))
    fetch('/tune_reset').then(()=>loadFromEsp());
}
let velTimer=null;
function onVelSlider(v){
  $('vel-txt').textContent=v+' rad/s';
  clearTimeout(velTimer);
  velTimer=setTimeout(()=>setTuneVel(parseFloat(v)),100);
}
function setTuneVel(v){
  $('vel-slider').value=v; $('vel-txt').textContent=v+' rad/s';
  fetch(`/tune_set?w=${targetTuneWheel}&v=${v}`).catch(()=>{});
}
function stopTune(){ setTuneVel(0); fetch('/stop'); }
function runStepTest(){ fetch(`/tune_step?w=${targetTuneWheel}&v=10.0`).then(()=>{chartData=[];}); }
function selCalibWheel(i){ calibWheel=i; fetch('/reset_wheel?i='+i); }

const canvas=$('pidCanvas'), ctx=canvas.getContext('2d');
let chartData=[];
function drawChart(){
  const w=canvas.width, h=canvas.height;
  ctx.clearRect(0,0,w,h);
  let yMin=-1, yMax=20;
  chartData.forEach(d=>{ yMax=Math.max(yMax,d.target+2,d.meas+2); yMin=Math.min(yMin,d.target-2,d.meas-2); });
  const toY=v=>h-10-((v-yMin)/(yMax-yMin))*(h-20);
  ctx.strokeStyle='#334155'; ctx.beginPath(); ctx.moveTo(0,toY(0)); ctx.lineTo(w,toY(0)); ctx.stroke();
  if(chartData.length<2) return;
  const dx=w/119;
  [['target','#4ade80'],['meas','#38bdf8']].forEach(([k,col])=>{
    ctx.beginPath(); ctx.strokeStyle=col; ctx.lineWidth=2;
    chartData.forEach((d,i)=>{ const x=i*dx, y=toY(d[k]); i?ctx.lineTo(x,y):ctx.moveTo(x,y); });
    ctx.stroke();
  });
}

setInterval(()=>{
  if(pollBusy||timer!==null) return;
  pollBusy=true;
  fetch('/tune_data').then(r=>r.json()).then(j=>{
    if(j.c){ j.c.forEach((v,i)=>$('c'+i).textContent=v); j.s.forEach((v,i)=>$('s'+i).textContent=v.toFixed(1)); }
    $('status-tag').textContent=(j.ros==='Serial'||j.ros==='UDP')?'ROS 2 ('+j.ros+')':'WiFi Ready';
    $('calib-val').textContent=j.c?j.c[calibWheel]:0;
    const cw=(targetTuneWheel===4)?0:targetTuneWheel;
    const tgt=j.targets?j.targets[cw]:0, meas=j.s?j.s[cw]:0;
    $('dsp-target').textContent=tgt.toFixed(1); $('dsp-meas').textContent=meas.toFixed(1);
    $('dsp-pwm').textContent=j.pwms?j.pwms[cw]:0;
    $('dsp-yaw').textContent=(j.yaw||0).toFixed(1)+'°';
    $('dsp-target-yaw').textContent=(j.target_yaw||0).toFixed(1)+'°';
    $('dsp-gz').textContent=(j.gz||0).toFixed(2);
    chartData.push({target:tgt, meas:meas});
    if(chartData.length>120) chartData.shift();
    if(activeTab===1) drawChart();
  }).catch(()=>{}).finally(()=>{pollBusy=false;});
}, 150);

loadFromEsp();
switchTab(0);
</script></body></html>
)rawliteral";

// ====================== HTTP HANDLERS ======================
void handleRoot() { server.send_P(200, "text/html; charset=utf-8", PAGE); }

void handleCmd() {
  float vx = server.arg("vx").toFloat();
  float vy = server.arg("vy").toFloat();
  float w  = server.arg("w").toFloat();
  int pwm  = constrain(server.arg("pwm").toInt(), 0, 255);
  drive(vx, vy, w, pwm);
  lastCmd = millis();
  running = true;
  ros_source = "Web";
  is_tuning_mode = false;
  raw_pwm_mode = false;
  server.send(200, "text/plain", "ok");
}

void handleWheel() {
  int i = constrain(server.arg("i").toInt(), 0, N - 1);
  int d = server.arg("d").toInt() >= 0 ? 1 : -1;
  int pwm = constrain(server.arg("pwm").toInt(), 0, 255);

  for (int k = 0; k < N; k++) target_speed[k] = 0.0f;
  target_speed[i] = use_pid ? (d * ((float)pwm / 255.0f) * 17.6f) : (d * pwm);

  is_tuning_mode = true; // Giữ không cho computeKinematics ghi đè khi test từng bánh
  lastCmd = millis();
  lastTunePing = millis();
  running = true;
  ros_source = "Web";
  server.send(200, "text/plain", "ok");
}

void handleStop() {
  cmd_vx = cmd_vy = cmd_w = 0.0f;
  tgt_vx = tgt_vy = tgt_w = 0.0f;
  stopAll();
  running = false;
  is_tuning_mode = false;
  raw_pwm_mode = false;
  step_test_running = false;
  heading_integral = 0.0f;
  heading_locked = false;
  for (int i = 0; i < N; i++) { target_speed[i] = 0.0f; raw_pwm_cmd[i] = 0; }
  server.send(200, "text/plain", "stopped");
}

void handleTuneSet() {
  int w = constrain(server.arg("w").toInt(), 0, 4);
  float v = server.arg("v").toFloat();
  tuning_wheel = w;
  tuning_target_vel = v;
  is_tuning_mode = (fabsf(v) > 0.05f);
  step_test_running = false;

  if (w == 4) {
    for (int i = 0; i < N; i++) target_speed[i] = v;
  } else {
    for (int i = 0; i < N; i++) target_speed[i] = (i == w) ? v : 0.0f;
  }
  lastCmd = lastTunePing = millis();
  running = is_tuning_mode;
  if (!running) stopAll();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTuneStep() {
  int w = constrain(server.arg("w").toInt(), 0, 4);
  float v = server.hasArg("v") ? server.arg("v").toFloat() : 10.0f;
  tuning_wheel = w;
  step_target_val = v;
  step_test_running = true;
  step_test_start = millis();
  is_tuning_mode = true;
  lastCmd = lastTunePing = millis();
  running = true;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTunePID() {
  int w = constrain(server.arg("w").toInt(), 0, 4);
  float p = server.arg("kp").toFloat();
  float iv = server.arg("ki").toFloat();
  float d = server.arg("kd").toFloat();
  float ff = server.arg("kff").toFloat();
  int mp = server.arg("min_pwm").toInt();

  if (w >= 0 && w < N) {
    Kp[w] = p; Ki[w] = iv; Kd[w] = d; Kff[w] = ff; min_pwm[w] = mp;
  } else {
    for (int i = 0; i < N; i++) {
      Kp[i] = p; Ki[i] = iv; Kd[i] = d; Kff[i] = ff; min_pwm[i] = mp;
    }
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTuneSave() {
  savePidConfig();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTuneReset() {
  resetPidConfig();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleGetPids() {
  String j = "{\"wheels\":[";
  for (int i = 0; i < N; i++) {
    j += "{\"kp\":" + String(Kp[i], 2) + ",\"ki\":" + String(Ki[i], 2) +
         ",\"kd\":" + String(Kd[i], 3) + ",\"kff\":" + String(Kff[i], 2) +
         ",\"mp\":" + String(min_pwm[i]) + "}";
    if (i < N - 1) j += ",";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleTunePlot() {
  serial_plot_enabled = (server.arg("en").toInt() == 1);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTuneData() {
  if (is_tuning_mode) lastTunePing = millis();
  String j = "{\"c\":[";
  for (int i = 0; i < N; i++) { j += readCnt(i); if (i < N - 1) j += ","; }
  j += "],\"s\":[";
  for (int i = 0; i < N; i++) { j += String(measured_speed[i], 2); if (i < N - 1) j += ","; }
  j += "],\"targets\":[";
  for (int i = 0; i < N; i++) { j += String(target_speed[i], 2); if (i < N - 1) j += ","; }
  j += "],\"pwms\":[";
  for (int i = 0; i < N; i++) { j += last_pwm_out[i]; if (i < N - 1) j += ","; }
  j += "],\"vy_sign\":" + String(vy_sign);
  j += ",\"pid\":" + String(use_pid ? "true" : "false");
  j += ",\"ros\":\"" + ros_source + "\"";
  j += ",\"yaw\":" + String(current_yaw_deg, 1);
  j += ",\"target_yaw\":" + String(target_yaw_deg, 1);
  j += ",\"gz\":" + String(gz, 2);
  j += ",\"imu_lock\":" + String(imu_heading_lock ? "true" : "false");
  j += ",\"imu_ok\":" + String(imu_connected ? "true" : "false") + "}";
  server.send(200, "application/json", j);
}

void handleStatus() { handleTuneData(); }

void handleReset() {
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < N; i++) { cnt[i] = 0; last_cnt[i] = 0; }
  portEXIT_CRITICAL(&mux);
  server.send(200, "text/plain", "ok");
}

void handleResetWheel() {
  int i = constrain(server.arg("i").toInt(), 0, N - 1);
  portENTER_CRITICAL(&mux);
  cnt[i] = 0; last_cnt[i] = 0;
  portEXIT_CRITICAL(&mux);
  server.send(200, "text/plain", "ok");
}

void handleTogglePattern() {
  vy_sign = (vy_sign == -1) ? 1 : -1;
  saveDirs();
  server.send(200, "application/json", "{\"vy_sign\":" + String(vy_sign) + "}");
}

void handleToggleWSign() {
  w_sign = (w_sign == -1) ? 1 : -1;
  saveDirs();
  server.send(200, "application/json", "{\"w_sign\":" + String(w_sign) + "}");
}

void handleFlipFwd() {
  for (int i = 0; i < N; i++) {
    MOTOR_DIR[i] = -MOTOR_DIR[i];
    ENC_SIGN[i]  = -ENC_SIGN[i];
  }
  saveDirs();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleFlipEnc() {
  int i = constrain(server.arg("i").toInt(), 0, N - 1);
  ENC_SIGN[i] = -ENC_SIGN[i];
  saveDirs();
  server.send(200, "application/json", "{\"ok\":true,\"wheel\":" + String(i) + ",\"enc_sign\":" + String(ENC_SIGN[i]) + "}");
}

void handleTogglePID() {
  use_pid = !use_pid;
  for (int i = 0; i < N; i++) { integral_err[i] = 0.0f; d_filt[i] = 0.0f; }
  server.send(200, "application/json", "{\"pid\":" + String(use_pid ? "true" : "false") + "}");
}

void handleImuToggleLock() {
  imu_heading_lock = !imu_heading_lock;
  heading_integral = 0.0f;
  heading_locked = false;
  server.send(200, "application/json", "{\"ok\":true,\"lock\":" + String(imu_heading_lock ? "true" : "false") + "}");
}

void handleImuToggleField() {
  field_oriented_mode = !field_oriented_mode;
  home_yaw = current_yaw;
  server.send(200, "application/json", "{\"ok\":true,\"field\":" + String(field_oriented_mode ? "true" : "false") + "}");
}

void handleImuToggleSign() {
  imu_yaw_sign = (imu_yaw_sign == 1) ? -1 : 1;
  saveDirs();
  zeroYaw();
  server.send(200, "application/json", "{\"ok\":true,\"sign\":" + String(imu_yaw_sign) + "}");
}

void handleImuToggleCorrSign() {
  heading_corr_sign = (heading_corr_sign == 1) ? -1 : 1;
  heading_integral = 0.0f;
  saveDirs();
  server.send(200, "application/json", "{\"ok\":true,\"corr_sign\":" + String(heading_corr_sign) + "}");
}

void handleImuZero() { zeroYaw(); server.send(200, "application/json", "{\"ok\":true}"); }

void handleImuCalib() {
  stopAll();
  running = false;
  cmd_vx = cmd_vy = cmd_w = 0.0f;
  for (int i = 0; i < N; i++) target_speed[i] = 0.0f;
  calibrateIMU();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTuneHeadingPID() {
  if (server.hasArg("kp")) kp_heading = server.arg("kp").toFloat();
  if (server.hasArg("ki")) ki_heading = server.arg("ki").toFloat();
  if (server.hasArg("kd")) kd_heading = server.arg("kd").toFloat();
  server.send(200, "application/json", "{\"ok\":true}");
}

// ====================== GIAO THỨC SERIAL / UDP ROS 2 ======================
void processRosCommand(String cmd, const char *source) {
  cmd.trim();
  if (cmd.startsWith("CMD,") || cmd.startsWith("cmd,")) {
    int c1 = cmd.indexOf(',', 4);
    int c2 = cmd.indexOf(',', c1 + 1);
    if (c1 > 0 && c2 > 0) {
      float vx = cmd.substring(4, c1).toFloat();
      float vy = cmd.substring(c1 + 1, c2).toFloat();
      float w  = cmd.substring(c2 + 1).toFloat();
      setRosCmd(vx, vy, w);
      lastCmd = millis();
      running = true;
      ros_source = source;
      is_tuning_mode = false;
      raw_pwm_mode = false;
    }
  } else if (cmd.startsWith("RAW,") || cmd.startsWith("raw,")) {
    int c1 = cmd.indexOf(',', 4);
    if (c1 > 0) {
      String w_str = cmd.substring(4, c1);
      int pwm = constrain(cmd.substring(c1 + 1).toInt(), -255, 255);
      int w = 0;
      if (w_str.equalsIgnoreCase("FL") || w_str == "0") w = 0;
      else if (w_str.equalsIgnoreCase("FR") || w_str == "1") w = 1;
      else if (w_str.equalsIgnoreCase("RL") || w_str == "2") w = 2;
      else if (w_str.equalsIgnoreCase("RR") || w_str == "3") w = 3;
      else if (w_str.equalsIgnoreCase("ALL") || w_str == "4") w = 4;

      raw_pwm_mode = (pwm != 0);
      is_tuning_mode = raw_pwm_mode;
      step_test_running = false;
      for (int i = 0; i < N; i++) {
        raw_pwm_cmd[i] = (w == 4 || i == w) ? pwm : 0;
        target_speed[i] = 0.0f;
      }
      lastCmd = lastTunePing = millis();
      running = raw_pwm_mode;
      if (!running) stopAll();
    }
  } else if (cmd.startsWith("TUNE,") || cmd.startsWith("tune,")) {
    int c1 = cmd.indexOf(',', 5);
    if (c1 > 0) {
      String w_str = cmd.substring(5, c1);
      float vel = cmd.substring(c1 + 1).toFloat();
      int w = 0;
      if (w_str.equalsIgnoreCase("FL") || w_str == "0") w = 0;
      else if (w_str.equalsIgnoreCase("FR") || w_str == "1") w = 1;
      else if (w_str.equalsIgnoreCase("RL") || w_str == "2") w = 2;
      else if (w_str.equalsIgnoreCase("RR") || w_str == "3") w = 3;
      else if (w_str.equalsIgnoreCase("ALL") || w_str == "4") w = 4;

      tuning_wheel = w;
      tuning_target_vel = vel;
      raw_pwm_mode = false;
      is_tuning_mode = (fabsf(vel) > 0.05f);
      step_test_running = false;
      for (int i = 0; i < N; i++) target_speed[i] = (w == 4 || i == w) ? vel : 0.0f;
      lastCmd = lastTunePing = millis();
      running = is_tuning_mode;
      if (!running) stopAll();
      if (!pid_debug_stream) {
        Serial.printf("[TUNE] %s -> %.2f rad/s\n", (w == 4) ? "ALL" : NAME[w], vel);
      }
    }
  } else if (cmd.startsWith("STEP,") || cmd.startsWith("step,")) {
    int c1 = cmd.indexOf(',', 5);
    int w = (c1 > 0) ? cmd.substring(5, c1).toInt() : 0;
    float vel = (c1 > 0) ? cmd.substring(c1 + 1).toFloat() : cmd.substring(5).toFloat();
    tuning_wheel = constrain(w, 0, 4);
    step_target_val = vel;
    step_test_running = true;
    step_test_start = millis();
    is_tuning_mode = true;
    lastCmd = lastTunePing = millis();
    running = true;
  } else if (cmd.startsWith("PID,") || cmd.startsWith("pid,")) {
    char buf[128];
    cmd.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, ",");
    tok = strtok(NULL, ",");
    int w = tok ? atoi(tok) : 0;
    tok = strtok(NULL, ","); float p  = tok ? atof(tok) : Kp[0];
    tok = strtok(NULL, ","); float iv = tok ? atof(tok) : Ki[0];
    tok = strtok(NULL, ","); float d  = tok ? atof(tok) : Kd[0];
    tok = strtok(NULL, ","); float ff = tok ? atof(tok) : Kff[0];
    tok = strtok(NULL, ","); int mp   = tok ? atoi(tok) : min_pwm[0];

    if (w >= 0 && w < N) {
      Kp[w] = p; Ki[w] = iv; Kd[w] = d; Kff[w] = ff; min_pwm[w] = mp;
      Serial.printf("[PID] %s -> Kp=%.2f Ki=%.2f Kd=%.3f Kff=%.2f Min=%d\n", NAME[w], p, iv, d, ff, mp);
    } else if (w == 4) {
      for (int i = 0; i < N; i++) { Kp[i] = p; Ki[i] = iv; Kd[i] = d; Kff[i] = ff; min_pwm[i] = mp; }
      Serial.printf("[PID] ALL -> Kp=%.2f Ki=%.2f Kd=%.3f Kff=%.2f Min=%d\n", p, iv, d, ff, mp);
    }
  } else if (cmd.equalsIgnoreCase("SAVE_PID")) {
    savePidConfig();
  } else if (cmd.equalsIgnoreCase("RESET_PID")) {
    resetPidConfig();
  } else if (cmd.equalsIgnoreCase("GET_PID")) {
    for (int i = 0; i < N; i++) {
      Serial.printf("[PID] %s: Kp=%.2f Ki=%.2f Kd=%.3f Kff=%.2f MinPWM=%d\n",
                    NAME[i], Kp[i], Ki[i], Kd[i], Kff[i], min_pwm[i]);
    }
  } else if (cmd.startsWith("PLOT,") || cmd.startsWith("plot,")) {
    serial_plot_enabled = (cmd.substring(5).toInt() == 1);
  } else if (cmd.startsWith("PIDDBG,") || cmd.startsWith("piddbg,")) {
    pid_debug_stream = (cmd.substring(7).toInt() == 1);
  } else if (cmd.startsWith("PID_ON,") || cmd.startsWith("pid_on,")) {
    use_pid = (cmd.substring(7).toInt() == 1);
    for (int i = 0; i < N; i++) { integral_err[i] = 0.0f; d_filt[i] = 0.0f; }
    Serial.printf("[PID] use_pid=%d\n", use_pid ? 1 : 0);
  } else if (cmd.startsWith("STRAFE_LOCK,") || cmd.startsWith("strafe_lock,")) {
    strafe_drift_lock = (cmd.substring(12).toInt() == 1);
    is_pure_strafing = false;
    Serial.printf("[DIR] strafe_drift_lock=%d\n", strafe_drift_lock ? 1 : 0);
  } else if (cmd.startsWith("STOP") || cmd == "S") {
    stopAll();
    running = false;
    is_tuning_mode = false;
    raw_pwm_mode = false;
    step_test_running = false;
    for (int i = 0; i < N; i++) { target_speed[i] = 0.0f; raw_pwm_cmd[i] = 0; }
  } else if (cmd.startsWith("RESET") || cmd == "R") {
    portENTER_CRITICAL(&mux);
    for (int i = 0; i < N; i++) { cnt[i] = 0; last_cnt[i] = 0; }
    portEXIT_CRITICAL(&mux);
  } else if (cmd.startsWith("SET_VY,")) {
    vy_sign = cmd.substring(7).toInt() >= 0 ? 1 : -1;
    saveDirs();
  } else if (cmd.equalsIgnoreCase("FLIP_FWD")) {
    for (int i = 0; i < N; i++) { MOTOR_DIR[i] = -MOTOR_DIR[i]; ENC_SIGN[i] = -ENC_SIGN[i]; }
    saveDirs();
  } else if (cmd.equalsIgnoreCase("FLIP_W")) {
    w_sign = -w_sign;
    saveDirs();
  } else if (cmd.startsWith("FLIP_ENC,")) {
    int i = constrain(cmd.substring(9).toInt(), 0, N - 1);
    ENC_SIGN[i] = -ENC_SIGN[i];
    saveDirs();
  } else if (cmd.startsWith("FLIP_MOT,")) {
    int i = constrain(cmd.substring(9).toInt(), 0, N - 1);
    MOTOR_DIR[i] = -MOTOR_DIR[i];
    saveDirs();
  } else if (cmd.startsWith("ZERO_YAW") || cmd == "Z" || cmd == "z") {
    zeroYaw();
  } else if (cmd.startsWith("CALIB_IMU") || cmd == "B" || cmd == "b") {
    stopAll();
    running = false;
    cmd_vx = cmd_vy = cmd_w = 0.0f;
    for (int i = 0; i < N; i++) target_speed[i] = 0.0f;
    if (!imu_connected) setupIMU();
    else calibrateIMU();
  } else if (cmd.startsWith("IMU_LOCK,")) {
    imu_heading_lock = (cmd.substring(9).toInt() == 1);
    heading_integral = 0.0f;
    heading_locked = false;
    Serial.printf("[IMU] imu_heading_lock=%d\n", imu_heading_lock ? 1 : 0);
  } else if (cmd.startsWith("IMU_SIGN,")) {
    String arg = cmd.substring(9);
    arg.trim();
    if (arg.equalsIgnoreCase("FLIP")) imu_yaw_sign = (imu_yaw_sign == 1) ? -1 : 1;
    else imu_yaw_sign = (arg.toInt() < 0) ? -1 : 1;
    saveDirs();
    zeroYaw();
    Serial.printf("[IMU] imu_yaw_sign=%d\n", imu_yaw_sign);
  } else if (cmd.startsWith("IMU_CORR,")) {
    String arg = cmd.substring(9);
    arg.trim();
    if (arg.equalsIgnoreCase("FLIP")) heading_corr_sign = (heading_corr_sign == 1) ? -1 : 1;
    else heading_corr_sign = (arg.toInt() < 0) ? -1 : 1;
    heading_integral = 0.0f;
    saveDirs();
    Serial.printf("[IMU] heading_corr_sign=%d\n", heading_corr_sign);
  } else if (cmd.equalsIgnoreCase("IMU_STAT")) {
    Serial.printf("[IMU_STAT] ok=%d who=0x%02X lock=%d yaw_sign=%d corr_sign=%d yaw=%.1fdeg gz=%.3f kp=%.2f ki=%.2f kd=%.2f\n",
                  imu_connected ? 1 : 0, mpu_who, imu_heading_lock ? 1 : 0,
                  imu_yaw_sign, heading_corr_sign, current_yaw_deg, gz,
                  kp_heading, ki_heading, kd_heading);
  } else if (cmd.startsWith("IMU_FIELD,")) {
    field_oriented_mode = (cmd.substring(10).toInt() == 1);
    home_yaw = current_yaw;
  } else if (cmd.startsWith("IMU_PID,")) {
    char buf[64];
    cmd.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, ",");
    tok = strtok(NULL, ","); if (tok) kp_heading = atof(tok);
    tok = strtok(NULL, ","); if (tok) ki_heading = atof(tok);
    tok = strtok(NULL, ","); if (tok) kd_heading = atof(tok);
  }
}

void sendTelemetrySerial() {
  Serial.printf("STAT,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f\n",
                readCnt(FL), readCnt(FR), readCnt(RL), readCnt(RR),
                measured_speed[FL], measured_speed[FR], measured_speed[RL], measured_speed[RR],
                current_yaw, gz);
}

void sendSerialPlotterData() {
  if (tuning_wheel < 4) {
    int w = tuning_wheel;
    Serial.printf("Target:%.2f,Meas:%.2f\n", target_speed[w], measured_speed[w]);
  } else {
    Serial.printf("Target:%.2f,FL:%.2f,FR:%.2f,RL:%.2f,RR:%.2f\n",
                  target_speed[0], measured_speed[0], measured_speed[1],
                  measured_speed[2], measured_speed[3]);
  }
}

void handleSerialRos() {
  static char sBuf[128];
  static uint8_t sIdx = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (sIdx > 0) {
        sBuf[sIdx] = '\0';
        processRosCommand(String(sBuf), "Serial");
        sIdx = 0;
      }
    } else if (sIdx < sizeof(sBuf) - 1) {
      sBuf[sIdx++] = c;
    }
  }
}

void handleUdpRos() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    char buf[128];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      processRosCommand(String(buf), "UDP");
      char resp[128];
      snprintf(resp, sizeof(resp),
               "STAT,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f\n",
               readCnt(FL), readCnt(FR), readCnt(RL), readCnt(RR),
               measured_speed[FL], measured_speed[FR], measured_speed[RL], measured_speed[RR],
               current_yaw, gz);
      udp.beginPacket(udp.remoteIP(), udp.remotePort());
      udp.write((const uint8_t *)resp, strlen(resp));
      udp.endPacket();
    }
  }
}

void setupWifi() {
#if USE_AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.printf("[WiFi] AP: %s | IP: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(300);
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }
#endif
  udp.begin(UDP_PORT);
}

// ====================== SETUP & LOOP ======================
void setup() {
  Serial.begin(115200);
  delay(300);

  Preferences prefs;
  prefs.begin("robot", true);
  vy_sign = prefs.getChar("vy_sign", vy_sign);
  prefs.end();

  loadDirs();
  loadPidConfig();

  for (int i = 0; i < N; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_FWD[i], PWM_FREQ, PWM_BITS);
    ledcAttach(PIN_REV[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(CH_FWD[i], PWM_FREQ, PWM_BITS);
    ledcSetup(CH_REV[i], PWM_FREQ, PWM_BITS);
    ledcAttachPin(PIN_FWD[i], CH_FWD[i]);
    ledcAttachPin(PIN_REV[i], CH_REV[i]);
#endif
    pinMode(ENC_A[i], ENC_A[i] >= 34 ? INPUT : INPUT_PULLUP);
    pinMode(ENC_B[i], ENC_B[i] >= 34 ? INPUT : INPUT_PULLUP);
    prevSt[i] = (gpio_get_level((gpio_num_t)ENC_A[i]) << 1) |
                gpio_get_level((gpio_num_t)ENC_B[i]);
    attachInterruptArg(ENC_A[i], isrEnc, (void *)(intptr_t)i, CHANGE);
    attachInterruptArg(ENC_B[i], isrEnc, (void *)(intptr_t)i, CHANGE);
  }
  stopAll();

  setupIMU();
  setupWifi();

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/wheel", handleWheel);
  server.on("/stop", handleStop);
  server.on("/status", handleStatus);
  server.on("/reset", handleReset);
  server.on("/reset_wheel", handleResetWheel);
  server.on("/toggle_pattern", handleTogglePattern);
  server.on("/toggle_w_sign", handleToggleWSign);
  server.on("/flip_fwd", handleFlipFwd);
  server.on("/flip_enc", handleFlipEnc);
  server.on("/toggle_pid", handleTogglePID);
  server.on("/tune_set", handleTuneSet);
  server.on("/tune_step", handleTuneStep);
  server.on("/tune_pid", handleTunePID);
  server.on("/tune_save", handleTuneSave);
  server.on("/tune_reset", handleTuneReset);
  server.on("/get_pids", handleGetPids);
  server.on("/tune_plot", handleTunePlot);
  server.on("/tune_data", handleTuneData);
  server.on("/imu_toggle_lock", handleImuToggleLock);
  server.on("/imu_toggle_field", handleImuToggleField);
  server.on("/imu_toggle_sign", handleImuToggleSign);
  server.on("/imu_toggle_corr_sign", handleImuToggleCorrSign);
  server.on("/imu_zero", handleImuZero);
  server.on("/imu_calib", handleImuCalib);
  server.on("/tune_heading_pid", handleTuneHeadingPID);

  WiFi.setSleep(false);
  server.begin();
  lastPidTime = millis();
  Serial.println("[READY] ESP32 Robot Mecanum PID 4 Banh san sang!");
}

void loop() {
  server.handleClient();
  handleSerialRos();
  handleUdpRos();

  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastImuUs) >= IMU_PERIOD_US) {
    updateIMU();
  }

  if (step_test_running) {
    uint32_t elapsed = millis() - step_test_start;
    if (elapsed < 800) tuning_target_vel = 0.0f;
    else if (elapsed < 3800) tuning_target_vel = step_target_val;
    else {
      tuning_target_vel = 0.0f;
      step_test_running = false;
      is_tuning_mode = false;
      running = false;
      stopAll();
    }
    for (int i = 0; i < N; i++) {
      target_speed[i] = (tuning_wheel == 4 || i == tuning_wheel) ? tuning_target_vel : 0.0f;
    }
    lastCmd = lastTunePing = millis();
    running = (tuning_target_vel > 0.05f);
  }

  if (millis() - lastPidTime >= PID_INTERVAL_MS) {
    updatePID();
  }

  if (millis() - lastTelemetryTime >= 50) {
    lastTelemetryTime = millis();
    if (!pid_debug_stream) {
      if (serial_plot_enabled) sendSerialPlotterData();
      else sendTelemetrySerial();
    }
  }

  if (running) {
    if (is_tuning_mode) {
      if (!step_test_running && millis() - lastTunePing > 5000) {
        stopAll();
        running = false;
        is_tuning_mode = false;
        raw_pwm_mode = false;
        for (int i = 0; i < N; i++) { target_speed[i] = 0.0f; raw_pwm_cmd[i] = 0; }
      }
    } else if (millis() - lastCmd > CMD_TIMEOUT_MS) {
      stopAll();
      running = false;
      cmd_vx = cmd_vy = cmd_w = 0.0f;
      tgt_vx = tgt_vy = tgt_w = 0.0f;
      for (int i = 0; i < N; i++) target_speed[i] = 0.0f;
      heading_integral = 0.0f;
      heading_locked = false;
      ros_source = "";
    }
  }
}

