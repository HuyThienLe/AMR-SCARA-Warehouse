/**
 * @file    scara_ramps16.ino
 * @brief   Bo dieu khien robot SCARA 3 bac tu do (X, Y: khop quay; Z: tinh tien)
 * @board   Arduino Mega 2560 + RAMPS 1.5 / 1.6 + TMC2209/2226 (STEP/DIR)
 *
 * Serial 115200 baud (ho tro ca Newline lan No line ending).
 *
 *  h | hx hy hz   : homing tat ca (Z -> X -> Y) | tung truc
 *  x45 y30 z10    : di chuyen tuyet doi theo KHOP (X,Y: do ; Z: mm)
 *  r x5 y-3 z2    : di chuyen tuong doi theo khop
 *  m x120 y60 z10 : di chuyen theo toa do Descartes (mm)
 *  mr x10 y-5     : toa do Descartes tuong doi
 *  f              : in toa do Descartes hien tai
 *  k              : doi tu the khuyu tay
 *  o x160 y60     : nhap toa do dau kep luc homing -> in ra OFF1, OFF2
 *  s x200 y-100   : di chuyen theo buoc tho (bo qua gioi han mem, khong bu day dai)
 *  v x1500        : toc do cuc dai (buoc/s)
 *  a x2000        : gia toc (buoc/s^2)
 *  c0 | c1 | c-1  : he so bu day dai Y theo X (0 = tat)
 *  go | gc | g130 : servo kep: mo | dong | dat goc (chan 11)
 *  p | l          : vi tri | kiem tra 6 cong tac hanh trinh (X-, X+, Y-, Y+, Z-, Z+)
 *  !              : dung khan cap
 *  e | d          : bat | tat driver (tat driver se xoa trang thai homing)
 *  ?              : bang lenh
 */

#include <Arduino.h>
#include <Servo.h>
#include <AccelStepper.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ============================================================
// 0. TUY CHON NHANH (CHINH TAI DAY NEU CAN)
// ============================================================
#define AUTO_HOME_ON_BOOT    true     // true = tu dong ve HOME sau khi bat nguon; false = cho lenh h
#define AUTO_HOME_DELAY_MS   2000UL   // Cho 2 giay on dinh nguon 12V (gui phim bat ky de huy)
#define USE_ZMAX_ENDSTOP     true     // true = dung cong tac Z+ (D19) chong Z len qua dinh

// ============================================================
// 1. CO KHI
// ============================================================
const uint8_t NAX = 3;
const char    AXN[NAX] = {'X', 'Y', 'Z'};

// So vi buoc: PHAI TRUNG voi jumper MS1-MS3 tren RAMPS.
// Thao MS2 (con MS1) tren TMC2209 -> 32 vi buoc.
#define MICROSTEP_XY   32
#define MICROSTEP_Z    32
#define STEPS_PER_REV  200.0

#define GEAR_X   (120.0 / 20.0)                        // 1:6
#define GEAR_Y   ((62.0 / 20.0) * (62.0 / 34.0))       // 2 cap dai
#define LEAD_Z   8.0                                   // vit me T8 (mm/vong)

// X, Y [buoc/do khop]; Z [buoc/mm]
const float stepsPerUnit[NAX] = {
  STEPS_PER_REV * MICROSTEP_XY * GEAR_X / 360.0,
  STEPS_PER_REV * MICROSTEP_XY * GEAR_Y / 360.0,
  STEPS_PER_REV * MICROSTEP_Z / LEAD_Z
};

// Day dai Y di xuyen qua truc X: 0 = khong bu, 1 / -1 = bu cung / nguoc chieu
int8_t couplingYX = 0;

// Gioi han mem (do | do | mm)
const float LIM_MIN[NAX] = {0.0,   0.0,   0.0};
const float LIM_MAX[NAX] = {185.0, 275.0, 100.0};

// ============================================================
// 2. CHUYEN DONG (CHINH CHIEU & TOC DO EM CHO MEGA 16MHz)
// ============================================================
// Neu truc nao chay NGUOC huong cong tac khi Homing -> dao false <-> true tai day:
// X=true (quay lui ve cong tac X phia sau), Y=false (quay ra truoc cham cong tac Y - Hinh 2), Z=false.
//                              X     Y      Z
const bool DIR_INVERT[NAX] = {true, false, false};

// AccelStepper tren Mega on dinh nhat o <= 3000 buoc/s
float maxSpeed[NAX] = {1500.0, 1500.0, 2500.0};   // buoc/s
float accel[NAX]    = {2000.0, 2000.0, 3000.0};   // buoc/s^2

// ============================================================
// 3. HOMING
// ============================================================
const float   HOME_POS[NAX]   = {0.0, 0.0, 0.0};
const int8_t  HOME_DIR[NAX]   = {-1, -1, -1};     // -1 = chay ve phia am de tim cong tac
const uint8_t HOME_ORDER[NAX] = {2, 0, 1};        // Thu tu ve HOME: Z -> X -> Y

const float HOME_MAX_TRAVEL[NAX] = {200.0, 300.0, 250.0};  // do | do | mm
const float HOME_BACKOFF[NAX]    = {5.0,   5.0,   3.0};    // lui ra sau lan cham dau
const float HOME_FINAL[NAX]      = {1.0,   2.0,   0.5};    // khoang cach tu cong tac den diem 0

// Toc do & gia toc Homing an toan, khong truot buoc / keu re re
const float HOME_FAST[NAX]  = {1000.0, 1000.0, 2000.0};    // buoc/s
const float HOME_SLOW[NAX]  = {350.0,  350.0,  700.0};
const float HOME_START[NAX] = {250.0,  250.0,  300.0};
const float HOME_ACCEL[NAX] = {2000.0, 2000.0, 3000.0};
#define HOME_RAMP_PERIOD_US  10000UL

// Cong tac 2 chan dau C + NO (thuong ho, cam doc S va -): bam = LOW.
// Neu dung kieu NC (thuong dong) thi doi LOW -> HIGH.
#define ENDSTOP_ACTIVE_LEVEL     LOW
#define ENDSTOP_DEBOUNCE_MS      5
#define ENDSTOP_SAMPLE_US        500UL
#define ENDSTOP_CONFIRM_COUNT    5
#define ENDSTOP_RUN_CONFIRM      20

// ============================================================
// 4. CHAN RAMPS 1.5 / 1.6 (ARDUINO MEGA 2560)
// ============================================================
const uint8_t PIN_EN[NAX]  = {38, 56, 62};
const uint8_t PIN_END[NAX] = {3, 14, 18};  // X- = D3, Y- = D14, Z- = D18
#define PIN_XMAX   2                       // X+ = D2 (chi dung de soi trong lenh l)
#define PIN_YMAX   15                      // Y+ = D15 (chi dung de soi trong lenh l)
#define PIN_ZMAX   19                      // Z+ = D19 (chong Z len qua dinh)
#define PIN_SERVO  11                      // SERVO0 = D11

// Servo kep
const int GRIP_CLOSE = 70;
const int GRIP_OPEN  = 160;
const int GRIP_START = GRIP_OPEN;
const unsigned int GRIP_STEP_MS = 5;

// ============================================================
// 5. DONG HOC SCARA
// ============================================================
const float  L1    = 101.74;  // mm: khop 1 -> khop 2
const float  L2    = 85.0;    // mm: khop 2 -> dau kep
const float  OFF1  = 0.0;     // do
const float  OFF2  = 45.0;    // do
const int8_t SIGN1 = 1;
const int8_t SIGN2 = 1;
int8_t elbow = 1;

// ============================================================
// 6. BIEN TOAN CUC
// ============================================================
Servo gripper;
int gripCur = GRIP_START;
int gripTarget = GRIP_START;
unsigned long gripT = 0;

AccelStepper stp[NAX] = {
  AccelStepper(AccelStepper::DRIVER, 54, 55), // X: STEP=54, DIR=55
  AccelStepper(AccelStepper::DRIVER, 60, 61), // Y: STEP=60, DIR=61
  AccelStepper(AccelStepper::DRIVER, 46, 48)  // Z: STEP=46, DIR=48
};

bool homed[NAX] = {false, false, false};
bool moving = false;
bool limitTripped = false;

const uint8_t R_DONE = 0, R_HIT = 1, R_ABORT = 2;

// ============================================================
// 7. TIEN ICH
// ============================================================
inline bool pinHit(uint8_t pin) {
  return digitalRead(pin) == ENDSTOP_ACTIVE_LEVEL;
}

inline bool endstopHit(uint8_t i) {
  return pinHit(PIN_END[i]);
}

inline bool zMaxHit() {
#if USE_ZMAX_ENDSTOP
  return pinHit(PIN_ZMAX);
#else
  return false;
#endif
}

bool endstopHitStatic(uint8_t i) {
  if (!endstopHit(i)) return false;
  delay(ENDSTOP_DEBOUNCE_MS);
  return endstopHit(i);
}

int8_t axisIndex(char c) {
  for (uint8_t i = 0; i < NAX; i++) if (AXN[i] == c) return (int8_t)i;
  return -1;
}

void stopAll() {
  for (uint8_t i = 0; i < NAX; i++) {
    stp[i].setSpeed(0);
    stp[i].setCurrentPosition(stp[i].currentPosition());
  }
  moving = false;
}

long compOf(long xSteps) {
  if (couplingYX == 0) return 0;
  return lround((float)couplingYX * (float)xSteps * (stepsPerUnit[1] / stepsPerUnit[0]));
}

long jointY() {
  return stp[1].currentPosition() - compOf(stp[0].currentPosition());
}

float jointPos(uint8_t i) {
  long s = (i == 1) ? jointY() : stp[i].currentPosition();
  return (float)s / stepsPerUnit[i];
}

void printLimits() {
  Serial.print(F("LIM  X-(D3)="));  Serial.print(pinHit(PIN_END[0]) ? 1 : 0);
  Serial.print(F("  X+(D2)="));    Serial.print(pinHit(PIN_XMAX)   ? 1 : 0);
  Serial.print(F("  Y-(D14)="));   Serial.print(pinHit(PIN_END[1]) ? 1 : 0);
  Serial.print(F("  Y+(D15)="));   Serial.print(pinHit(PIN_YMAX)   ? 1 : 0);
  Serial.print(F("  Z-(D18)="));   Serial.print(pinHit(PIN_END[2]) ? 1 : 0);
  Serial.print(F("  Z+(D19)="));   Serial.println(pinHit(PIN_ZMAX) ? 1 : 0);
}

// ============================================================
// 8. CHAY DONG BO NHIEU TRUC
// ============================================================
void startMove(const bool use[], const long tgt[]) {
  long  d[NAX];
  float T = 0.0;
  float kAcc = 1e9;
  bool  any = false;

  for (uint8_t i = 0; i < NAX; i++) {
    d[i] = use[i] ? (tgt[i] - stp[i].currentPosition()) : 0;
    if (d[i] == 0) continue;
    any = true;
    float t = fabs((float)d[i]) / maxSpeed[i];
    if (t > T) T = t;
    float k = accel[i] / maxSpeed[i];
    if (k < kAcc) kAcc = k;
  }

  if (!any) {
    moving = false;
    Serial.println(F("DONE"));
    return;
  }

  for (uint8_t i = 0; i < NAX; i++) {
    if (d[i] == 0) continue;
    float v = fabs((float)d[i]) / T;
    if (v < 1.0) v = 1.0;
    float a = v * kAcc;
    if (a < 1.0) a = 1.0;
    stp[i].setMaxSpeed(v);
    stp[i].setAcceleration(a);
    stp[i].enableOutputs();
    stp[i].moveTo(tgt[i]);
  }
  moving = true;
}

void moveAxes(const bool has[], const float val[], bool relative) {
  float goal[NAX];

  for (uint8_t i = 0; i < NAX; i++) {
    goal[i] = jointPos(i);
    if (!has[i]) continue;

    if (!homed[i]) {
      Serial.print(F("ERR chua HOME truc "));
      Serial.println(AXN[i]);
      return;
    }
    goal[i] = relative ? goal[i] + val[i] : val[i];

    if (goal[i] < LIM_MIN[i] - 0.001 || goal[i] > LIM_MAX[i] + 0.001) {
      Serial.print(F("ERR vuot gioi han truc "));
      Serial.print(AXN[i]);
      Serial.print(F(" ["));
      Serial.print(LIM_MIN[i]);
      Serial.print(F(" .. "));
      Serial.print(LIM_MAX[i]);
      Serial.println(F("]"));
      return;
    }
  }

  long tgt[NAX];
  bool use[NAX];
  tgt[0] = has[0] ? lround(goal[0] * stepsPerUnit[0]) : stp[0].currentPosition();
  tgt[2] = has[2] ? lround(goal[2] * stepsPerUnit[2]) : stp[2].currentPosition();
  tgt[1] = lround(goal[1] * stepsPerUnit[1]) + compOf(tgt[0]);
  use[0] = has[0];
  use[2] = has[2];
  use[1] = has[1] || (has[0] && couplingYX != 0);

  startMove(use, tgt);
}

void moveRawSteps(const bool has[], const float val[]) {
  long tgt[NAX];
  for (uint8_t i = 0; i < NAX; i++) {
    tgt[i] = stp[i].currentPosition() + (has[i] ? lround(val[i]) : 0);
  }
  startMove(has, tgt);
}

void setDynamics(const bool has[], const float val[], float table[]) {
  for (uint8_t i = 0; i < NAX; i++) {
    if (!has[i]) continue;
    if (val[i] <= 0.0) {
      Serial.print(F("ERR gia tri phai > 0, truc "));
      Serial.println(AXN[i]);
      continue;
    }
    table[i] = val[i];
  }
  Serial.println(F("OK"));
}

// ============================================================
// 9. HOMING AN TOAN
// ============================================================
uint8_t runAxis(uint8_t i, int8_t dir, long steps, float vTarget, bool ramp, bool watch) {
  const bool  comp  = (i == 0 && couplingYX != 0);
  const float ratio = comp ? (float)couplingYX * stepsPerUnit[1] / stepsPerUnit[0] : 0.0;

  float v = ramp ? fabs(HOME_START[i]) : vTarget;
  if (v > vTarget) v = vTarget;
  if (v < 1.0) v = 1.0;
  const float dv = fabs(HOME_ACCEL[i]) * (HOME_RAMP_PERIOD_US / 1000000.0);

  stp[i].enableOutputs();
  stp[i].setMaxSpeed(vTarget);
  stp[i].setSpeed(dir * v);
  if (comp) {
    stp[1].enableOutputs();
    stp[1].setMaxSpeed(vTarget * fabs(ratio) + 1.0);
    stp[1].setSpeed(dir * v * ratio);
  }

  const long startPos = stp[i].currentPosition();
  unsigned long tNow = micros(), tRamp = tNow, tSample = tNow;
  uint8_t hitCount = 0;
  uint8_t zMaxCnt  = 0;
  limitTripped = false;
  uint8_t res = R_DONE;

  while (labs(stp[i].currentPosition() - startPos) < steps) {
    stp[i].runSpeed();
    if (comp) stp[1].runSpeed();
    tNow = micros();

    if (v < vTarget && (tNow - tRamp) >= HOME_RAMP_PERIOD_US) {
      tRamp = tNow;
      v += dv;
      if (v > vTarget) v = vTarget;
      stp[i].setSpeed(dir * v);
      if (comp) stp[1].setSpeed(dir * v * ratio);
    }

    if ((tNow - tSample) >= ENDSTOP_SAMPLE_US) {
      tSample = tNow;

      if (watch) {
        if (endstopHit(i)) {
          if (++hitCount >= ENDSTOP_CONFIRM_COUNT) { res = R_HIT; break; }
        } else {
          hitCount = 0;
        }
      }
      if (i == 2 && dir > 0) {
        if (zMaxHit()) {
          if (++zMaxCnt >= ENDSTOP_CONFIRM_COUNT) { limitTripped = true; res = R_ABORT; break; }
        } else {
          zMaxCnt = 0;
        }
      }

      if (Serial.available() > 0) {
        bool cancel = false;
        while (Serial.available() > 0) {
          char c = (char)Serial.read();
          if (c != '\n' && c != '\r') cancel = true;
        }
        if (cancel) { res = R_ABORT; break; }
      }
    }
  }

  stopAll();
  return res;
}

void setHomeZero(uint8_t i) {
  if (i == 0) {
    long yJoint = jointY();
    stp[0].setCurrentPosition(lround(HOME_POS[0] * stepsPerUnit[0]));
    stp[1].setCurrentPosition(yJoint + compOf(stp[0].currentPosition()));
  } else if (i == 1) {
    stp[1].setCurrentPosition(lround(HOME_POS[1] * stepsPerUnit[1]) + compOf(stp[0].currentPosition()));
  } else {
    stp[2].setCurrentPosition(lround(HOME_POS[2] * stepsPerUnit[2]));
  }
}

bool homeAbort(uint8_t i) {
  if (limitTripped) {
    Serial.println(F("ERR Z cham Z+ (D19)! Kiem tra DIR_INVERT[2] hoac cam cong tac Home Z vao Z- (D18)."));
  } else {
    Serial.print(F("ABORT HOME "));
    Serial.println(AXN[i]);
  }
  return false;
}

bool homeAxis(uint8_t i) {
  homed[i] = false;
  stp[i].enableOutputs();

  Serial.print(F("HOMING "));
  Serial.print(AXN[i]);
  Serial.print(F(" (cho cong tac D"));
  Serial.print(PIN_END[i]);
  Serial.println(F(")..."));

  const long maxSteps  = lround(HOME_MAX_TRAVEL[i] * stepsPerUnit[i]);
  const long backSteps = lround(HOME_BACKOFF[i] * stepsPerUnit[i]);
  const long finSteps  = lround(HOME_FINAL[i] * stepsPerUnit[i]);
  const int8_t toward  = HOME_DIR[i];
  const int8_t away    = -toward;
  uint8_t r;

  // 0) Dang cham cong tac -> lui ra truoc
  if (endstopHitStatic(i)) {
    Serial.println(F("  Dang cham cong tac -> lui ra..."));
    r = runAxis(i, away, backSteps * 3, HOME_SLOW[i], false, false);
    if (r == R_ABORT) return homeAbort(i);
    if (endstopHitStatic(i)) {
      Serial.println(F("ERR lui ra van thay cong tac=1 -> kiem tra day NC/NO hoac dao DIR_INVERT!"));
      return false;
    }
  }

  // 1) Chay nhanh ve cong tac
  r = runAxis(i, toward, maxSteps, HOME_FAST[i], true, true);
  if (r == R_ABORT) return homeAbort(i);
  if (r != R_HIT) {
    Serial.print(F("ERR HOME "));
    Serial.print(AXN[i]);
    Serial.println(F(" het hanh trinh (chua gap cong tac). Kiem tra: nguon 12V, DIR_INVERT, day cong tac!"));
    return false;
  }

  // 2) Lui ra
  r = runAxis(i, away, backSteps, HOME_SLOW[i], false, false);
  if (r == R_ABORT) return homeAbort(i);

  // 3) Cham lai cham lay goc chinh xac
  r = runAxis(i, toward, backSteps * 2, HOME_SLOW[i], false, true);
  if (r == R_ABORT) return homeAbort(i);
  if (r != R_HIT) {
    Serial.println(F("ERR lan cham cham khong gap cong tac"));
    return false;
  }

  // 4) Lui ra khoang le an toan va gan goc 0
  r = runAxis(i, away, finSteps, HOME_SLOW[i], false, false);
  if (r == R_ABORT) return homeAbort(i);

  setHomeZero(i);
  homed[i] = true;
  Serial.print(F("OK HOME "));
  Serial.println(AXN[i]);
  return true;
}

void homeAll() {
  // Thu tu an toan: Z -> Y (gat tay kep ra phia truoc khoi ket thap) -> X -> Y (chot lai goc Y sau khi X keo day dai)
  const uint8_t seq[4] = {2, 1, 0, 1};
  for (uint8_t k = 0; k < 4; k++) {
    if (!homeAxis(seq[k])) {
      Serial.println(F("HOME ALL THAT BAI"));
      return;
    }
  }
  Serial.println(F("OK HOME ALL"));
}

// ============================================================
// 10. DONG HOC SCARA
// ============================================================
void forwardKin(float jx, float jy, float &px, float &py) {
  float t1 = (OFF1 + SIGN1 * jx) * DEG_TO_RAD;
  float t2 = (OFF2 + SIGN2 * jy) * DEG_TO_RAD;
  px = L1 * cos(t1) + L2 * cos(t1 + t2);
  py = L1 * sin(t1) + L2 * sin(t1 + t2);
}

bool fitJoint(float &j, uint8_t i) {
  for (int k = -2; k <= 2; k++) {
    float c = j + 360.0 * k;
    if (c >= LIM_MIN[i] - 0.001 && c <= LIM_MAX[i] + 0.001) { j = c; return true; }
  }
  return false;
}

bool inverseKin(float px, float py, int8_t el, float &jx, float &jy) {
  float c2 = (px * px + py * py - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  if (c2 > 1.0001 || c2 < -1.0001) return false;
  if (c2 > 1.0) c2 = 1.0;
  if (c2 < -1.0) c2 = -1.0;

  float t2 = el * acos(c2);
  float t1 = atan2(py, px) - atan2(L2 * sin(t2), L1 + L2 * cos(t2));

  jx = (t1 * RAD_TO_DEG - OFF1) / SIGN1;
  jy = (t2 * RAD_TO_DEG - OFF2) / SIGN2;
  return fitJoint(jx, 0) && fitJoint(jy, 1);
}

void moveCartesian(const bool has[], const float val[], bool relative) {
  if (!homed[0] || !homed[1] || (has[2] && !homed[2])) {
    Serial.println(F("ERR can HOME truoc"));
    return;
  }

  float cx, cy;
  forwardKin(jointPos(0), jointPos(1), cx, cy);

  float tx = has[0] ? (relative ? cx + val[0] : val[0]) : cx;
  float ty = has[1] ? (relative ? cy + val[1] : val[1]) : cy;

  float jx, jy;
  if (!inverseKin(tx, ty, elbow, jx, jy)) {
    Serial.println(F("ERR khong toi duoc: ngoai tam voi hoac vuot gioi han (thu lenh k)"));
    return;
  }

  bool  hasJ[NAX] = {true, true, has[2]};
  float valJ[NAX] = {jx, jy, 0.0};
  if (has[2]) valJ[2] = relative ? jointPos(2) + val[2] : val[2];

  Serial.print(F("IK: X="));
  Serial.print(jx, 2);
  Serial.print(F(" Y="));
  Serial.println(jy, 2);

  moveAxes(hasJ, valJ, false);
}

void printCartesian() {
  float px, py;
  forwardKin(jointPos(0), jointPos(1), px, py);
  Serial.print(F("CART X=")); Serial.print(px, 2);
  Serial.print(F(" Y="));     Serial.print(py, 2);
  Serial.print(F(" Z="));     Serial.print(jointPos(2), 2);
  Serial.println(F(" mm"));
}

// ============================================================
// 11. SERIAL & SERVO
// ============================================================
bool parseAxes(char *tok, bool has[], float val[]) {
  bool any = false;
  while (tok != NULL) {
    const int8_t a = axisIndex(tok[0]);
    if (a < 0 || tok[1] == '\0') {
      Serial.print(F("ERR token sai: "));
      Serial.println(tok);
      return false;
    }
    char *end = NULL;
    const float v = strtod(tok + 1, &end);
    if (end == tok + 1 || *end != '\0') {
      Serial.print(F("ERR gia tri sai: "));
      Serial.println(tok);
      return false;
    }
    val[a] = v;
    has[a] = true;
    any = true;
    tok = strtok(NULL, " \t");
  }
  return any;
}

void printPos() {
  Serial.print(F("POS"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' '); Serial.print(AXN[i]); Serial.print('='); Serial.print(jointPos(i), 2);
  }
  Serial.print(F(" | STEPS"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' '); Serial.print(AXN[i]); Serial.print('='); Serial.print(stp[i].currentPosition());
  }
  Serial.print(F(" | HOMED"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' '); Serial.print(AXN[i]); Serial.print('='); Serial.print(homed[i] ? 1 : 0);
  }
  Serial.print(F(" | COUPLING ")); Serial.println(couplingYX);
}

void gripSet(int angle) {
  int lo = min(GRIP_CLOSE, GRIP_OPEN);
  int hi = max(GRIP_CLOSE, GRIP_OPEN);
  angle = constrain(angle, lo, hi);
  gripTarget = angle;
  if (GRIP_STEP_MS == 0) {
    gripCur = angle;
    gripper.write(angle);
  }
}

void gripUpdate() {
  if (gripCur == gripTarget) return;
  if (millis() - gripT < GRIP_STEP_MS) return;
  gripT = millis();
  gripCur += (gripTarget > gripCur) ? 1 : -1;
  gripper.write(gripCur);
}

void printHelp() {
  Serial.println(F("h | hx hy hz     : homing tat ca (Z,X,Y) | tung truc bang cong tac"));
  Serial.println(F("h0 | h0x h0y h0z : dat vi tri hien tai lam goc HOME 0 thu cong"));
  Serial.println(F("x45 y30 z10      : di chuyen tuyet doi theo khop"));
  Serial.println(F("r x5 y-3 z2      : di chuyen tuong doi theo khop"));
  Serial.println(F("m x120 y60 z10   : di chuyen toa do Descartes (mm)"));
  Serial.println(F("mr x10 y-5       : toa do Descartes tuong doi"));
  Serial.println(F("f | k            : toa do hien tai | doi khuyu tay"));
  Serial.println(F("o x160 y60       : tinh OFF1, OFF2 tu toa do luc homing"));
  Serial.println(F("s x200 y-100     : di chuyen theo buoc tho"));
  Serial.println(F("v x1500 | a x2000: toc do | gia toc"));
  Serial.println(F("c0 | c1 | c-1    : bu day dai Y theo X"));
  Serial.println(F("go | gc | g130   : servo kep: mo | dong | dat goc"));
  Serial.println(F("p | l            : vi tri | xem 6 cong tac (X-,X+,Y-,Y+,Z-,Z+)"));
  Serial.println(F("!                : dung khan cap"));
  Serial.println(F("e | d            : bat | tat driver"));
}

void handleLine(char *line) {
  for (char *p = line; *p; p++) *p = (char)toupper((unsigned char)*p);

  char *cmd = strtok(line, " \t");
  if (cmd == NULL) return;

  bool  has[NAX] = {false, false, false};
  float val[NAX] = {0.0, 0.0, 0.0};

  if (strcmp(cmd, "H") == 0) {
    stopAll();
    homeAll();
  }
  else if (strcmp(cmd, "H0") == 0) {
    stopAll();
    for (uint8_t i = 0; i < NAX; i++) {
      setHomeZero(i);
      homed[i] = true;
    }
    Serial.println(F("OK SET HOME 0 THU CONG (X, Y, Z = 0)"));
  }
  else if (cmd[0] == 'H' && cmd[1] == '0' && axisIndex(cmd[2]) >= 0 && cmd[3] == '\0') {
    stopAll();
    uint8_t idx = (uint8_t)axisIndex(cmd[2]);
    setHomeZero(idx);
    homed[idx] = true;
    Serial.print(F("OK SET HOME 0 TRUC "));
    Serial.println(AXN[idx]);
  }
  else if (cmd[0] == 'H' && axisIndex(cmd[1]) >= 0 && cmd[2] == '\0') {
    stopAll();
    homeAxis((uint8_t)axisIndex(cmd[1]));
  }
  else if (axisIndex(cmd[0]) >= 0 &&
           (isdigit((unsigned char)cmd[1]) || cmd[1] == '-' || cmd[1] == '+' || cmd[1] == '.')) {
    if (parseAxes(cmd, has, val)) moveAxes(has, val, false);
  }
  else if (strcmp(cmd, "R") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) moveAxes(has, val, true);
  }
  else if (strcmp(cmd, "M") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) moveCartesian(has, val, false);
  }
  else if (strcmp(cmd, "MR") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) moveCartesian(has, val, true);
  }
  else if (strcmp(cmd, "F") == 0) { printCartesian(); }
  else if (strcmp(cmd, "K") == 0) {
    elbow = -elbow;
    Serial.print(F("Khuyu tay: ")); Serial.println(elbow);
  }
  else if (strcmp(cmd, "O") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val) && has[0] && has[1]) {
      float c2 = (val[0] * val[0] + val[1] * val[1] - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
      if (c2 > 1.0 || c2 < -1.0) {
        Serial.println(F("ERR toa do khong hop le voi L1, L2"));
      } else {
        float t2 = elbow * acos(c2);
        float t1 = atan2(val[1], val[0]) - atan2(L2 * sin(t2), L1 + L2 * cos(t2));
        Serial.print(F("OFF1=")); Serial.print(t1 * RAD_TO_DEG, 2);
        Serial.print(F("  OFF2=")); Serial.println(t2 * RAD_TO_DEG, 2);
      }
    } else {
      Serial.println(F("Dung: o x160 y60"));
    }
  }
  else if (strcmp(cmd, "S") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) moveRawSteps(has, val);
  }
  else if (strcmp(cmd, "V") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) setDynamics(has, val, maxSpeed);
  }
  else if (strcmp(cmd, "A") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val)) setDynamics(has, val, accel);
  }
  else if (cmd[0] == 'C') {
    const char *arg = (cmd[1] != '\0') ? cmd + 1 : strtok(NULL, " \t");
    if (arg == NULL) {
      Serial.print(F("COUPLING ")); Serial.println(couplingYX);
    } else {
      int k = atoi(arg);
      if (k < -1 || k > 1) {
        Serial.println(F("ERR dung: c0 | c1 | c-1"));
      } else {
        stopAll();
        long yJoint = jointY();
        couplingYX = (int8_t)k;
        stp[1].setCurrentPosition(yJoint + compOf(stp[0].currentPosition()));
        Serial.println(F("OK"));
      }
    }
  }
  else if (cmd[0] == 'G') {
    const char *arg = (cmd[1] != '\0') ? cmd + 1 : strtok(NULL, " \t");
    if (arg == NULL) {
      Serial.print(F("GRIP = ")); Serial.println(gripCur);
    } else if (arg[0] == 'O') {
      gripSet(GRIP_OPEN); Serial.println(F("OK MO"));
    } else if (arg[0] == 'C') {
      gripSet(GRIP_CLOSE); Serial.println(F("OK DONG"));
    } else {
      gripSet(atoi(arg));
      Serial.print(F("OK GRIP -> ")); Serial.println(gripTarget);
    }
  }
  else if (strcmp(cmd, "P") == 0) { printPos(); }
  else if (strcmp(cmd, "L") == 0) { printLimits(); }
  else if (strcmp(cmd, "?") == 0) { printHelp(); }
  else if (strcmp(cmd, "!") == 0) {
    stopAll();
    Serial.println(F("STOPPED"));
  }
  else if (strcmp(cmd, "E") == 0) {
    for (uint8_t i = 0; i < NAX; i++) stp[i].enableOutputs();
    Serial.println(F("OK EN"));
  }
  else if (strcmp(cmd, "D") == 0) {
    stopAll();
    for (uint8_t i = 0; i < NAX; i++) {
      stp[i].disableOutputs();
      homed[i] = false;
    }
    Serial.println(F("OK DIS - can HOME lai"));
  }
  else {
    Serial.println(F("ERR lenh khong hop le - go ?"));
  }
}

// Ho tro CA Newline lan No line ending (tu dong xu ly sau 80ms ngung go)
void readSerial() {
  static char          buf[80];
  static uint8_t       n = 0;
  static unsigned long lastRxMs = 0;

  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    lastRxMs = millis();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        buf[n] = '\0';
        n = 0;
        handleLine(buf);
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;
      Serial.println(F("ERR lenh qua dai"));
    }
  }

  if (n > 0 && (millis() - lastRxMs) >= 80UL) {
    buf[n] = '\0';
    n = 0;
    handleLine(buf);
  }
}

// ============================================================
// 12. SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  gripper.write(GRIP_START);
  gripper.attach(PIN_SERVO);

  for (uint8_t i = 0; i < NAX; i++) {
    pinMode(PIN_END[i], INPUT_PULLUP);
    stp[i].setEnablePin(PIN_EN[i]);
    stp[i].setPinsInverted(DIR_INVERT[i], false, true);   // ENABLE tich cuc LOW
    stp[i].setMaxSpeed(maxSpeed[i]);
    stp[i].setAcceleration(accel[i]);
    stp[i].disableOutputs();
  }
  pinMode(PIN_XMAX, INPUT_PULLUP);
  pinMode(PIN_YMAX, INPUT_PULLUP);
  pinMode(PIN_ZMAX, INPUT_PULLUP);

  Serial.println(F("=== SCARA RAMPS 1.6 SAN SANG (go ? de xem lenh) ==="));
  printLimits();

#if AUTO_HOME_ON_BOOT
  Serial.println(F("Tu dong ve HOME (Z -> X -> Y) sau 2 giay... Gui phim bat ky de HUY."));
  unsigned long t0 = millis();
  bool skipHome = false;
  while (millis() - t0 < AUTO_HOME_DELAY_MS) {
    if (Serial.available() > 0) {
      while (Serial.available() > 0) Serial.read();
      skipHome = true;
      break;
    }
  }
  if (!skipHome) {
    homeAll();
  } else {
    Serial.println(F("Da huy tu dong HOME. Go h / hz / hx / hy de home thu cong."));
  }
#else
  Serial.println(F("Go l kiem tra cong tac, go hz / hx / hy hoac h de ve HOME."));
#endif
}

void loop() {
  readSerial();
  gripUpdate();

  bool busy = false;
  for (uint8_t i = 0; i < NAX; i++) busy |= stp[i].run();

  if (moving) {
    static uint8_t cnt[NAX] = {0, 0, 0};
    for (uint8_t i = 0; i < NAX; i++) {
      if (stp[i].distanceToGo() < 0 && endstopHit(i)) {
        if (++cnt[i] >= ENDSTOP_RUN_CONFIRM) {
          stopAll();
          homed[i] = false;
          cnt[i] = 0;
          Serial.print(F("ERR cham cong tac MIN truc "));
          Serial.print(AXN[i]);
          Serial.println(F(" khi dang chay, can HOME lai"));
          busy = false;
          break;
        }
      } else {
        cnt[i] = 0;
      }
    }

    static uint8_t zMaxRun = 0;
    if (moving && stp[2].distanceToGo() > 0 && zMaxHit()) {
      if (++zMaxRun >= ENDSTOP_RUN_CONFIRM) {
        stopAll();
        zMaxRun = 0;
        Serial.println(F("ERR Z cham Z-MAX, da dung. Chi cho phep di xuong."));
        busy = false;
      }
    } else {
      zMaxRun = 0;
    }
  }

  if (moving && !busy) {
    moving = false;
    Serial.println(F("DONE"));
  }
}

