/**
 * @file    datn.ino
 * @brief   Bo dieu khien robot SCARA 3 bac tu do (X, Y: khop quay; Z: tinh tien)
 * @board   Arduino Mega 2560 + RAMPS 1.6 + TMC2209/2226 (STEP/DIR)
 *
 * Serial 115200 baud, moi lenh ket thuc bang ky tu xuong dong.
 *
 *  h | hx hy hz   : homing tat ca (Z -> X -> Y) | tung truc
 *  x45 y30 z10    : di chuyen tuyet doi theo KHOP (X,Y: do ; Z: mm)
 *  r x5 y-3 z2    : di chuyen tuong doi theo khop
 *  m x120 y60 z10 : di chuyen theo toa do Descartes (mm)
 *  mr x10 y-5     : toa do Descartes tuong doi
 *  f              : in toa do Descartes hien tai
 *  k              : doi tu the khuyu tay
 *  o x160 y60     : nhap toa do dau kep luc homing -> in ra OFF1, OFF2
 *  s x200 y-100   : di chuyen theo buoc tho (khong bu day dai)
 *  v x1500        : toc do cuc dai (buoc/s)
 *  a x2000        : gia toc (buoc/s^2)
 *  c0 | c1 | c-1  : he so bu day dai Y theo X (0 = tat)
 *  go | gc | g130 : servo kep: mo | dong | dat goc (chan 11)
 *  t1 | t2        : gap hop tang 1 | tang 2 (Z len Z-MAX), xong homing X -> Y -> Z
 *  p | l          : vi tri | cong tac hanh trinh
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
// 1. CO KHI
// ============================================================
const uint8_t NAX = 3;
const char    AXN[NAX] = {'X', 'Y', 'Z'};

// So vi buoc: PHAI TRUNG voi jumper MS1-MS3 tren RAMPS.
// Hien tai da thao MS2 (con MS1) -> 32 vi buoc.
#define MICROSTEP_XY   32
#define MICROSTEP_Z    8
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

// Day dai Y di xuyen qua truc X: khi X quay, goc khop Y bi lech theo.
//  0 = khong bu, 1 / -1 = motor Y quay bu cung / nguoc chieu voi X.
// Thu bang lenh c0, c1, c-1 roi sua gia tri mac dinh o day.
int8_t couplingYX = 0;

// Chi dung cho lenh m, mr (chon goc khop). Cac lenh khop va t1, t2 KHONG bi chan.
const float LIM_MIN[NAX] = {0.0,   0.0,   0.0};
const float LIM_MAX[NAX] = {185.0, 275.0, 350.0};

// ============================================================
// 2. CHUYEN DONG
// ============================================================
const bool DIR_INVERT[NAX] = {false, true, false};

// AccelStepper tren Mega chi chay on ~3-4 kHz tong cong khi chay nhieu truc
float maxSpeed[NAX] = {1500.0, 1500.0, 4000.0};   // buoc/s
float accel[NAX]    = {2000.0, 2000.0, 4000.0};   // buoc/s^2

// ============================================================
// 3. HOMING
// ============================================================
const float   HOME_POS[NAX]   = {0.0, 0.0, 0.0};
const int8_t  HOME_DIR[NAX]   = {-1, -1, -1};     // chieu chay ve cong tac
const uint8_t HOME_ORDER[NAX] = {2, 0, 1};        // Z -> X -> Y

const float HOME_MAX_TRAVEL[NAX] = {200.0, 300.0, 1500.0};  // do | do | mm
const float HOME_BACKOFF[NAX]    = {5.0,   5.0,   3.0};    // lui ra sau lan cham dau
const float HOME_FINAL[NAX]      = {1.0,   2.0,   0.5};    // khoang cach tu cong tac den diem 0

const float HOME_FAST[NAX]  = {1500.0, 1500.0, 5000.0};    // buoc/s
const float HOME_SLOW[NAX]  = {400.0,  400.0,  1200.0};
const float HOME_START[NAX] = {300.0,  300.0,  300.0};
const float HOME_ACCEL[NAX] = {6000.0, 6000.0, 9000.0};
#define HOME_RAMP_PERIOD_US  10000UL

#define ENDSTOP_ACTIVE_LEVEL     LOW
#define ENDSTOP_DEBOUNCE_MS      5
#define ENDSTOP_SAMPLE_US        500UL
#define ENDSTOP_CONFIRM_COUNT    5
#define ENDSTOP_RUN_CONFIRM      20      // so lan doc lien tiep khi dang chay thuong

// ============================================================
// 4. CHAN (RAMPS 1.6)
// ============================================================
const uint8_t PIN_EN[NAX]  = {38, 56, 62};
const uint8_t PIN_END[NAX] = {3, 14, 18};
#define PIN_ZMAX   19                // Z-MAX (Z+) tren RAMPS 1.6: chong Z len qua cao
#define PIN_SERVO  11                // cong SERVO0 (D11) tren RAMPS

// Servo kep (goc do duoc)
const int GRIP_CLOSE = 160;         // goc DONG
const int GRIP_OPEN  = 70;          // goc MO
const int GRIP_START = GRIP_OPEN;    // goc luc bat nguon
const unsigned int GRIP_STEP_MS = 5; // ms moi do (nho = nhanh, 0 = nhay thang)

// ============================================================
// 5. DONG HOC (thong so)
// ============================================================
const float L1   = 101.74;  // mm: truc khop 1 -> truc khop 2
const float L2   = 85.0;    // mm: truc khop 2 -> diem giua hai ngon kep
// OFF2: goc tuong doi canh tay 2 so voi canh tay 1 khi Y = 0.
// Do khoang cach d (truc khop 1 -> diem giua ngon kep) luc homing roi tinh:
//   cos(OFF2) = (d*d - L1*L1 - L2*L2) / (2*L1*L2)   (45 do <-> d ~ 172.6 mm)
const float OFF1 = 0.0;     // do: goc canh tay 1 khi X = 0 (so voi +X cua de)
const float OFF2 = 45.0;    // do
const int8_t SIGN1 = 1;     // 1 / -1: chieu tang cua khop X so voi nguoc kim dong ho
const int8_t SIGN2 = 1;     // tuong tu cho khop Y
int8_t elbow = 1;           // 1 / -1: tu the khuyu tay (lenh k)

// ============================================================
// 6. BIEN TOAN CUC
// ============================================================
Servo gripper;
int gripCur = GRIP_START;
int gripTarget = GRIP_START;
unsigned long gripT = 0;

AccelStepper stp[NAX] = {
  AccelStepper(AccelStepper::DRIVER, 54, 55),
  AccelStepper(AccelStepper::DRIVER, 60, 61),
  AccelStepper(AccelStepper::DRIVER, 46, 48)
};

bool homed[NAX] = {false, false, false};
bool moving = false;
bool limitTripped = false;          // Z cham Z-MAX khi dang homing

const uint8_t R_DONE = 0, R_HIT = 1, R_ABORT = 2;

// ---- Diem gap tren ke ----
// x, y: goc khop (do) ; z: do cao ; kep: goc servo ; cho: doi (ms) TRUOC khi lam buoc nay
struct Diem { float x, y, z; int kep; unsigned int cho; };

const float THU_X = 0,      THU_Y = 0;        // tay thu ve
const float GAP_X = 93.39,  GAP_Y = 61.36;    // hai ngon kep om hop (da xoay phai 15 do so voi 108.39 / 53.13, bu day dai 34/62)
const float Z_T1  = 120.0;                    // do cao Z tang 1
const float NHAC  = 8.0;                      // tang 1: nhac hop truoc khi rut ra (0 = khong nhac)
const unsigned int CHO_GAP_MS = 2000;         // vao toi noi, doi roi moi gap

const float Z_LEN_MAX = -1000.0;              // dac biet: nang Z toi khi cham cong tac Z-MAX
const float Z_GIU     = -2000.0;              // dac biet: giu nguyen Z

// Sau buoc cuoi, chuong trinh tu homing X -> Y -> Z
const Diem TANG1[] = {
  {THU_X, THU_Y, Z_T1,        GRIP_OPEN,  0},           // 1. mo kep, nang Z
  {GAP_X, GAP_Y, Z_T1,        GRIP_OPEN,  300},         // 2. X Y di vao
  {GAP_X, GAP_Y, Z_T1,        GRIP_CLOSE, CHO_GAP_MS},  // 3. doi 2 s roi gap
  {GAP_X, GAP_Y, Z_T1 + NHAC, GRIP_CLOSE, 500}          // 4. nhac hop
};

const Diem TANG2[] = {
  {THU_X, THU_Y, Z_GIU,       GRIP_OPEN,  0},           // 1. mo kep, tay o vi tri thu
  {THU_X, THU_Y, Z_LEN_MAX,   GRIP_OPEN,  300},         // 2. nang Z toi Z-MAX
  {GAP_X, GAP_Y, Z_GIU,       GRIP_OPEN,  300},         // 3. X Y di vao
  {GAP_X, GAP_Y, Z_GIU,       GRIP_CLOSE, CHO_GAP_MS}   // 4. doi 2 s roi gap
};

const uint8_t N_TANG1 = sizeof(TANG1) / sizeof(TANG1[0]);
const uint8_t N_TANG2 = sizeof(TANG2) / sizeof(TANG2[0]);

const Diem *seq = NULL;
uint8_t seqN = 0, seqI = 0;
bool seqActive = false;
unsigned long seqT = 0;

// ============================================================
// 7. TIEN ICH
// ============================================================
inline bool endstopHit(uint8_t i) {
  return digitalRead(PIN_END[i]) == ENDSTOP_ACTIVE_LEVEL;
}

inline bool zMaxHit() {
  return digitalRead(PIN_ZMAX) == ENDSTOP_ACTIVE_LEVEL;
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
  for (uint8_t i = 0; i < NAX; i++) stp[i].setCurrentPosition(stp[i].currentPosition());
  moving = false;
  seqActive = false;      // moi lenh dung deu huy chuoi gap
}

// Bu cua motor Y khi X o vi tri xSteps (buoc motor)
long compOf(long xSteps) {
  if (couplingYX == 0) return 0;
  return lround((float)couplingYX * (float)xSteps * (stepsPerUnit[1] / stepsPerUnit[0]));
}

// Vi tri KHOP Y (buoc) = buoc motor Y tru phan bu theo X
long jointY() {
  return stp[1].currentPosition() - compOf(stp[0].currentPosition());
}

// Vi tri khop theo don vi (do | mm)
float jointPos(uint8_t i) {
  long s = (i == 1) ? jointY() : stp[i].currentPosition();
  return (float)s / stepsPerUnit[i];
}

// ============================================================
// 8. CHAY DONG BO NHIEU TRUC
// ============================================================
// tgt[i]: dich theo BUOC MOTOR; use[i]: truc co chay hay khong.
// Cac truc duoc chinh toc do/gia toc de cung toi dich mot luc.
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
  }

  long tgt[NAX];
  bool use[NAX];
  tgt[0] = has[0] ? lround(goal[0] * stepsPerUnit[0]) : stp[0].currentPosition();
  tgt[2] = has[2] ? lround(goal[2] * stepsPerUnit[2]) : stp[2].currentPosition();
  tgt[1] = lround(goal[1] * stepsPerUnit[1]) + compOf(tgt[0]);
  use[0] = has[0];
  use[2] = has[2];
  use[1] = has[1] || (has[0] && couplingYX != 0);   // X di thi Y bu theo

  startMove(use, tgt);
}

void moveRawSteps(const bool has[], const float val[]) {
  long tgt[NAX];
  for (uint8_t i = 0; i < NAX; i++) tgt[i] = stp[i].currentPosition() + (has[i] ? lround(val[i]) : 0);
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
// 9. HOMING
// ============================================================

// Chay truc i toi da `steps` buoc, toc do khong doi (hoac ramp tang dan toi vTarget).
// dir: +1 / -1. watch = true: dung khi cong tac duoc xac nhan.
// Neu i = X va co bu day dai thi motor Y chay theo.
// Tra ve R_DONE (het buoc), R_HIT (cham cong tac), R_ABORT (bi huy / cham Z-MAX).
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
  uint8_t zMaxCnt  = 0;          // dem rieng cho Z-max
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
      if (i == 2 && dir > 0) {                 // Z dang di len: bao ve Z-MAX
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

  stopAll();     // xoa toc do / dich cu de run() khong keo truc ve cho cu
  return res;
}

// Gan diem 0 cho truc vua homing, giu nguyen goc khop Y neu vua homing X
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
    Serial.println(F("ERR Z cham Z-MAX khi dang di len. Kiem tra chieu DIR cua Z (DIR_INVERT, HOME_DIR)"));
  } else {
    Serial.print(F("ABORT HOME "));
    Serial.println(AXN[i]);
  }
  return false;
}

/**
 * Homing 1 truc: (lui ra neu dang cham) -> cham nhanh -> lui -> cham cham
 * -> lui HOME_FINAL -> gan vi tri = HOME_POS.
 */
bool homeAxis(uint8_t i) {
  homed[i] = false;
  stp[i].enableOutputs();

  Serial.print(F("HOMING "));
  Serial.println(AXN[i]);

  const long maxSteps  = lround(HOME_MAX_TRAVEL[i] * stepsPerUnit[i]);
  const long backSteps = lround(HOME_BACKOFF[i] * stepsPerUnit[i]);
  const long finSteps  = lround(HOME_FINAL[i] * stepsPerUnit[i]);
  const int8_t toward  = HOME_DIR[i];
  const int8_t away    = -toward;
  uint8_t r;

  // 0) Dang nam tren cong tac thi lui ra truoc
  if (endstopHitStatic(i)) {
    Serial.println(F("Dang cham cong tac, lui ra truoc"));
    r = runAxis(i, away, backSteps * 3, HOME_SLOW[i], false, false);
    if (r == R_ABORT) return homeAbort(i);
    if (endstopHitStatic(i)) {
      Serial.println(F("ERR lui ra van cham cong tac - kiem tra DIR_INVERT, HOME_DIR, day cong tac"));
      return false;
    }
  }

  // 1) Chay nhanh ve cong tac
  r = runAxis(i, toward, maxSteps, HOME_FAST[i], true, true);
  if (r == R_ABORT) return homeAbort(i);
  if (r != R_HIT) {
    Serial.print(F("ERR HOME "));
    Serial.print(AXN[i]);
    Serial.println(F(" het hanh trinh. Kiem tra: vi buoc, DIR_INVERT/HOME_DIR, day cong tac, HOME_MAX_TRAVEL"));
    return false;
  }

  // 2) Lui ra
  r = runAxis(i, away, backSteps, HOME_SLOW[i], false, false);
  if (r == R_ABORT) return homeAbort(i);

  // 3) Cham lai cham
  r = runAxis(i, toward, backSteps * 2, HOME_SLOW[i], false, true);
  if (r == R_ABORT) return homeAbort(i);
  if (r != R_HIT) {
    Serial.println(F("ERR lan cham cham khong gap cong tac"));
    return false;
  }

  // 4) Lui ve diem 0
  r = runAxis(i, away, finSteps, HOME_SLOW[i], false, false);
  if (r == R_ABORT) return homeAbort(i);

  setHomeZero(i);
  homed[i] = true;
  Serial.print(F("OK HOME "));
  Serial.println(AXN[i]);
  return true;
}

void homeAll() {
  for (uint8_t k = 0; k < NAX; k++) {
    if (!homeAxis(HOME_ORDER[k])) {
      Serial.println(F("HOME ALL THAT BAI"));
      return;
    }
  }
  Serial.println(F("OK HOME ALL"));
}

// ============================================================
// 10. DONG HOC SCARA
// ============================================================

// Thuan: goc khop (do) -> toa do dau cong cu (mm)
void forwardKin(float jx, float jy, float &px, float &py) {
  float t1 = (OFF1 + SIGN1 * jx) * DEG_TO_RAD;
  float t2 = (OFF2 + SIGN2 * jy) * DEG_TO_RAD;
  px = L1 * cos(t1) + L2 * cos(t1 + t2);
  py = L1 * sin(t1) + L2 * sin(t1 + t2);
}

// Dua goc khop ve khoang LIM_MIN..LIM_MAX (cong tru 360 do neu can)
bool fitJoint(float &j, uint8_t i) {
  for (int k = -2; k <= 2; k++) {
    float c = j + 360.0 * k;
    if (c >= LIM_MIN[i] - 0.001 && c <= LIM_MAX[i] + 0.001) { j = c; return true; }
  }
  return false;
}

// Nghich: toa do (mm) -> goc khop (do). Tra ve false neu ngoai tam voi / vuot gioi han.
bool inverseKin(float px, float py, int8_t el, float &jx, float &jy) {
  float c2 = (px * px + py * py - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  if (c2 > 1.0001 || c2 < -1.0001) return false;     // ngoai tam voi
  if (c2 > 1.0) c2 = 1.0;
  if (c2 < -1.0) c2 = -1.0;

  float t2 = el * acos(c2);
  float t1 = atan2(py, px) - atan2(L2 * sin(t2), L1 + L2 * cos(t2));

  jx = (t1 * RAD_TO_DEG - OFF1) / SIGN1;
  jy = (t2 * RAD_TO_DEG - OFF2) / SIGN2;
  return fitJoint(jx, 0) && fitJoint(jy, 1);
}

// Di chuyen theo toa do Descartes. X, Y: mm (toa do dau cong cu); Z: mm (truc nang)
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
    Serial.println(F("ERR khong toi duoc: ngoai tam voi hoac vuot gioi han khop (thu lenh k doi khuyu tay)"));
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
  Serial.print(F("CART X="));
  Serial.print(px, 2);
  Serial.print(F(" Y="));
  Serial.print(py, 2);
  Serial.print(F(" Z="));
  Serial.print(jointPos(2), 2);
  Serial.println(F(" mm"));
}

// ============================================================
// 11. SERIAL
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
    Serial.print(' ');
    Serial.print(AXN[i]);
    Serial.print('=');
    Serial.print(jointPos(i), 2);
  }
  Serial.print(F(" | STEPS"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' ');
    Serial.print(AXN[i]);
    Serial.print('=');
    Serial.print(stp[i].currentPosition());
  }
  Serial.print(F(" | HOMED"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' ');
    Serial.print(AXN[i]);
    Serial.print('=');
    Serial.print(homed[i] ? 1 : 0);
  }
  Serial.print(F(" | COUPLING "));
  Serial.println(couplingYX);
}

void printLimits() {
  Serial.print(F("LIM"));
  for (uint8_t i = 0; i < NAX; i++) {
    Serial.print(' ');
    Serial.print(AXN[i]);
    Serial.print('=');
    Serial.print(endstopHit(i) ? 1 : 0);
  }
  Serial.print(F(" ZMAX="));
  Serial.print(zMaxHit() ? 1 : 0);
  Serial.println();
}

// ---- Servo kep ----
// Dat goc dich (bi chan trong khoang GRIP_CLOSE..GRIP_OPEN)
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

// Goi moi vong loop(): xoay servo tung do, KHONG chan nen khong lam khung motor buoc
void gripUpdate() {
  if (gripCur == gripTarget) return;
  if (millis() - gripT < GRIP_STEP_MS) return;
  gripT = millis();
  gripCur += (gripTarget > gripCur) ? 1 : -1;
  gripper.write(gripCur);
}

// ---- Chuoi gap hang (khong chan) ----
void startSeq(const Diem *d, uint8_t n) {
  for (uint8_t i = 0; i < NAX; i++) {
    if (!homed[i]) { Serial.println(F("ERR can HOME truoc")); return; }
  }
  if (moving) { Serial.println(F("ERR dang chay")); return; }
  seq = d;
  seqN = n;
  seqI = 0;
  seqT = millis();
  seqActive = true;
}

// Nang Z den khi cham cong tac Z-MAX (gui ky tu bat ky de huy)
bool zLenMax() {
  const long maxSteps = lround(HOME_MAX_TRAVEL[2] * stepsPerUnit[2]);
  Serial.println(F("Z LEN Z-MAX"));
  runAxis(2, 1, maxSteps, maxSpeed[2], true, false);   // tu dung khi Z-MAX duoc nhan
  if (!limitTripped) {
    Serial.println(F("ERR chua cham Z-MAX (bi huy hoac het hanh trinh)"));
    return false;
  }
  limitTripped = false;
  Serial.print(F("OK Z-MAX, Z="));
  Serial.println(jointPos(2));
  return true;
}

// Goi moi vong loop(): xong buoc truoc (motor + servo) moi sang buoc sau
void seqUpdate() {
  if (!seqActive) return;
  if (moving || gripCur != gripTarget) { seqT = millis(); return; }

  const unsigned long cho = (seqI < seqN) ? seq[seqI].cho : 500;
  if (millis() - seqT < cho) return;

  if (seqI >= seqN) {                 // da gap -> lui ve bang homing: X -> Y -> Z
    seqActive = false;
    if (homeAxis(0) && homeAxis(1) && homeAxis(2)) Serial.println(F("OK GAP XONG"));
    else Serial.println(F("ERR lui ve that bai"));
    return;
  }

  const Diem &d = seq[seqI++];
  Serial.print(F("BUOC "));
  Serial.println(seqI);

  gripSet(d.kep);
  if (d.z == Z_LEN_MAX) {
    const bool ok = zLenMax();        // runAxis goi stopAll() nen phai bat lai seqActive
    seqActive = ok;
  } else {
    const bool  has[NAX] = {true, true, d.z != Z_GIU};
    const float val[NAX] = {d.x, d.y, d.z};
    moveAxes(has, val, false);
  }
  seqT = millis();
}

void printHelp() {
  Serial.println(F("t1 | t2          : gap hop tang 1 | tang 2"));
  Serial.println(F("h | hx hy hz     : homing tat ca (Z,X,Y) | tung truc"));
  Serial.println(F("x45 y30 z10      : di chuyen tuyet doi theo khop"));
  Serial.println(F("r x5 y-3 z2      : di chuyen tuong doi theo khop"));
  Serial.println(F("m x120 y60 z10   : di chuyen toa do Descartes (mm)"));
  Serial.println(F("mr x10 y-5       : toa do Descartes tuong doi"));
  Serial.println(F("f | k            : toa do hien tai | doi khuyu tay"));
  Serial.println(F("o x160 y60       : tinh OFF1, OFF2 tu toa do dau kep luc homing"));
  Serial.println(F("s x200 y-100     : di chuyen theo buoc tho"));
  Serial.println(F("v x1500 | a x2000: toc do | gia toc (buoc/s, buoc/s^2)"));
  Serial.println(F("c0 | c1 | c-1    : bu day dai Y theo X"));
  Serial.println(F("go | gc | g130   : servo kep: mo | dong | dat goc"));
  Serial.println(F("p | l            : vi tri | cong tac"));
  Serial.println(F("!                : dung khan cap"));
  Serial.println(F("e | d            : bat | tat driver"));
  Serial.println(F("X, Y: do; Z: mm. Khi homing, gui ky tu bat ky de huy."));
}

void handleLine(char *line) {
  for (char *p = line; *p; p++) *p = (char)toupper((unsigned char)*p);

  char *cmd = strtok(line, " \t");
  if (cmd == NULL) return;

  bool  has[NAX] = {false, false, false};
  float val[NAX] = {0.0, 0.0, 0.0};

  // Dang gap thi chi nhan lenh dung / xem trang thai
  if (seqActive && strcmp(cmd, "!") != 0 && strcmp(cmd, "D") != 0 &&
      strcmp(cmd, "P") != 0 && strcmp(cmd, "L") != 0) {
    Serial.println(F("ERR dang gap, go ! de dung"));
    return;
  }

  if (strcmp(cmd, "H") == 0) {
    stopAll();
    homeAll();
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
  else if (strcmp(cmd, "F") == 0) {
    printCartesian();
  }
  else if (strcmp(cmd, "K") == 0) {
    elbow = -elbow;
    Serial.print(F("Khuyu tay: "));
    Serial.println(elbow);
  }
  else if (strcmp(cmd, "O") == 0) {
    if (parseAxes(strtok(NULL, " \t"), has, val) && has[0] && has[1]) {
      // Tinh OFF1, OFF2 tu toa do dau kep do duoc luc homing (X = 0, Y = 0).
      // Luu y: ham nay dung OFF1, OFF2 hien tai nen dat OFF1 = 0, OFF2 = 0 truoc khi goi.
      float c2 = (val[0] * val[0] + val[1] * val[1] - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
      if (c2 > 1.0 || c2 < -1.0) {
        Serial.println(F("ERR toa do khong hop le voi L1, L2"));
      } else {
        float t2 = elbow * acos(c2);
        float t1 = atan2(val[1], val[0]) - atan2(L2 * sin(t2), L1 + L2 * cos(t2));
        Serial.print(F("OFF1="));
        Serial.print(t1 * RAD_TO_DEG, 2);
        Serial.print(F("  OFF2="));
        Serial.println(t2 * RAD_TO_DEG, 2);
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
      Serial.print(F("COUPLING "));
      Serial.println(couplingYX);
    } else {
      int k = atoi(arg);
      if (k < -1 || k > 1) {
        Serial.println(F("ERR dung: c0 | c1 | c-1"));
      } else {
        stopAll();
        long yJoint = jointY();                  // giu nguyen goc khop Y
        couplingYX = (int8_t)k;
        stp[1].setCurrentPosition(yJoint + compOf(stp[0].currentPosition()));
        Serial.println(F("OK"));
      }
    }
  }
  else if (cmd[0] == 'G') {
    const char *arg = (cmd[1] != '\0') ? cmd + 1 : strtok(NULL, " \t");
    if (arg == NULL) {
      Serial.print(F("GRIP = "));
      Serial.println(gripCur);
    } else if (arg[0] == 'O') {
      gripSet(GRIP_OPEN);
      Serial.println(F("OK MO"));
    } else if (arg[0] == 'C') {
      gripSet(GRIP_CLOSE);
      Serial.println(F("OK DONG"));
    } else {
      gripSet(atoi(arg));
      Serial.print(F("OK GRIP -> "));
      Serial.println(gripTarget);
    }
  }
  else if (strcmp(cmd, "T1") == 0) { startSeq(TANG1, N_TANG1); }
  else if (strcmp(cmd, "T2") == 0) { startSeq(TANG2, N_TANG2); }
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

void readSerial() {
  static char    buf[80];
  static uint8_t n = 0;

  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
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
}

// ============================================================
// 12. SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  gripper.write(GRIP_START);       // ghi goc truoc khi attach de servo khong giat ve 90 do
  gripper.attach(PIN_SERVO);

  for (uint8_t i = 0; i < NAX; i++) {
    pinMode(PIN_END[i], INPUT_PULLUP);
    stp[i].setEnablePin(PIN_EN[i]);
    stp[i].setPinsInverted(DIR_INVERT[i], false, true);   // ENABLE tich cuc LOW
    stp[i].setMaxSpeed(maxSpeed[i]);
    stp[i].setAcceleration(accel[i]);
    stp[i].disableOutputs();                              // chi bat khi chay / homing
  }
  pinMode(PIN_ZMAX, INPUT_PULLUP);

  Serial.println(F("SCARA san sang. Go ? de xem lenh."));
  Serial.println(F("Go l kiem tra cong tac truoc khi homing."));
}

void loop() {
  readSerial();
  gripUpdate();

  bool busy = false;
  for (uint8_t i = 0; i < NAX; i++) busy |= stp[i].run();

  if (moving) {
    // Bao ve: dung neu truc dang di ve MIN ma cong tac bi nhan (mat buoc / lech goc)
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

    // Bao ve Z-MAX: Z dang di len ma cham cong tac tren -> dung (chi dung, giu vi tri)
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

  seqUpdate();
}