/**
 * @file    ramps16_test_tool.ino
 * @brief   Cong cu test nhanh Limit Switch, Chieu quay & Dong co tren RAMPS 1.5 / 1.6 (Mega 2560)
 *          KHONG can thu vien ngoai (chay thang bang xung STEP/DIR).
 *
 * Serial Monitor: 115200 baud (Newline hay No line ending deu nhan!)
 *
 * Lenh nhanh:
 *   l             : bat/tat in lien tuc 6 cong tac (X-, X+, Y-, Y+, Z-, Z+)
 *   x+  | x-      : nhich motor X +800 / -800 buoc (hoac go kem so buoc: x-1500, x+400)
 *   y+  | y-      : nhich motor Y +800 / -800 buoc (hoac y-1500, y+400)
 *   z+  | z-      : nhich motor Z +1600 / -1600 buoc (~2mm, hoac z-4000)
 *   e   | d       : bat (giu cung) | tat (tha long) ca 3 driver
 *   ?             : hien lai bang lenh
 *
 * Quy tac kiem tra chieu cho scara_ramps16.ino:
 *   - Chieu AM (x-, y-, z-) PHAI chay VE PHIA cong tac hanh trinh (X-, Y-, Z-).
 *   - Truc nao chay RA XA cong tac -> dao true <-> false trong DIR_INVERT ben duoi.
 */

#include <Arduino.h>

// ============================================================
// CAU HINH CHIEU (DONG BO TRUC TIEP VOI scara_ramps16.ino)
//                              X     Y      Z
const bool DIR_INVERT[3] = {true, false, false};

// Chan RAMPS 1.5 / 1.6 (Arduino Mega 2560)
const uint8_t PIN_STEP[3] = {54, 60, 46};   // X, Y, Z
const uint8_t PIN_DIR[3]  = {55, 61, 48};
const uint8_t PIN_EN[3]   = {38, 56, 62};   // Tich cuc LOW
const char    AX_NAME[3]  = {'X', 'Y', 'Z'};

// 6 cong Limit Switch tren RAMPS 1.5 / 1.6
const uint8_t LIM_PIN[6]  = {3, 2, 14, 15, 18, 19};
const char*   LIM_NAME[6] = {"X-(D3)", "X+(D2)", "Y-(D14)", "Y+(D15)", "Z-(D18)", "Z+(D19)"};

// Buoc nhich mac dinh & thoi gian moi xung (us - cang lon cang cham an toan)
const long          DEF_STEPS[3] = {800, 800, 1600};  // X ~7.5 do, Y ~8 do, Z ~2 mm (32 vi buoc)
const unsigned int  STEP_US[3]   = {900, 900, 450};   // toc do cham em, khong truot buoc

bool watchLimits = false;
unsigned long lastLimPrintMs = 0;
uint8_t lastLimMask = 0xFF;

inline bool limHit(uint8_t idx) {
  return digitalRead(LIM_PIN[idx]) == LOW;  // cong tac 2 chan C+NO: bam = LOW (1)
}

void printLimits() {
  Serial.print(F("LIM: "));
  for (uint8_t i = 0; i < 6; i++) {
    Serial.print(LIM_NAME[i]);
    Serial.print('=');
    Serial.print(limHit(i) ? 1 : 0);
    Serial.print(F("  "));
  }
  Serial.println();
}

void enableAll(bool on) {
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(PIN_EN[i], on ? LOW : HIGH);
  }
  Serial.println(on ? F("OK: DA BAT 3 DRIVER (motor giu cung)") : F("OK: DA TAT 3 DRIVER (tha long)"));
}

// Chay thu 1 truc: dirSign = +1 hoac -1; tu dong dung neu cham cong tac cung chieu!
void jogAxis(uint8_t ax, int8_t dirSign, long steps) {
  if (steps <= 0) steps = DEF_STEPS[ax];

  // Bat driver truc nay
  digitalWrite(PIN_EN[ax], LOW);
  delay(5);

  // Set chieu quay (co tinh DIR_INVERT giong AccelStepper)
  bool dirHigh = (dirSign > 0);
  if (DIR_INVERT[ax]) dirHigh = !dirHigh;
  digitalWrite(PIN_DIR[ax], dirHigh ? HIGH : LOW);
  delayMicroseconds(20);

  Serial.print(F("JOG "));
  Serial.print(AX_NAME[ax]);
  Serial.print(dirSign > 0 ? F(" +") : F(" -"));
  Serial.print(steps);
  Serial.print(F(" buoc (DIR_PIN="));
  Serial.print(dirHigh ? F("HIGH") : F("LOW"));
  Serial.println(F(")..."));

  // Cong tac bao ve: MIN = X-(0), Y-(2), Z-(4); Z-MAX = Z+(5)
  const uint8_t minLimIdx = ax * 2;
  long done = 0;
  bool hitStop = false;

  for (long s = 0; s < steps; s++) {
    // Bao ve: dang chay am (-) ma cham cong tac MIN -> DUNG NGAY
    if (dirSign < 0 && limHit(minLimIdx)) {
      Serial.print(F("  [DUNG AN TOAN] Cham cong tac "));
      Serial.println(LIM_NAME[minLimIdx]);
      hitStop = true;
      break;
    }
    // Bao ve Z di len (+) cham Z+
    if (ax == 2 && dirSign > 0 && limHit(5)) {
      Serial.println(F("  [DUNG AN TOAN] Cham cong tac Z+(D19)"));
      hitStop = true;
      break;
    }
    // Gui phim bat ky de dung khan cap
    if (Serial.available() > 0) {
      while (Serial.available() > 0) Serial.read();
      Serial.println(F("  [HUY KHAN CAP]"));
      hitStop = true;
      break;
    }

    digitalWrite(PIN_STEP[ax], HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_STEP[ax], LOW);
    delayMicroseconds(STEP_US[ax]);
    done++;
  }

  Serial.print(F("XONG ")); Serial.print(AX_NAME[ax]);
  Serial.print(F(": da chay ")); Serial.print(done); Serial.println(F(" buoc."));
  if (!hitStop && dirSign < 0) {
    Serial.print(F("-> Kiem tra: neu ")); Serial.print(AX_NAME[ax]);
    Serial.println(F(" chay VE PHIA cong tac la DUNG; neu chay RA XA -> dao DIR_INVERT!"));
  }
}

void printHelp() {
  Serial.println(F("================================================"));
  Serial.println(F("  TOOL TEST RAMPS 1.6 (LIMIT + CHIEU + MOTOR)"));
  Serial.println(F("================================================"));
  Serial.println(F("  l          : bat/tat theo doi 6 cong tac (0=nha, 1=bam)"));
  Serial.println(F("  x+ / x-    : nhich X +800 / -800 buoc (vd: x-1500)"));
  Serial.println(F("  y+ / y-    : nhich Y +800 / -800 buoc (vd: y-1500)"));
  Serial.println(F("  z+ / z-    : nhich Z +1600 / -1600 buoc (~2mm, vd: z-4000)"));
  Serial.println(F("  e  / d     : bat / tat 3 driver"));
  Serial.println(F("  ?          : xem lai huong dan"));
  Serial.print(F("DIR_INVERT hien tai: X=")); Serial.print(DIR_INVERT[0] ? "true" : "false");
  Serial.print(F("  Y=")); Serial.print(DIR_INVERT[1] ? "true" : "false");
  Serial.print(F("  Z=")); Serial.println(DIR_INVERT[2] ? "true" : "false");
  printLimits();
}

void handleCmd(char *s) {
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return;
  for (char *p = s; *p; p++) *p = (char)toupper((unsigned char)*p);

  if (s[0] == 'L' && s[1] == '\0') {
    watchLimits = !watchLimits;
    Serial.println(watchLimits ? F("[BAT theo doi 6 cong tac - bam thu tung cai, go l de tat]") : F("[TAT theo doi cong tac]"));
    printLimits();
  } else if (s[0] == 'E' && s[1] == '\0') {
    enableAll(true);
  } else if (s[0] == 'D' && s[1] == '\0') {
    enableAll(false);
  } else if (s[0] == '?') {
    printHelp();
  } else if ((s[0] == 'X' || s[0] == 'Y' || s[0] == 'Z') && (s[1] == '+' || s[1] == '-')) {
    uint8_t ax = (s[0] == 'X') ? 0 : ((s[0] == 'Y') ? 1 : 2);
    int8_t dir = (s[1] == '+') ? 1 : -1;
    long steps = (s[2] != '\0') ? atol(s + 2) : DEF_STEPS[ax];
    jogAxis(ax, dir, steps);
  } else {
    Serial.print(F("Lenh sai: ")); Serial.println(s);
    Serial.println(F("Dung: l | x+ | x- | y+ | y- | z+ | z- | e | d | ?"));
  }
}

void readSerial() {
  static char buf[32];
  static uint8_t n = 0;
  static unsigned long lastRx = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    lastRx = millis();
    if (c == '\n' || c == '\r') {
      if (n > 0) { buf[n] = '\0'; n = 0; handleCmd(buf); }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
  if (n > 0 && millis() - lastRx >= 80UL) {
    buf[n] = '\0'; n = 0; handleCmd(buf);
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(PIN_STEP[i], OUTPUT);
    pinMode(PIN_DIR[i], OUTPUT);
    pinMode(PIN_EN[i], OUTPUT);
    digitalWrite(PIN_STEP[i], LOW);
    digitalWrite(PIN_EN[i], HIGH); // tat driver luc moi bat nguon
  }
  for (uint8_t i = 0; i < 6; i++) {
    pinMode(LIM_PIN[i], INPUT_PULLUP);
  }
  delay(300);
  printHelp();
}

void loop() {
  readSerial();

  // In khi co cong tac doi trang thai (hoac dinh ky moi 300ms khi dang bat watchLimits)
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 6; i++) {
    if (limHit(i)) mask |= (1 << i);
  }
  if (mask != lastLimMask) {
    lastLimMask = mask;
    printLimits();
    lastLimPrintMs = millis();
  } else if (watchLimits && (millis() - lastLimPrintMs >= 300UL)) {
    lastLimPrintMs = millis();
    printLimits();
  }
}

