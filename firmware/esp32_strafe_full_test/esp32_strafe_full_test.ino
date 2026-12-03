// ============================================================================
//  TEST BAM XUNG HET CO (PWM 255/255 @ 1 kHz) - DI NGANG TRAI
//    - FL (Truoc-Trai) : LUI  HET CO (-255)
//    - RR (Sau-Phai)   : LUI  HET CO (-255)
//    - FR (Truoc-Phai) : TIEN HET CO (+255)
//    - RL (Sau-Trai)   : TIEN HET CO (+255)
//  * Tu dong cho 3 giay sau khi cap nguon/reset roi CHAY LUON!
//  * Mo Serial Monitor 115200 (tuy chon):
//      0 hoac Space : DUNG
//      a            : Chay lai (FL/RR LUI, FR/RL TIEN)
//      d            : Dao nguoc (FL/RR TIEN, FR/RL LUI)
//      dc           : Doi giua PWM 255 (1kHz) <-> digitalWrite HIGH (100% DC)
// ============================================================================

#include <Arduino.h>

enum { FL = 0, FR = 1, RL = 2, RR = 3, N = 4 };

// So do chan khop 100% firmware chinh
const uint8_t PIN_FWD[N] = {27, 32, 25, 13};
const uint8_t PIN_REV[N] = {14, 33, 26,  5};

// Chieu quay chuan da can tren xe (+1/-1 sao cho >0 la TIEN, <0 la LUI)
const int8_t MOTOR_DIR[N] = {1, -1, 1, -1};

const uint32_t PWM_FREQ = 1000; // 1 kHz toi uu cho L298N
const uint8_t  PWM_BITS = 8;    // 0..255

#if ESP_ARDUINO_VERSION_MAJOR < 3
const uint8_t CH_FWD[N] = {0, 1, 2, 3};
const uint8_t CH_REV[N] = {4, 5, 6, 7};
#endif

bool use_pure_dc = false;
int cur_cmd[N] = {0, 0, 0, 0};

void setupOutputs() {
  for (int i = 0; i < N; i++) {
    if (use_pure_dc) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcDetach(PIN_FWD[i]);
      ledcDetach(PIN_REV[i]);
#else
      ledcDetachPin(PIN_FWD[i]);
      ledcDetachPin(PIN_REV[i]);
#endif
      pinMode(PIN_FWD[i], OUTPUT);
      pinMode(PIN_REV[i], OUTPUT);
      digitalWrite(PIN_FWD[i], LOW);
      digitalWrite(PIN_REV[i], LOW);
    } else {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcDetach(PIN_FWD[i]);
      ledcDetach(PIN_REV[i]);
      ledcAttach(PIN_FWD[i], PWM_FREQ, PWM_BITS);
      ledcAttach(PIN_REV[i], PWM_FREQ, PWM_BITS);
#else
      ledcSetup(CH_FWD[i], PWM_FREQ, PWM_BITS);
      ledcSetup(CH_REV[i], PWM_FREQ, PWM_BITS);
      ledcAttachPin(PIN_FWD[i], CH_FWD[i]);
      ledcAttachPin(PIN_REV[i], CH_REV[i]);
#endif
    }
  }
}

void writeMotor(int i, int spd) {
  int s = constrain(spd * MOTOR_DIR[i], -255, 255);
  int f = (s > 0) ? s : 0;
  int r = (s < 0) ? -s : 0;

  if (use_pure_dc) {
    digitalWrite(PIN_FWD[i], f > 0 ? HIGH : LOW);
    digitalWrite(PIN_REV[i], r > 0 ? HIGH : LOW);
  } else {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_FWD[i], f);
    ledcWrite(PIN_REV[i], r);
#else
    ledcWrite(CH_FWD[i], f);
    ledcWrite(CH_REV[i], r);
#endif
  }
}

void applyWheels(int fl, int fr, int rl, int rr, const char *label) {
  cur_cmd[FL] = fl;
  cur_cmd[FR] = fr;
  cur_cmd[RL] = rl;
  cur_cmd[RR] = rr;
  for (int i = 0; i < N; i++) writeMotor(i, cur_cmd[i]);
  Serial.printf(">> [%s | %s] FL=%+d, FR=%+d, RL=%+d, RR=%+d\n",
                label, use_pure_dc ? "PURE DC HIGH" : "PWM 1kHz",
                fl, fr, rl, rr);
}

void setup() {
  Serial.begin(115200);
  setupOutputs();
  applyWheels(0, 0, 0, 0, "DUNG - CHO 3s");

  for (int k = 3; k >= 1; k--) {
    Serial.printf("Chuan bi chay sau %d giay...\n", k);
    delay(1000);
  }

  // CHAY HET CO: FL LUI (-255), FR TIEN (+255), RL TIEN (+255), RR LUI (-255)
  applyWheels(-255, +255, +255, -255, "FL/RR LUI - FR/RL TIEN (MAX 255)");
}

void loop() {
  static String buf = "";
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == ' ') {
      applyWheels(0, 0, 0, 0, "DUNG");
      buf = "";
    } else if (c == '\n' || c == '\r') {
      buf.trim();
      buf.toLowerCase();
      if (buf == "0" || buf == "x" || buf == "s") {
        applyWheels(0, 0, 0, 0, "DUNG");
      } else if (buf == "a") {
        applyWheels(-255, +255, +255, -255, "FL/RR LUI - FR/RL TIEN (MAX 255)");
      } else if (buf == "d") {
        applyWheels(+255, -255, -255, +255, "FL/RR TIEN - FR/RL LUI (MAX 255)");
      } else if (buf == "dc") {
        use_pure_dc = !use_pure_dc;
        setupOutputs();
        applyWheels(cur_cmd[FL], cur_cmd[FR], cur_cmd[RL], cur_cmd[RR],
                    use_pure_dc ? "CHUYEN SANG PURE DC" : "CHUYEN SANG PWM 1kHz");
      }
      buf = "";
    } else if (buf.length() < 16) {
      buf += c;
    }
  }
}

