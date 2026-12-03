// ============================================================================
//  TEST PWM MAX (255/255 & PURE DC HIGH) CHO ROBOT MECANUM 4 BÁNH ESP32
//  - KHÔNG PID, KHÔNG IMU, KHÔNG GIỚI HẠN TỐC ĐỘ 0.6 m/s
//  - Xuất thẳng PWM 255 (hoặc digitalWrite HIGH thuần DC) xuống 2 mạch L298N
//  - Đo tốc độ thực tế (RPM & rad/s) từ 4 Encoder mỗi 0.5 giây qua Serial 115200
// ============================================================================
//  Sơ đồ chân (khớp 100% firmware chính esp32_mecanum_pid/src/main.cpp):
//    L298N #1 (TRÁI) : FL IN3=27 IN4=14 | RL IN1=25 IN2=26
//    L298N #2 (PHẢI) : FR IN1=32 IN2=33 | RR IN3=13 IN4=5
//    Encoder TRÁI    : FL A=18 B=19     | RL A=16 B=17
//    Encoder PHẢI    : FR A=34 B=35     | RR A=23 B=4
// ============================================================================

#include <Arduino.h>
#include "driver/gpio.h"

enum { FL = 0, FR = 1, RL = 2, RR = 3, N = 4 };
const char *NAME[N] = {"FL", "FR", "RL", "RR"};

const uint8_t PIN_FWD[N] = {27, 32, 25, 13};
const uint8_t PIN_REV[N] = {14, 33, 26, 5};
const uint8_t ENC_A[N]   = {18, 34, 16, 23};
const uint8_t ENC_B[N]   = {19, 35, 17, 4};

const int8_t MOTOR_DIR[N] = {1, -1, 1, -1};
const int8_t ENC_SIGN[N]  = {1, -1, 1, -1};
const float WHEEL_CPR[N]  = {893.8f, 900.2f, 897.6f, 897.4f};

#if ESP_ARDUINO_VERSION_MAJOR < 3
const uint8_t CH_FWD[N] = {0, 1, 2, 3};
const uint8_t CH_REV[N] = {4, 5, 6, 7};
#endif

// Cấu hình PWM hiện tại
uint32_t pwm_freq = 1000;   // Mặc định 1 kHz (tối ưu cho L298N; gõ 'f20' để so sánh 20 kHz)
const uint8_t PWM_BITS = 8; // 0..255
int test_pwm = 255;         // Mặc định MAX 255/255 (100%)
bool use_pure_dc = false;   // true: dùng digitalWrite HIGH/LOW thuần (không băm PWM) để đo áp tối đa tuyệt đối

// Trạng thái lệnh 4 bánh (-255..+255)
int wheel_cmd[N] = {0, 0, 0, 0};
const char *mode_label = "DUNG";

// Encoder ISR
volatile int32_t cnt[N] = {0, 0, 0, 0};
volatile uint8_t prevSt[N] = {0, 0, 0, 0};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

int32_t last_cnt[N] = {0, 0, 0, 0};
uint32_t last_print_ms = 0;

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

void attachMotorOutputs() {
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
      ledcAttach(PIN_FWD[i], pwm_freq, PWM_BITS);
      ledcAttach(PIN_REV[i], pwm_freq, PWM_BITS);
#else
      ledcSetup(CH_FWD[i], pwm_freq, PWM_BITS);
      ledcSetup(CH_REV[i], pwm_freq, PWM_BITS);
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

void applyAll() {
  for (int i = 0; i < N; i++) {
    writeMotor(i, wheel_cmd[i]);
  }
}

void setWheels(int fl, int fr, int rl, int rr, const char *label) {
  wheel_cmd[FL] = fl;
  wheel_cmd[FR] = fr;
  wheel_cmd[RL] = rl;
  wheel_cmd[RR] = rr;
  mode_label = label;
  applyAll();
  Serial.printf(">> [%s] PWM=[FL:%+d, FR:%+d, RL:%+d, RR:%+d] | %s\n",
                mode_label, fl, fr, rl, rr,
                use_pure_dc ? "PURE DC (digitalWrite HIGH)" :
                (String("PWM ") + pwm_freq + " Hz").c_str());
}

void printHelp() {
  Serial.println("\n============================================================");
  Serial.println("   TEST PWM MAX 4 BANH MECANUM ESP32 (KHONG PID / KHONG IMU)");
  Serial.println("============================================================");
  Serial.println("  Lenh chay 4 banh (o muc test_pwm hien tai, mac dinh 255):");
  Serial.println("    w       : TIEN  (+ + + +)");
  Serial.println("    s       : LUI   (- - - -)");
  Serial.println("    a       : NGANG TRAI (- + + -) [chu X]");
  Serial.println("    d       : NGANG PHAI (+ - - +) [chu X]");
  Serial.println("    q       : XOAY TRAI  (- + - +)");
  Serial.println("    e       : XOAY PHAI  (+ - + -)");
  Serial.println("    0 / x   : DUNG TAT CA");
  Serial.println("  Test rieng tung banh:");
  Serial.println("    1 / 2 / 3 / 4    : Quay TIEN rieng FL / FR / RL / RR");
  Serial.println("    1- / 2- / 3- / 4-: Quay LUI  rieng FL / FR / RL / RR");
  Serial.println("  Chinh PWM & che do kich L298N:");
  Serial.println("    p255    : Dat muc PWM (vd: p150, p200, p255)");
  Serial.println("    f1      : Doi tan so PWM ve 1000 Hz (khuyen dung L298N)");
  Serial.println("    f20     : Doi tan so PWM ve 20000 Hz (so sanh sut ap)");
  Serial.println("    dc      : Bat/Tat PURE DC (digitalWrite HIGH = 100% DC)");
  Serial.println("    h       : In lai huong dan");
  Serial.println("============================================================\n");
}

void handleLine(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "0" || cmd == "x" || cmd == "stop") {
    setWheels(0, 0, 0, 0, "DUNG");
  } else if (cmd == "w") {
    setWheels(test_pwm, test_pwm, test_pwm, test_pwm, "TIEN MAX");
  } else if (cmd == "s") {
    setWheels(-test_pwm, -test_pwm, -test_pwm, -test_pwm, "LUI MAX");
  } else if (cmd == "a") {
    setWheels(-test_pwm, test_pwm, test_pwm, -test_pwm, "NGANG TRAI");
  } else if (cmd == "d") {
    setWheels(test_pwm, -test_pwm, -test_pwm, test_pwm, "NGANG PHAI");
  } else if (cmd == "q") {
    setWheels(-test_pwm, test_pwm, -test_pwm, test_pwm, "XOAY TRAI");
  } else if (cmd == "e") {
    setWheels(test_pwm, -test_pwm, test_pwm, -test_pwm, "XOAY PHAI");
  } else if (cmd == "1") {
    setWheels(test_pwm, 0, 0, 0, "TEST FL (+)");
  } else if (cmd == "2") {
    setWheels(0, test_pwm, 0, 0, "TEST FR (+)");
  } else if (cmd == "3") {
    setWheels(0, 0, test_pwm, 0, "TEST RL (+)");
  } else if (cmd == "4") {
    setWheels(0, 0, 0, test_pwm, "TEST RR (+)");
  } else if (cmd == "1-") {
    setWheels(-test_pwm, 0, 0, 0, "TEST FL (-)");
  } else if (cmd == "2-") {
    setWheels(0, -test_pwm, 0, 0, "TEST FR (-)");
  } else if (cmd == "3-") {
    setWheels(0, 0, -test_pwm, 0, "TEST RL (-)");
  } else if (cmd == "4-") {
    setWheels(0, 0, 0, -test_pwm, "TEST RR (-)");
  } else if (cmd.startsWith("p")) {
    int val = constrain(cmd.substring(1).toInt(), 0, 255);
    test_pwm = val;
    Serial.printf(">> Da dat test_pwm = %d / 255 (%.0f%%). Gui lai w/s/a/d/1..4 de chay.\n",
                  test_pwm, test_pwm * 100.0f / 255.0f);
  } else if (cmd == "f1") {
    use_pure_dc = false;
    pwm_freq = 1000;
    attachMotorOutputs();
    applyAll();
    Serial.println(">> Da chuyen PWM = 1000 Hz (1 kHz)");
  } else if (cmd == "f20") {
    use_pure_dc = false;
    pwm_freq = 20000;
    attachMotorOutputs();
    applyAll();
    Serial.println(">> Da chuyen PWM = 20000 Hz (20 kHz)");
  } else if (cmd == "dc") {
    use_pure_dc = !use_pure_dc;
    attachMotorOutputs();
    applyAll();
    Serial.printf(">> Che do PURE DC (digitalWrite HIGH): %s\n",
                  use_pure_dc ? "BAT (100% DC khong bam xung)" : "TAT (dung PWM)");
  } else if (cmd == "h" || cmd == "?") {
    printHelp();
  } else {
    Serial.printf("Khong hieu lenh '%s'. Go 'h' de xem danh sach lenh.\n", cmd.c_str());
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  attachMotorOutputs();

  for (int i = 0; i < N; i++) {
    pinMode(ENC_A[i], ENC_A[i] >= 34 ? INPUT : INPUT_PULLUP);
    pinMode(ENC_B[i], ENC_B[i] >= 34 ? INPUT : INPUT_PULLUP);
    prevSt[i] = (gpio_get_level((gpio_num_t)ENC_A[i]) << 1) |
                gpio_get_level((gpio_num_t)ENC_B[i]);
    attachInterruptArg(ENC_A[i], isrEnc, (void *)(intptr_t)i, CHANGE);
    attachInterruptArg(ENC_B[i], isrEnc, (void *)(intptr_t)i, CHANGE);
    last_cnt[i] = readCnt(i);
  }

  setWheels(0, 0, 0, 0, "DUNG");
  printHelp();
  last_print_ms = millis();
}

void loop() {
  static String buf = "";
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) {
        handleLine(buf);
        buf = "";
      }
    } else if (c == ' ') {
      handleLine("0");
      buf = "";
    } else if (buf.length() < 32) {
      buf += c;
    }
  }

  uint32_t now = millis();
  if (now - last_print_ms >= 500) {
    float dt = (now - last_print_ms) / 1000.0f;
    last_print_ms = now;

    bool any_cmd = (wheel_cmd[0] || wheel_cmd[1] || wheel_cmd[2] || wheel_cmd[3]);
    float rpm[N], rads[N];
    bool any_move = false;
    for (int i = 0; i < N; i++) {
      int32_t c = readCnt(i);
      int32_t dc = c - last_cnt[i];
      last_cnt[i] = c;
      float rev_s = ((float)dc / dt) / WHEEL_CPR[i];
      rpm[i] = rev_s * 60.0f;
      rads[i] = rev_s * 2.0f * PI;
      if (abs(dc) > 2) any_move = true;
    }

    if (any_cmd || any_move) {
      Serial.printf("[%s | %s] RPM: FL=%+.0f FR=%+.0f RL=%+.0f RR=%+.0f | rad/s: FL=%+.1f FR=%+.1f RL=%+.1f RR=%+.1f\n",
                    mode_label,
                    use_pure_dc ? "DC" : (String(pwm_freq / 1000) + "kHz").c_str(),
                    rpm[FL], rpm[FR], rpm[RL], rpm[RR],
                    rads[FL], rads[FR], rads[RL], rads[RR]);
    }
  }
}

