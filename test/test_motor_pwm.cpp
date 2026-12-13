#include <Arduino.h>

// ====================== PIN DRIVER L298N ======================
#define MOTOR_A_PWM    13  // ENA (PWM kiri)
#define MOTOR_A_IN1    12  // IN1
#define MOTOR_A_IN2    14  // IN2
#define MOTOR_B_IN3    26  // IN3
#define MOTOR_B_IN4    27  // IN4
#define MOTOR_B_PWM    25  // ENB (PWM kanan)
#define PIN_LED        2

// ====================== PARAMETER PWM & DEADZONE ======================
#define PWM_MAX_OUT     255
#define MOTORSLACK_REF  45
#define DZ_MAX_PWM      120
#define DZ_STEP         5
#define DZ_STEP_MS      600

#define RAMP_STEP       15
#define RAMP_STEP_MS    150

enum TestMode {
  MODE_MANUAL,
  MODE_AUTO,
  MODE_DEADZONE_A,
  MODE_DEADZONE_B,
  MODE_DEADZONE_BOTH
};

struct AutoStep {
  const char* label;
  int speedA;
  int speedB;
  unsigned long durationMs;
};

const AutoStep AUTO_STEPS[] = {
  {"[AUTO 1/6] Motor A (Kiri) Maju",        120,    0, 1500},
  {"[AUTO] Jeda",                             0,    0,  800},
  {"[AUTO 2/6] Motor A (Kiri) Mundur",     -120,    0, 1500},
  {"[AUTO] Jeda",                             0,    0,  800},
  {"[AUTO 3/6] Motor B (Kanan) Maju",         0,  120, 1500},
  {"[AUTO] Jeda",                             0,    0,  800},
  {"[AUTO 4/6] Motor B (Kanan) Mundur",       0, -120, 1500},
  {"[AUTO] Jeda",                             0,    0,  800},
  {"[AUTO 5/6] Kedua Motor Maju",           140,  140, 1500},
  {"[AUTO] Jeda",                             0,    0,  800},
  {"[AUTO 6/6] Kedua Motor Mundur",        -140, -140, 1500},
  {"[AUTO] Jeda sebelum Ramp PWM",            0,    0,  800}
};
const size_t AUTO_STEP_COUNT = sizeof(AUTO_STEPS) / sizeof(AUTO_STEPS[0]);

TestMode mode = MODE_MANUAL;
int curSpeedA = 0;
int curSpeedB = 0;

// State untuk MODE_AUTO
size_t autoIdx = 0;
bool autoInRamp = false;
bool autoRampDown = false;
int autoRampPwm = 0;
unsigned long autoTimerMs = 0;

// State untuk MODE_DEADZONE_*
int dzPwm = 0;
unsigned long dzTimerMs = 0;

void motorspeed(int speedA, int speedB);
void stopAll();
void startAutoTest();
void startDeadzoneTest(TestMode dzMode);
void updateAutoTest();
void updateDeadzoneTest();
void printMenu();
void handleSerial();

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(MOTOR_A_PWM, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN3, OUTPUT);
  pinMode(MOTOR_B_IN4, OUTPUT);
  pinMode(MOTOR_B_PWM, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  motorspeed(0, 0);

  Serial.println();
  Serial.println("====================================================");
  Serial.println("     TES PWM, ARAH, & DEADZONE MOTOR DC (L298N)     ");
  Serial.println("====================================================");
  Serial.println("[PERINGATAN] Angkat roda robot dari permukaan sebelum memulai tes motor!");
  Serial.print("Referensi MOTORSLACK di src/main.cpp: ");
  Serial.println(MOTORSLACK_REF);
  printMenu();
}

void loop() {
  handleSerial();

  switch (mode) {
    case MODE_AUTO:
      updateAutoTest();
      break;
    case MODE_DEADZONE_A:
    case MODE_DEADZONE_B:
    case MODE_DEADZONE_BOTH:
      updateDeadzoneTest();
      break;
    case MODE_MANUAL:
    default:
      break;
  }
}

void motorspeed(int speedA, int speedB) {
  speedA = constrain(speedA, -PWM_MAX_OUT, PWM_MAX_OUT);
  speedB = constrain(speedB, -PWM_MAX_OUT, PWM_MAX_OUT);

  if (speedA > 0) {
    digitalWrite(MOTOR_A_IN1, HIGH);
    digitalWrite(MOTOR_A_IN2, LOW);
  } else if (speedA < 0) {
    digitalWrite(MOTOR_A_IN1, LOW);
    digitalWrite(MOTOR_A_IN2, HIGH);
  } else {
    digitalWrite(MOTOR_A_IN1, LOW);
    digitalWrite(MOTOR_A_IN2, LOW);
  }
  analogWrite(MOTOR_A_PWM, abs(speedA));

  if (speedB > 0) {
    digitalWrite(MOTOR_B_IN3, HIGH);
    digitalWrite(MOTOR_B_IN4, LOW);
  } else if (speedB < 0) {
    digitalWrite(MOTOR_B_IN3, LOW);
    digitalWrite(MOTOR_B_IN4, HIGH);
  } else {
    digitalWrite(MOTOR_B_IN3, LOW);
    digitalWrite(MOTOR_B_IN4, LOW);
  }
  analogWrite(MOTOR_B_PWM, abs(speedB));

  curSpeedA = speedA;
  curSpeedB = speedB;
  digitalWrite(PIN_LED, (speedA != 0 || speedB != 0) ? HIGH : LOW);
}

void stopAll() {
  mode = MODE_MANUAL;
  motorspeed(0, 0);
  Serial.println("[STOP] Semua motor berhenti (PWM = 0).");
}

void startAutoTest() {
  mode = MODE_AUTO;
  autoIdx = 0;
  autoInRamp = false;
  autoRampDown = false;
  autoRampPwm = 0;
  autoTimerMs = millis();

  Serial.println();
  Serial.println("Memulai pengujian otomatis (ketik 'stop' atau 's' untuk berhenti darurat)...");
  Serial.print(AUTO_STEPS[0].label);
  Serial.print(" | MA="); Serial.print(AUTO_STEPS[0].speedA);
  Serial.print(" MB="); Serial.println(AUTO_STEPS[0].speedB);
  motorspeed(AUTO_STEPS[0].speedA, AUTO_STEPS[0].speedB);
}

void startDeadzoneTest(TestMode dzMode) {
  mode = dzMode;
  dzPwm = 0;
  dzTimerMs = millis();

  Serial.println();
  Serial.print("Memulai Deadzone Test ");
  if (dzMode == MODE_DEADZONE_A) {
    Serial.println("(Motor A / Kiri)");
  } else if (dzMode == MODE_DEADZONE_B) {
    Serial.println("(Motor B / Kanan)");
  } else {
    Serial.println("(Kedua Motor)");
  }
  Serial.println("Catat nilai PWM saat roda mulai berputar stabil (ketik 'stop' untuk berhenti).");
  Serial.print("Deadzone Test | PWM: ");
  Serial.println(dzPwm);

  if (dzMode == MODE_DEADZONE_A) {
    motorspeed(dzPwm, 0);
  } else if (dzMode == MODE_DEADZONE_B) {
    motorspeed(0, dzPwm);
  } else {
    motorspeed(dzPwm, dzPwm);
  }
}

void updateAutoTest() {
  unsigned long now = millis();

  if (!autoInRamp) {
    if (now - autoTimerMs < AUTO_STEPS[autoIdx].durationMs) return;
    autoIdx++;
    autoTimerMs = now;

    if (autoIdx < AUTO_STEP_COUNT) {
      Serial.print(AUTO_STEPS[autoIdx].label);
      Serial.print(" | MA="); Serial.print(AUTO_STEPS[autoIdx].speedA);
      Serial.print(" MB="); Serial.println(AUTO_STEPS[autoIdx].speedB);
      motorspeed(AUTO_STEPS[autoIdx].speedA, AUTO_STEPS[autoIdx].speedB);
    } else {
      autoInRamp = true;
      autoRampDown = false;
      autoRampPwm = 0;
      Serial.println("[AUTO RAMP] Ramp PWM Halus Maju (0 -> 255 -> 0)...");
      motorspeed(0, 0);
    }
    return;
  }

  if (now - autoTimerMs < RAMP_STEP_MS) return;
  autoTimerMs = now;

  if (!autoRampDown) {
    autoRampPwm += RAMP_STEP;
    if (autoRampPwm >= PWM_MAX_OUT) {
      autoRampPwm = PWM_MAX_OUT;
      autoRampDown = true;
    }
  } else {
    autoRampPwm -= RAMP_STEP;
    if (autoRampPwm <= 0) {
      autoRampPwm = 0;
      motorspeed(0, 0);
      mode = MODE_MANUAL;
      Serial.println("[AUTO] Pengujian otomatis selesai. Pastikan arah putaran kedua roda sudah benar.");
      return;
    }
  }

  Serial.print("[RAMP] PWM: ");
  Serial.println(autoRampPwm);
  motorspeed(autoRampPwm, autoRampPwm);
}

void updateDeadzoneTest() {
  unsigned long now = millis();
  if (now - dzTimerMs < DZ_STEP_MS) return;
  dzTimerMs = now;

  dzPwm += DZ_STEP;
  if (dzPwm > DZ_MAX_PWM) {
    motorspeed(0, 0);
    mode = MODE_MANUAL;
    Serial.println("[DONE] Deadzone Test selesai. Masukkan nilai PWM minimum ke MOTORSLACK_A / MOTORSLACK_B.");
    return;
  }

  Serial.print("Deadzone Test | PWM: ");
  Serial.println(dzPwm);

  if (mode == MODE_DEADZONE_A) {
    motorspeed(dzPwm, 0);
  } else if (mode == MODE_DEADZONE_B) {
    motorspeed(0, dzPwm);
  } else {
    motorspeed(dzPwm, dzPwm);
  }
}

void printMenu() {
  Serial.println("Perintah Serial:");
  Serial.println("  auto        -> Uji arah A/B + kedua motor + ramp PWM 0->255->0");
  Serial.println("  dz          -> Cari deadzone kedua motor (PWM 0->120)");
  Serial.println("  dza         -> Cari deadzone Motor A / kiri (PWM 0->120)");
  Serial.println("  dzb         -> Cari deadzone Motor B / kanan (PWM 0->120)");
  Serial.println("  a <pwm>     -> Set manual Motor A (-255..255)");
  Serial.println("  b <pwm>     -> Set manual Motor B (-255..255)");
  Serial.println("  both <pwm>  -> Set manual kedua motor (-255..255)");
  Serial.println("  stop / s    -> Berhenti darurat (PWM = 0)");
  Serial.println("  help / h    -> Tampilkan menu ini");
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length() > 0) {
        int sp = line.indexOf(' ');
        String cmd = (sp > 0) ? line.substring(0, sp) : line;
        String valStr = (sp > 0) ? line.substring(sp + 1) : "";
        cmd.toLowerCase();
        int val = valStr.toInt();

        if (cmd == "stop" || cmd == "s") {
          stopAll();
        } else if (cmd == "auto") {
          startAutoTest();
        } else if (cmd == "dz") {
          startDeadzoneTest(MODE_DEADZONE_BOTH);
        } else if (cmd == "dza") {
          startDeadzoneTest(MODE_DEADZONE_A);
        } else if (cmd == "dzb") {
          startDeadzoneTest(MODE_DEADZONE_B);
        } else if (cmd == "a" && sp > 0) {
          mode = MODE_MANUAL;
          motorspeed(val, curSpeedB);
          Serial.print("[MANUAL] Motor A = "); Serial.print(curSpeedA);
          Serial.print(" | Motor B = "); Serial.println(curSpeedB);
        } else if (cmd == "b" && sp > 0) {
          mode = MODE_MANUAL;
          motorspeed(curSpeedA, val);
          Serial.print("[MANUAL] Motor A = "); Serial.print(curSpeedA);
          Serial.print(" | Motor B = "); Serial.println(curSpeedB);
        } else if (cmd == "both" && sp > 0) {
          mode = MODE_MANUAL;
          motorspeed(val, val);
          Serial.print("[MANUAL] Kedua motor = "); Serial.println(curSpeedA);
        } else if (cmd == "help" || cmd == "h") {
          printMenu();
        } else {
          Serial.print("Perintah tidak dikenal: ");
          Serial.println(line);
          printMenu();
        }
      }
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }
}
