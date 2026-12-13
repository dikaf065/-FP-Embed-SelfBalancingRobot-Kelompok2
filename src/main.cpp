#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <PID_v1.h>
#include <math.h>

#define DEBUGGING

// ====================== PIN DRIVER L298N ======================
#define MOTOR_A_PWM 13  // ENA (PWM kiri)
#define MOTOR_A_IN1 12  // IN1
#define MOTOR_A_IN2 14  // IN2
#define MOTOR_B_IN3 26  // IN3
#define MOTOR_B_IN4 27  // IN4
#define MOTOR_B_PWM 25  // ENB (PWM kanan)
#define PIN_LED      2

// ====================== ORIENTASI IMU (0=X, 1=Y, 2=Z) ======================
#define ACC_UP_IDX      2
#define ACC_UP_SIGN     1
#define ACC_FWD_IDX     1
#define ACC_FWD_SIGN    1
#define GYRO_TILT_IDX   0
#define GYRO_TILT_SIGN  1

// Balik tanda (1 <-> -1) jika robot miring ke depan tapi roda malah mundur
#define INPUT_SIGN     -1

// ====================== PARAMETER TUNING AWAL ======================
double BALANCE_KP = 24.0;
double BALANCE_KI = 10.0;       // sedikit KI untuk membantu menahan beban depan
double BALANCE_KD = 1.1;

// Penguat ekstra saat robot jatuh ke arah depan (1.0 = normal, 1.2..1.6 = lebih kuat ke depan)
// Ubah tanda (1 <-> -1) di FWD_DIR_SIGN jika arah "depan" di pidInput ternyata negatif
#define FWD_DIR_SIGN    1.0
double FWD_BOOST_GAIN = 1.30;

double angleOffset = 0.0;
float  MOTORSLACK_A = 45.0f;
float  MOTORSLACK_B = 45.0f;
float  SLACK_DEADBAND = 1.5f;

// ====================== FILTER & SAFETY ======================
#define LOOP_US        5000     // 5 ms = 200 Hz
#define COMP_ALPHA     0.97f
#define GYRO_LSB       131.0f   // +/-250 dps
#define FALL_ANGLE     42.0f
#define RECOVER_ANGLE  5.0f
#define GYRO_D_ALPHA   0.70f
#define PID_OUT_LIMIT  255.0
#define PWM_MAX_OUT    255

MPU6050 mpu;
int16_t raw[6];                 // ax, ay, az, gx, gy, gz
float gyroBias[3] = {0, 0, 0};
float angle = 0.0f;
float tiltDeg = 0.0f;
float gyroRateFilt = 0.0f;
unsigned long lastUs = 0;

bool imuReady = false;
bool runEnabled = true;
bool fallen = false;
bool firstSample = true;

double fwdDirSign = FWD_DIR_SIGN;
double pidInput = 0.0, pidPIOutput = 0.0, pidOutput = 0.0, pidSetpoint = 0.0;
int motorSpeedA = 0, motorSpeedB = 0;

// PID_v1 menangani P + I (dengan anti-windup internal).
// Suku D dihitung langsung dari laju gyro terfilter agar bebas noise akselerometer & jitter millis().
PID balancePid(&pidInput, &pidPIOutput, &pidSetpoint, BALANCE_KP, BALANCE_KI, 0.0, DIRECT);

void readIMU();
float accelAngle();
void calibrateIMU();
double applyForwardBoost(double inVal, double outVal);
int applySlack(double cmd, float slack);
void motorspeed(int speedA, int speedB);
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

  Wire.begin(21, 22);
  Wire.setClock(400000);

  mpu.initialize();
  delay(50);

  uint8_t whoami = 0;
  I2Cdev::readByte(0x68, 0x75, &whoami);
  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoami, HEX);

  if (whoami != 0x68 && whoami != 0x70 && whoami != 0x71 && whoami != 0x73 && whoami != 0x74) {
    Serial.println("Peringatan: WHO_AM_I tidak biasa, tetap lanjut...");
  }

  mpu.setFullScaleGyroRange(0);   // +/-250 dps
  mpu.setFullScaleAccelRange(0);  // +/-2 g
  mpu.setDLPFMode(3);             // low-pass ~42 Hz
  imuReady = true;

  balancePid.SetOutputLimits(-PID_OUT_LIMIT, PID_OUT_LIMIT);
  balancePid.SetSampleTime(5);
  balancePid.SetMode(MANUAL);

  calibrateIMU();
  lastUs = micros();

  Serial.println("Perintah Serial: kp <v> | ki <v> | kd <v> | off <v> | trim <v> | fboost <v> | fdir <1|-1> | slack <v> | cal | stop | start | show");
}

void loop() {
  handleSerial();

  if (!imuReady) {
    motorspeed(0, 0);
    return;
  }

  unsigned long now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;
  if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

  readIMU();

  float accDeg = accelAngle();
  float tiltRate = GYRO_TILT_SIGN * ((float)raw[3 + GYRO_TILT_IDX] - gyroBias[GYRO_TILT_IDX]) / GYRO_LSB;

  if (firstSample) {
    angle = accDeg;
    gyroRateFilt = 0.0f;
    firstSample = false;
  } else {
    angle = COMP_ALPHA * (angle + tiltRate * dt) + (1.0f - COMP_ALPHA) * accDeg;
  }

  tiltDeg = angle - (float)angleOffset;
  pidInput = INPUT_SIGN * (double)tiltDeg;

  float gyroInputRate = INPUT_SIGN * tiltRate;
  gyroRateFilt = GYRO_D_ALPHA * gyroRateFilt + (1.0f - GYRO_D_ALPHA) * gyroInputRate;

  if (!runEnabled || fabsf(tiltDeg) > FALL_ANGLE) {
    if (!fallen) {
      balancePid.SetMode(MANUAL);
      fallen = true;
    }
    pidPIOutput = 0.0;
    pidOutput = 0.0;
    gyroRateFilt = 0.0f;
    motorSpeedA = 0;
    motorSpeedB = 0;
    motorspeed(0, 0);
    digitalWrite(PIN_LED, LOW);
  } else if (fallen) {
    // Tunggu robot kembali tegak dekat 0 derajat sebelum aktif lagi (histeresis & anti-windup)
    if (fabsf(tiltDeg) <= RECOVER_ANGLE) {
      pidPIOutput = 0.0;
      pidOutput = 0.0;
      gyroRateFilt = 0.0f;
      balancePid.SetMode(AUTOMATIC);
      fallen = false;
    } else {
      motorSpeedA = 0;
      motorSpeedB = 0;
      motorspeed(0, 0);
      digitalWrite(PIN_LED, LOW);
    }
  }

  if (runEnabled && !fallen) {
    balancePid.Compute();
    double dTerm = -BALANCE_KD * (double)gyroRateFilt;
    pidOutput = pidPIOutput + dTerm;
    if (pidOutput > PID_OUT_LIMIT) pidOutput = PID_OUT_LIMIT;
    if (pidOutput < -PID_OUT_LIMIT) pidOutput = -PID_OUT_LIMIT;

    double boostedOut = applyForwardBoost(pidInput, pidOutput);
    motorSpeedA = applySlack(boostedOut, MOTORSLACK_A);
    motorSpeedB = applySlack(boostedOut, MOTORSLACK_B);
    motorspeed(motorSpeedA, motorSpeedB);
    digitalWrite(PIN_LED, HIGH);
  }

#ifdef DEBUGGING
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.print("Tilt:"); Serial.print(tiltDeg, 2);
    Serial.print("\tIn:"); Serial.print(pidInput, 2);
    Serial.print("\tOut:"); Serial.print(pidOutput, 1);
    Serial.print("\tMA:"); Serial.print(motorSpeedA);
    Serial.print("\tMB:"); Serial.println(motorSpeedB);
  }
#endif
}

void readIMU() {
  mpu.getMotion6(&raw[0], &raw[1], &raw[2], &raw[3], &raw[4], &raw[5]);
}

float accelAngle() {
  float up  = ACC_UP_SIGN  * (float)raw[ACC_UP_IDX];
  float fwd = ACC_FWD_SIGN * (float)raw[ACC_FWD_IDX];
  return atan2f(fwd, up) * 180.0f / PI;
}

void calibrateIMU() {
  motorspeed(0, 0);
  balancePid.SetMode(MANUAL);
  pidPIOutput = 0.0;
  pidOutput = 0.0;
  gyroRateFilt = 0.0f;
  fallen = true;

  Serial.println("Pegang robot TEGAK di titik seimbang & DIAM selama kalibrasi...");
  // Kedip LED sebagai penanda persiapan 2.5 detik tanpa harus melihat Serial Monitor
  for (int i = 0; i < 10; i++) {
    digitalWrite(PIN_LED, (i % 2 == 0) ? HIGH : LOW);
    delay(250);
  }
  digitalWrite(PIN_LED, LOW);

  const int N = 500;
  long sum[3] = {0, 0, 0};
  for (int i = 0; i < N; i++) {
    readIMU();
    sum[0] += raw[3];
    sum[1] += raw[4];
    sum[2] += raw[5];
    delay(2);
  }
  for (int i = 0; i < 3; i++) {
    gyroBias[i] = (float)sum[i] / N;
  }

  float accSum = 0.0f;
  const int M = 300;
  for (int i = 0; i < M; i++) {
    readIMU();
    accSum += accelAngle();
    delay(2);
  }
  angleOffset = (double)(accSum / M);
  angle = (float)angleOffset;
  tiltDeg = 0.0f;
  pidInput = 0.0;
  firstSample = false;

  if (runEnabled) {
    balancePid.SetMode(AUTOMATIC);
    fallen = false;
    digitalWrite(PIN_LED, HIGH);
  }
  lastUs = micros();

  Serial.print("Kalibrasi selesai. Bias gyro: ");
  Serial.print(gyroBias[GYRO_TILT_IDX], 2);
  Serial.print(" | angleOffset: ");
  Serial.println(angleOffset, 2);
}

// Menambah tenaga hanya saat robot condong ke depan dan output mengoreksi ke arah berlawanan
double applyForwardBoost(double inVal, double outVal) {
  bool fallingForward = (fwdDirSign * inVal) > 0.0;
  bool restoringDir = (inVal * outVal) < 0.0;
  if (!fallingForward || !restoringDir || FWD_BOOST_GAIN <= 1.0) return outVal;

  double boosted = outVal * FWD_BOOST_GAIN;
  if (boosted > PID_OUT_LIMIT) boosted = PID_OUT_LIMIT;
  if (boosted < -PID_OUT_LIMIT) boosted = -PID_OUT_LIMIT;
  return boosted;
}

int applySlack(double cmd, float slack) {
  if (fabs(cmd) < (double)SLACK_DEADBAND) return 0;
  double val = (cmd > 0.0) ? (cmd + (double)slack) : (cmd - (double)slack);
  if (val > (double)PWM_MAX_OUT) val = (double)PWM_MAX_OUT;
  if (val < -(double)PWM_MAX_OUT) val = -(double)PWM_MAX_OUT;
  return (int)val;
}

void motorspeed(int speedA, int speedB) {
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
        double v = valStr.toFloat();

        if (cmd == "kp" && sp > 0) {
          BALANCE_KP = (v < 0.0) ? 0.0 : v;
          balancePid.SetTunings(BALANCE_KP, BALANCE_KI, 0.0);
          Serial.print("KP = "); Serial.println(BALANCE_KP);
        } else if (cmd == "ki" && sp > 0) {
          BALANCE_KI = (v < 0.0) ? 0.0 : v;
          balancePid.SetTunings(BALANCE_KP, BALANCE_KI, 0.0);
          Serial.print("KI = "); Serial.println(BALANCE_KI);
        } else if (cmd == "kd" && sp > 0) {
          BALANCE_KD = (v < 0.0) ? 0.0 : v;
          Serial.print("KD = "); Serial.println(BALANCE_KD);
        } else if (cmd == "off" && sp > 0) {
          angleOffset = v;
          Serial.print("angleOffset = "); Serial.println(angleOffset);
        } else if (cmd == "trim" && sp > 0) {
          angleOffset += v;
          Serial.print("angleOffset = "); Serial.println(angleOffset);
        } else if (cmd == "fboost" && sp > 0) {
          FWD_BOOST_GAIN = (v < 1.0) ? 1.0 : v;
          Serial.print("FWD_BOOST_GAIN = "); Serial.println(FWD_BOOST_GAIN);
        } else if (cmd == "fdir" && sp > 0) {
          fwdDirSign = (v >= 0.0) ? 1.0 : -1.0;
          Serial.print("FWD_DIR_SIGN = "); Serial.println(fwdDirSign, 0);
        } else if (cmd == "slack" && sp > 0) {
          MOTORSLACK_A = (float)v;
          MOTORSLACK_B = (float)v;
          Serial.print("MOTORSLACK = "); Serial.println(v);
        } else if (cmd == "cal") {
          calibrateIMU();
        } else if (cmd == "stop") {
          runEnabled = false;
          balancePid.SetMode(MANUAL);
          pidPIOutput = 0.0;
          pidOutput = 0.0;
          gyroRateFilt = 0.0f;
          fallen = true;
          motorspeed(0, 0);
          digitalWrite(PIN_LED, LOW);
          Serial.println("STOP");
        } else if (cmd == "start") {
          runEnabled = true;
          firstSample = true;
          fallen = true;
          pidPIOutput = 0.0;
          pidOutput = 0.0;
          gyroRateFilt = 0.0f;
          Serial.println("START");
        } else if (cmd == "show") {
          Serial.print("KP:"); Serial.print(BALANCE_KP);
          Serial.print(" KI:"); Serial.print(BALANCE_KI);
          Serial.print(" KD:"); Serial.print(BALANCE_KD);
          Serial.print(" FBOOST:"); Serial.print(FWD_BOOST_GAIN, 2);
          Serial.print(" FDIR:"); Serial.print(fwdDirSign, 0);
          Serial.print(" OFF:"); Serial.print(angleOffset, 2);
          Serial.print(" SA:"); Serial.print(MOTORSLACK_A, 1);
          Serial.print(" SB:"); Serial.println(MOTORSLACK_B, 1);
        }
      }
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }
}