#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <math.h>

// ====================== KONFIGURASI I2C & IMU ======================
#define I2C_SDA        21
#define I2C_SCL        22
#define I2C_FREQ       400000
#define MPU_ADDR       0x68
#define REG_WHO_AM_I   0x75
#define PIN_LED        2

// ====================== PIN MOTOR (DINONAKTIFKAN SAAT TES IMU) ======================
#define MOTOR_A_PWM    13  // ENA (PWM kiri)
#define MOTOR_A_IN1    12  // IN1
#define MOTOR_A_IN2    14  // IN2
#define MOTOR_B_IN3    26  // IN3
#define MOTOR_B_IN4    27  // IN4
#define MOTOR_B_PWM    25  // ENB (PWM kanan)

// ====================== ORIENTASI IMU (0=X, 1=Y, 2=Z) ======================
#define ACC_UP_IDX      2
#define ACC_UP_SIGN     1
#define ACC_FWD_IDX     1
#define ACC_FWD_SIGN    1
#define GYRO_TILT_IDX   0
#define GYRO_TILT_SIGN  1

// ====================== FILTER & SAMPLING ======================
#define LOOP_US           5000     // 5 ms = 200 Hz
#define COMP_ALPHA        0.97f
#define GYRO_LSB          131.0f   // +/-250 dps
#define ACCEL_LSB         16384.0f // +/-2 g
#define GYRO_CAL_SAMPLES  500
#define ACC_CAL_SAMPLES   300
#define UPRIGHT_LED_DEG   2.0f

enum TelemetryMode {
  MODE_FILTER,
  MODE_RAW
};

MPU6050 mpu;
int16_t raw[6] = {0, 0, 0, 0, 0, 0}; // ax, ay, az, gx, gy, gz
float gyroBias[3] = {0.0f, 0.0f, 0.0f};
float accMean[3]  = {0.0f, 0.0f, 0.0f};
double angleOffset = 0.0;
float angle = 0.0f;
float tiltDeg = 0.0f;
unsigned long lastUs = 0;

bool imuReady = false;
bool firstSample = true;
TelemetryMode telemetryMode = MODE_FILTER;

void disableMotors();
int  scanI2C();
void printWhoAmI(uint8_t id);
void readIMU();
float accelAngle();
void runCalibration();
void printCalibrationReport();
void printHelp();
void handleSerial();

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  disableMotors();

  Serial.println();
  Serial.println("====================================================");
  Serial.println("   TES & KALIBRASI SENSOR IMU (MPU-6050/6500/9250)  ");
  Serial.println("====================================================");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_FREQ);

  int found = scanI2C();
  if (found == 0) {
    Serial.println("[ERROR] Tidak ada perangkat I2C ditemukan! Periksa kabel SDA(21), SCL(22), 3V3, dan GND.");
    imuReady = false;
    return;
  }

  mpu.initialize();
  delay(50);

  uint8_t whoami = 0;
  I2Cdev::readByte(MPU_ADDR, REG_WHO_AM_I, &whoami);
  printWhoAmI(whoami);

  mpu.setFullScaleGyroRange(0);   // +/-250 dps
  mpu.setFullScaleAccelRange(0);  // +/-2 g
  mpu.setDLPFMode(3);             // low-pass ~42 Hz
  imuReady = true;

  runCalibration();
  printHelp();
  lastUs = micros();
}

void loop() {
  handleSerial();

  if (!imuReady) {
    digitalWrite(PIN_LED, LOW);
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
    firstSample = false;
  } else {
    angle = COMP_ALPHA * (angle + tiltRate * dt) + (1.0f - COMP_ALPHA) * accDeg;
  }

  tiltDeg = angle - (float)angleOffset;
  digitalWrite(PIN_LED, (fabsf(tiltDeg) <= UPRIGHT_LED_DEG) ? HIGH : LOW);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    if (telemetryMode == MODE_FILTER) {
      Serial.print("AccDeg:");   Serial.print(accDeg, 2);
      Serial.print("\tGyroRate:"); Serial.print(tiltRate, 2);
      Serial.print("\tCompDeg:");  Serial.print(angle, 2);
      Serial.print("\tTiltDeg:");  Serial.println(tiltDeg, 2);
    } else {
      Serial.print("AX:");  Serial.print(raw[0]);
      Serial.print("\tAY:"); Serial.print(raw[1]);
      Serial.print("\tAZ:"); Serial.print(raw[2]);
      Serial.print("\tGX:"); Serial.print(raw[3]);
      Serial.print("\tGY:"); Serial.print(raw[4]);
      Serial.print("\tGZ:"); Serial.println(raw[5]);
    }
  }
}

void disableMotors() {
  pinMode(MOTOR_A_PWM, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN3, OUTPUT);
  pinMode(MOTOR_B_IN4, OUTPUT);
  pinMode(MOTOR_B_PWM, OUTPUT);

  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_A_PWM, LOW);
  digitalWrite(MOTOR_B_IN3, LOW);
  digitalWrite(MOTOR_B_IN4, LOW);
  digitalWrite(MOTOR_B_PWM, LOW);
}

int scanI2C() {
  Serial.println("Memindai bus I2C (0x03 - 0x77)...");
  int count = 0;
  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.print("  -> Ditemukan perangkat di alamat 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      count++;
    }
  }
  Serial.print("Total perangkat I2C terdeteksi: ");
  Serial.println(count);
  return count;
}

void printWhoAmI(uint8_t id) {
  Serial.print("WHO_AM_I (0x75): 0x");
  if (id < 16) Serial.print("0");
  Serial.print(id, HEX);
  Serial.print(" -> ");

  switch (id) {
    case 0x68:
      Serial.println("MPU-6050 terdeteksi.");
      break;
    case 0x70:
      Serial.println("MPU-6500 terdeteksi.");
      break;
    case 0x71:
      Serial.println("MPU-9250 terdeteksi.");
      break;
    case 0x73:
      Serial.println("MPU-9255 terdeteksi.");
      break;
    case 0x74:
      Serial.println("MPU-6515 terdeteksi.");
      break;
    default:
      Serial.println("Peringatan: WHO_AM_I tidak biasa, tetap lanjut...");
      break;
  }
}

void readIMU() {
  mpu.getMotion6(&raw[0], &raw[1], &raw[2], &raw[3], &raw[4], &raw[5]);
}

float accelAngle() {
  float up  = ACC_UP_SIGN  * (float)raw[ACC_UP_IDX];
  float fwd = ACC_FWD_SIGN * (float)raw[ACC_FWD_IDX];
  return atan2f(fwd, up) * 180.0f / PI;
}

void runCalibration() {
  digitalWrite(PIN_LED, LOW);
  Serial.println();
  Serial.println("Pegang robot TEGAK di titik seimbang & DIAM selama kalibrasi...");
  delay(2500);

  double gyroSum[3] = {0.0, 0.0, 0.0};
  for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
    readIMU();
    gyroSum[0] += raw[3];
    gyroSum[1] += raw[4];
    gyroSum[2] += raw[5];
    delay(2);
  }
  for (int i = 0; i < 3; i++) {
    gyroBias[i] = (float)(gyroSum[i] / GYRO_CAL_SAMPLES);
  }

  double accSum[3] = {0.0, 0.0, 0.0};
  double angSum = 0.0;
  for (int i = 0; i < ACC_CAL_SAMPLES; i++) {
    readIMU();
    accSum[0] += raw[0];
    accSum[1] += raw[1];
    accSum[2] += raw[2];
    angSum += accelAngle();
    delay(2);
  }
  for (int i = 0; i < 3; i++) {
    accMean[i] = (float)(accSum[i] / ACC_CAL_SAMPLES);
  }
  angleOffset = angSum / ACC_CAL_SAMPLES;
  angle = (float)angleOffset;
  firstSample = false;

  printCalibrationReport();
}

void printCalibrationReport() {
  const char axisName[3] = {'X', 'Y', 'Z'};

  Serial.println("--------------- LAPORAN KALIBRASI IMU ---------------");
  Serial.println("Bias Giroskop (rata-rata 500 sampel):");
  for (int i = 0; i < 3; i++) {
    Serial.print("  G"); Serial.print(axisName[i]);
    Serial.print(": "); Serial.print(gyroBias[i], 2);
    Serial.print(" LSB ("); Serial.print(gyroBias[i] / GYRO_LSB, 3);
    Serial.println(" deg/s)");
  }

  Serial.println("Rata-rata Akselerometer (300 sampel):");
  for (int i = 0; i < 3; i++) {
    Serial.print("  A"); Serial.print(axisName[i]);
    Serial.print(": "); Serial.print(accMean[i], 2);
    Serial.print(" LSB ("); Serial.print(accMean[i] / ACCEL_LSB, 3);
    Serial.println(" g)");
  }

  float accUpG = (ACC_UP_SIGN * accMean[ACC_UP_IDX]) / ACCEL_LSB;
  Serial.print("angleOffset : ");
  Serial.print(angleOffset, 2);
  Serial.println(" deg");

  Serial.print("Cek sumbu vertikal (ACC_UP=");
  Serial.print(axisName[ACC_UP_IDX]);
  Serial.print(", sign=");
  Serial.print(ACC_UP_SIGN);
  Serial.print("): ");
  Serial.print(accUpG, 3);
  Serial.print(" g -> ");
  if (fabsf(accUpG - 1.0f) < 0.25f) {
    Serial.println("OK (mendekati +1.0 g)");
  } else {
    Serial.println("PERIKSA orientasi ACC_UP_IDX / ACC_UP_SIGN!");
  }
  Serial.println("-----------------------------------------------------");
}

void printHelp() {
  Serial.println("Perintah Serial: cal | filter | raw | show | help");
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      line.toLowerCase();
      if (line.length() > 0) {
        if (line == "cal") {
          if (imuReady) {
            runCalibration();
          } else {
            Serial.println("[ERROR] IMU belum siap.");
          }
        } else if (line == "filter") {
          telemetryMode = MODE_FILTER;
          Serial.println("Mode telemetri: FILTER (AccDeg, GyroRate, CompDeg, TiltDeg)");
        } else if (line == "raw") {
          telemetryMode = MODE_RAW;
          Serial.println("Mode telemetri: RAW (AX, AY, AZ, GX, GY, GZ)");
        } else if (line == "show") {
          printCalibrationReport();
        } else if (line == "help") {
          printHelp();
        } else {
          Serial.print("Perintah tidak dikenal: ");
          Serial.println(line);
          printHelp();
        }
      }
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }
}
