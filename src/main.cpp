#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <PID_v1.h>

#define DEBUGGING  // Hapus tanda // di depan define ini jika tidak ingin data di Serial Monitor

// ====================== PIN DRIVER L298N ======================
#define MOTOR_A_PWM 13  // ENA
#define MOTOR_A_IN1 12  // IN1
#define MOTOR_A_IN2 14  // IN2
#define MOTOR_B_IN3 26  // IN3
#define MOTOR_B_IN4 27  // IN4
#define MOTOR_B_PWM 25  // ENB

// ====================== KONFIGURASI ORIENTASI IMU ======================
// Index sumbu: 0 = X, 1 = Y, 2 = Z
//
// Default di bawah ini untuk kasus: PCB MPU6050 TERPASANG DATAR (sumbu Z menghadap atas),
// robot jatuh maju/mundur dengan berputar di SUMBU Y.
//
// Jika pemasanganmu beda, cukup ubah 8 baris ini (lihat langkah menentukan sumbu di penjelasan).
#define ACC_UP_IDX      2    // sumbu accel yang menunjuk "atas" saat robot tegak (nilai ~ +/-16384)
#define ACC_UP_SIGN     1    // 1 atau -1 (ikuti tanda nilai accel saat robot tegak)
#define ACC_FWD_IDX     0    // sumbu accel searah robot jatuh (maju/mundur)
#define ACC_FWD_SIGN   -1    // 1 atau -1
#define GYRO_TILT_IDX   1    // sumbu gyro tempat robot berputar saat jatuh (Y)
#define GYRO_TILT_SIGN  1    // 1 atau -1
#define GYRO_YAW_IDX    2    // sumbu gyro vertikal (untuk belok/yaw)
#define GYRO_YAW_SIGN   1    // 1 atau -1

// Jika robot mendorong roda ke arah yang SALAH (menjauh dari arah jatuh), ubah 1 <-> -1
#define INPUT_SIGN     -1

// ====================== PID ======================
// Konstanta PID awal (wajib tuning ulang sesuai berat robotmu)
#define BALANCE_KP 20.0
#define BALANCE_KI 80.0
#define BALANCE_KD 1.2

#define ROTATION_KP 10.0
#define ROTATION_KI 0.0
#define ROTATION_KD 0.5

// Batas PWM & kompensasi deadzone motor kuning
#define BALANCE_PID_MIN -255
#define BALANCE_PID_MAX 255
float MOTORSLACK_A = 35;  // PWM minimal saat motor kiri mulai berputar
float MOTORSLACK_B = 35;  // PWM minimal saat motor kanan mulai berputar

// ====================== FILTER ======================
#define LOOP_US        5000     // periode loop 5 ms (200 Hz)
#define COMP_ALPHA     0.98f    // bobot gyro pada complementary filter
#define GYRO_LSB       131.0f   // sensitivitas gyro +/-250 dps
#define FALL_ANGLE     45.0f    // motor mati jika miring lebih dari ini

MPU6050 mpu;
int16_t raw[6];                 // ax, ay, az, gx, gy, gz
float gyroBias[3] = {0, 0, 0};  // bias gyro per sumbu (satuan raw)
float angle = 0;                // sudut miring hasil filter (derajat)
float angleOffset = 0;          // sudut saat robot tegak seimbang (hasil kalibrasi)
float yaw = 0;                  // sudut yaw hasil integrasi gyro
unsigned long lastUs = 0;
bool fallen = false;

double input, out, setpoint = 0;
double yinput, yout, ysetpoint = 0;
int MotorAspeed, MotorBspeed;

PID pid(&input, &out, &setpoint, BALANCE_KP, BALANCE_KI, BALANCE_KD, DIRECT);
PID rot(&yinput, &yout, &ysetpoint, ROTATION_KP, ROTATION_KI, ROTATION_KD, DIRECT);

void init_imu();
void init_mot();
void readIMU();
float accelAngle();
void calibrateIMU();
double compensate_slack(double yOutput, double Output, bool isMotorA);
void motorspeed(int speedA, int speedB);

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);  // Fast I2C 400 kHz

  init_mot();
  init_imu();
  calibrateIMU();

  pid.SetMode(AUTOMATIC);
  pid.SetOutputLimits(-210, 210);
  pid.SetSampleTime(5);

  rot.SetMode(AUTOMATIC);
  rot.SetOutputLimits(-20, 20);
  rot.SetSampleTime(5);

  lastUs = micros();
}

void loop() {
  unsigned long now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;

  readIMU();

  // --- Sudut kemiringan (complementary filter) ---
  float tiltRate = GYRO_TILT_SIGN * (raw[3 + GYRO_TILT_IDX] - gyroBias[GYRO_TILT_IDX]) / GYRO_LSB;
  float yawRate  = GYRO_YAW_SIGN  * (raw[3 + GYRO_YAW_IDX]  - gyroBias[GYRO_YAW_IDX])  / GYRO_LSB;

  angle = COMP_ALPHA * (angle + tiltRate * dt) + (1.0f - COMP_ALPHA) * accelAngle();
  yaw  += yawRate * dt;

  input  = INPUT_SIGN * (angle - angleOffset);
  yinput = yaw;

  // --- Safety cutoff ---
  if (fabs(angle - angleOffset) > FALL_ANGLE) {
    if (!fallen) {                 // reset PID (hapus akumulasi integral) saat jatuh
      pid.SetMode(MANUAL);
      rot.SetMode(MANUAL);
      fallen = true;
    }
    out = 0; yout = 0; yaw = 0;
    MotorAspeed = 0; MotorBspeed = 0;
    motorspeed(0, 0);
  } else {
    if (fallen) {                  // robot sudah berdiri kembali
      pid.SetMode(AUTOMATIC);
      rot.SetMode(AUTOMATIC);
      fallen = false;
    }
    pid.Compute();
    rot.Compute();
    MotorAspeed = compensate_slack(yout, out, true);
    MotorBspeed = compensate_slack(yout, out, false);
    motorspeed(MotorAspeed, MotorBspeed);
  }

#ifdef DEBUGGING
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 50) {
    lastPrint = millis();
    Serial.print("Angle: "); Serial.print(angle - angleOffset);
    Serial.print("\tPID Out: "); Serial.print(out);
    Serial.print("\tMotA: "); Serial.print(MotorAspeed);
    Serial.print("\tMotB: "); Serial.println(MotorBspeed);
  }
#endif
}

// ====================== IMU ======================
void init_imu() {
  mpu.initialize();

  uint8_t whoami = 0;
  I2Cdev::readByte(0x68, 0x75, &whoami);  // register WHO_AM_I
  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoami, HEX);

  if (whoami != 0x68 && whoami != 0x70 && whoami != 0x71 && whoami != 0x73) {
    Serial.println("IMU tidak dikenali! Cek wiring SDA/SCL, VCC, GND.");
    while (1) delay(1000);
  }

  mpu.setFullScaleGyroRange(0);   // +/-250 dps
  mpu.setFullScaleAccelRange(0);  // +/-2 g
  mpu.setDLPFMode(3);             // low-pass gyro ~42 Hz
  Serial.println("IMU siap!");
}

void readIMU() {
  mpu.getMotion6(&raw[0], &raw[1], &raw[2], &raw[3], &raw[4], &raw[5]);
}

// Sudut kemiringan dari accelerometer (derajat), berdasarkan konfigurasi orientasi
float accelAngle() {
  float up  = ACC_UP_SIGN  * (float)raw[ACC_UP_IDX];
  float fwd = ACC_FWD_SIGN * (float)raw[ACC_FWD_IDX];
  return atan2f(fwd, up) * 180.0f / PI;
}

// Kalibrasi: (1) bias gyro saat diam, (2) titik tegak/seimbang
void calibrateIMU() {
  Serial.println("Pegang robot TEGAK di titik seimbang & DIAM selama kalibrasi...");
  delay(3000);

  // 1) Bias gyro (rata-rata saat diam)
  const int N = 500;
  long sum[3] = {0, 0, 0};
  for (int i = 0; i < N; i++) {
    readIMU();
    sum[0] += raw[3]; sum[1] += raw[4]; sum[2] += raw[5];
    delay(3);
  }
  for (int i = 0; i < 3; i++) gyroBias[i] = (float)sum[i] / N;

  // 2) Titik tegak: rata-rata sudut accel saat robot dipegang tegak
  float accSum = 0;
  const int M = 300;
  for (int i = 0; i < M; i++) {
    readIMU();
    accSum += accelAngle();
    delay(3);
  }
  angleOffset = accSum / M;
  angle = angleOffset;
  yaw = 0;

  Serial.print("Kalibrasi selesai. Offset sudut tegak: ");
  Serial.println(angleOffset);
}

// ====================== MOTOR ======================
void init_mot() {
  pinMode(MOTOR_A_PWM, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN3, OUTPUT);
  pinMode(MOTOR_B_IN4, OUTPUT);
  pinMode(MOTOR_B_PWM, OUTPUT);
  motorspeed(0, 0);
}

double compensate_slack(double yOutput, double Output, bool isMotorA) {
  if (isMotorA) {
    Output = (Output >= 0) ? (Output + MOTORSLACK_A - yOutput) : (Output - MOTORSLACK_A - yOutput);
  } else {
    Output = (Output >= 0) ? (Output + MOTORSLACK_B + yOutput) : (Output - MOTORSLACK_B + yOutput);
  }
  return constrain(Output, BALANCE_PID_MIN, BALANCE_PID_MAX);
}

void motorspeed(int speedA, int speedB) {
  // Motor A (Kiri)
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

  // Motor B (Kanan)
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