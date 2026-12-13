# Direktori Pengujian & Kalibrasi (`test/`)

Direktori ini berisi kode kalibrasi dan pengujian subsistem **terpisah** (sensor IMU dan motor DC L298N) untuk memverifikasi perangkat keras sebelum menjalankan firmware kendali keseimbangan utama di [`src/main.cpp`](../src/main.cpp).

---

## Daftar File Pengujian

| File | Tujuan Pengujian | Output Utama |
| :--- | :--- | :--- |
| `test_imu_calibration.cpp` | Scan alamat I2C, cek register `WHO_AM_I`, kalibrasi bias giroskop (`gyroBias`), penentuan titik tegak (`angleOffset`), verifikasi orientasi sumbu, serta pemantauan *Complementary Filter* (200 Hz). | Nilai `gyroBias`, `angleOffset`, pembacaan `raw` 6-axis, dan sudut `AccDeg` / `GyroRate` / `CompDeg` / `TiltDeg`. |
| `test_motor_pwm.cpp` | Uji arah putaran Motor A (kiri) & Motor B (kanan), uji *ramp* PWM 8-bit L298N, dan pencarian ambang *deadzone* gesekan statis (`MOTORSLACK_A` / `MOTORSLACK_B`). | Verifikasi arah kabel motor serta nilai PWM minimum agar roda mulai berputar stabil. |

---

## Ringkasan Pinout Hardware

Konfigurasi pin pada seluruh file uji disamakan persis dengan [`src/main.cpp`](../src/main.cpp):

| Pin ESP32 | Komponen | Pin Target | Fungsi |
| :--- | :--- | :--- | :--- |
| GPIO 21 | MPU-9250/6500 (kompatibel MPU-6050) | SDA | I2C Data (*Fast-mode* 400 kHz) |
| GPIO 22 | MPU-9250/6500 (kompatibel MPU-6050) | SCL | I2C Clock (400 kHz) |
| GPIO 13 | L298N | ENA | `MOTOR_A_PWM` (PWM kiri, 8-bit) |
| GPIO 12 | L298N | IN1 | `MOTOR_A_IN1` (arah motor kiri 1) |
| GPIO 14 | L298N | IN2 | `MOTOR_A_IN2` (arah motor kiri 2) |
| GPIO 26 | L298N | IN3 | `MOTOR_B_IN3` (arah motor kanan 1) |
| GPIO 27 | L298N | IN4 | `MOTOR_B_IN4` (arah motor kanan 2) |
| GPIO 25 | L298N | ENB | `MOTOR_B_PWM` (PWM kanan, 8-bit) |
| GPIO 2 | LED Onboard | `PIN_LED` | Indikator status pengujian |

- **Alamat I2C IMU:** `0x68` (register `WHO_AM_I` = `0x75`)
- **Baud Rate Serial Monitor / Plotter:** `115200 bps`

---

## Cara Menjalankan di PlatformIO

Karena file di dalam `test/` berupa program Arduino standalone (`setup()` dan `loop()`), bukan *unit test* Unity, jalankan dengan salah satu cara berikut:

1. **Menggunakan PlatformIO (direkomendasikan):**
   - Cadangkan terlebih dahulu `src/main.cpp` (misalnya salin ke `main.cpp.bak` di luar folder `src/`).
   - Salin file uji yang diinginkan ke `src/main.cpp`:
     - Untuk kalibrasi IMU: salin `test/test_imu_calibration.cpp` ke `src/main.cpp`.
     - Untuk uji PWM motor: salin `test/test_motor_pwm.cpp` ke `src/main.cpp`.
   - Build dan unggah ke ESP32:
     ```bash
     pio run -t upload
     ```
   - Buka Serial Monitor pada baud rate `115200`:
     ```bash
     pio device monitor -b 115200
     ```
   - Setelah pengujian selesai, kembalikan `src/main.cpp` ke firmware keseimbangan utama.

2. **Menggunakan Arduino IDE:**
   - Ganti ekstensi salinan file uji menjadi `.ino` di dalam folder bernama sama.
   - Pilih board **ESP32 Dev Module** dan pastikan pustaka `MPU6050` (Electronic Cats / Jeff Rowberg) terpasang.
   - Upload dan buka Serial Monitor / Serial Plotter pada `115200` baud.

---

## Referensi Cepat Perintah Serial

### 1. `test_imu_calibration.cpp`

| Perintah | Fungsi |
| :--- | :--- |
| `cal` | Jalankan ulang kalibrasi bias giroskop (500 sampel) dan `angleOffset` (300 sampel). |
| `filter` | Ubah tampilan telemetri ke mode *Complementary Filter* (`AccDeg`, `GyroRate`, `CompDeg`, `TiltDeg`) yang cocok untuk Serial Plotter. |
| `raw` | Ubah tampilan telemetri ke data mentah 6-sumbu (`AX..AZ`, `GX..GZ`). |
| `show` | Tampilkan kembali laporan hasil kalibrasi terakhir. |
| `help` | Tampilkan daftar perintah. |

**Pemetaan ke `src/main.cpp`:**
- `angleOffset` dari laporan kalibrasi digunakan sebagai referensi konstanta atau perintah `off <nilai>` (`angleOffset`).
- `ACC_UP_IDX`, `ACC_UP_SIGN`, `ACC_FWD_IDX`, `ACC_FWD_SIGN`, `GYRO_TILT_IDX`, dan `GYRO_TILT_SIGN` dipastikan tanda sudutnya sesuai arah jatuh fisik robot.
- LED onboard (`GPIO 2`) akan menyala ketika `|TiltDeg| <= 2.0°`.

### 2. `test_motor_pwm.cpp`

> **Peringatan Keselamatan:** Angkat kedua roda robot dari permukaan lantai sebelum menjalankan pengujian motor!

| Perintah | Fungsi |
| :--- | :--- |
| `auto` | Jalankan urutan otomatis: Motor A maju/mundur, Motor B maju/mundur, kedua motor maju/mundur, dan *ramp* PWM `0` sampai `255` lalu kembali ke `0`. |
| `dz` | Uji *deadzone* bertahap (`PWM 0` sampai `120`, naik `+5` tiap `600 ms`) untuk kedua motor bersamaan. |
| `dza` | Uji *deadzone* khusus Motor A (kiri). |
| `dzb` | Uji *deadzone* khusus Motor B (kanan). |
| `a <pwm>` | Kontrol manual Motor A (`-255` s/d `255`). |
| `b <pwm>` | Kontrol manual Motor B (`-255` s/d `255`). |
| `both <pwm>` | Kontrol manual kedua motor bersamaan (`-255` s/d `255`). |
| `stop` atau `s` | Hentikan seketika semua motor (`PWM = 0`). |
| `help` atau `h` | Tampilkan daftar perintah. |

**Pemetaan ke `src/main.cpp`:**
- Nilai PWM minimum saat roda kiri mulai berputar mulus dari uji `dza` dimasukkan ke `MOTORSLACK_A` (referensi saat ini: `45.0f`).
- Nilai PWM minimum saat roda kanan mulai berputar mulus dari uji `dzb` dimasukkan ke `MOTORSLACK_B` (referensi saat ini: `45.0f`).
- Jika arah maju/mundur salah satu motor terbalik saat uji `auto`, tukar kabel output motor pada terminal L298N atau balik logika `IN1/IN2` (Motor A) / `IN3/IN4` (Motor B).
