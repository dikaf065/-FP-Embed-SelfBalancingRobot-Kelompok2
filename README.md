# LAPORAN FINAL PROJECT PRAKTIKUM SISTEM TERTANAM 2026/2027

## SELF-BALANCING ROBOT

**Laboratorium B401 - Departemen Teknik Komputer**  
**Institut Teknologi Sepuluh Nopember (ITS)**

---

## 1. Identitas Kelompok

* **Judul Proyek:** Self-Balancing Robot
* **Kelompok:** 02
* **Repositori GitHub:** [https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git]
* **Anggota Kelompok:**
  1. Andika Fathurrahman Achiral (5024221065)
  2. Sultan Syarief Usman (5024231006)
  3. Kelvin Krismora Gultom (5024231062)

---

## 2. Latar Belakang dan Tujuan

Sistem *self-balancing robot* beroda dua mengadopsi prinsip dasar *inverted pendulum* yang secara fisik berada dalam kondisi kesetimbangan labil (*unstable equilibrium*). Pusat massa robot terletak di atas titik tumpu poros roda, sehingga percepatan gravitasi akan langsung menarik sasis jatuh ke depan atau ke belakang apabila tidak ada torsi penyeimbang pada roda. Untuk menjaga posisinya tetap tegak, robot memerlukan siklus kendali tertutup (*closed-loop*) dengan frekuensi sampling tinggi. Sensor IMU membaca perubahan sudut kemiringan secara kontinu, kemudian mikrokontroler memproses data tersebut menggunakan algoritma kendali dan mengeksekusi sinyal PWM ke motor driver untuk menggerakkan roda ke arah jatuhnya robot sehingga titik tumpu kembali berada tepat di bawah pusat massa.

Tujuan dan target spesifikasi implementasi proyek ini meliputi:

* Merancang dan merakit prototipe fisik robot beroda dua dengan dimensi terukur tidak melebihi lebar 20 cm dan tinggi 30 cm.
* Memastikan robot mampu berdiri tegak secara mandiri di posisi awal (*start point*) tanpa bantuan penyangga fisik eksternal.
* Mengendalikan pergerakan robot agar mampu menjaga keseimbangan serta bermanuver melewati lintasan uji dari *check point* 1 hingga 3 secara stabil tanpa terjatuh.
* Mengintegrasikan materi praktikum Modul 1 hingga Modul 5, mencakup konfigurasi GPIO dan indikator status LED (`GPIO 2`), pembangkitan sinyal PWM motor DC (`analogWrite` 8-bit), komunikasi data sensor IMU melalui Fast I2C (400 kHz) serta telemetri dan *live tuning* melalui Serial UART (115200 bps), pewaktuan periodik *non-blocking* deterministik berbasis `micros()` (`dt = 5 ms` / 200 Hz), serta implementasi *digital filtering* (*Complementary Filter*) dan algoritma kendali PID.

---

## 3. Spesifikasi Hardware dan Bill of Materials (BOM)

Sasis robot dirancang menggunakan konfigurasi 3 tingkat berbahan akrilik/PLA dengan ukuran terluar lebar 18 cm (jarak ujung roda kiri-kanan) x kedalaman 12 cm x tinggi total 26 cm, sehingga memenuhi batasan maksimal ruang uji (lebar 20 cm x tinggi 30 cm). Tata letak komponen dibagi pada tiga rak bertingkat:

* **Rak Tingkat Bawah:** Terpasang 2 unit Motor DC Gearbox 12V lengkap dengan roda karet diameter 65 mm, modul motor driver L298N, regulator *step-down* LM2596, dan saklar daya utama.
* **Rak Tingkat Tengah:** Ditempatkan pemegang baterai (*battery holder*) Li-Ion 18650 3S (11.1V - 12.6V) sekitar 6 cm di atas poros roda. Penempatan ini dipilih untuk menyeimbangkan *Center of Gravity* (CoG) dan momen inersia robot, tidak terlalu tinggi sehingga motor lambat mengimbangi jatuh, dan tidak terlalu rendah hingga membuat robot kaku dan bergetar cepat di tempat.
* **Rak Tingkat Atas:** Terpasang mikrokontroler ESP32 DevKit V1 pada *expansion board* serta modul sensor IMU.

![Prototipe Fisik Self-Balancing Robot](assets/Foto%20Robot.jpeg)  
*Gambar 3.1 Prototipe Fisik Self-Balancing Robot 3 Tingkat*

| No | Nama Komponen | Spesifikasi | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
| :--- | :--- | :--- | :---: | ---: | ---: |
| 1 | Mikrokontroler | ESP32 DevKit V1 (Dual-core, Wi-Fi/Bluetooth) | 1 unit | 75.000 | 75.000 |
| 2 | Motor DC | Motor DC Gearbox 12V (dengan/tanpa Rotary Encoder) | 2 unit | 85.000 | 170.000 |
| 3 | Sumber Daya | Baterai Li-Ion 18650 3S (11.1V - 12.6V) | 1 paket | 90.000 | 90.000 |
| 4 | Regulator Daya | Step-Down Buck Converter LM2596 (Output 5V) | 1 unit | 15.000 | 15.000 |
| 5 | Roda | Roda Karet Diameter 65 mm | 2 unit | 18.000 | 36.000 |
| 6 | Sasis / Body | Rak Akrilik 3 Tingkat (Dimensi < 20x30 cm) | 1 set | 50.000 | 50.000 |
| 7 | Aksesoris & Kabel | Kabel Jumper, Spacer Kuningan, Saklar, Baut M3 | 1 set | 25.000 | 25.000 |
| **Total** | **Total Biaya Riil** | | | | **461.000** |

*\*Catatan: Komponen Sensor IMU (modul breakout MPU-92/65 berbasis IC MPU-9250/MPU-6500 yang kompatibel dengan antarmuka register MPU-6050) dan Motor Driver (L298N) merupakan inventaris peminjaman dari Laboratorium B401 sehingga tidak dimasukkan ke dalam kalkulasi pengeluaran riil kelompok.*

---

## 4. Arsitektur Sistem dan Wiring Diagram

Sistem kendali bekerja secara siklis dalam loop tertutup (*closed-loop*) pada frekuensi 200 Hz (`LOOP_US = 5000 µs`). Estimasi sudut aktual robot dihitung secara kontinu dari pembacaan sensor IMU menggunakan *Complementary Filter* (`COMP_ALPHA = 0.97`). Saat inisialisasi awal (*startup*), fungsi `calibrateIMU()` melakukan kalibrasi otomatis untuk mengambil rata-rata bias giroskop (500 sampel) dan menentukan sudut *offset* tegak awal (`angleOffset`, 300 sampel) saat robot ditahan dalam keadaan diam.

Simpangan sudut aktual terhadap referensi (`tiltDeg = angle - angleOffset`) dikonversi tanda arahnya (`pidInput = INPUT_SIGN * tiltDeg`, dengan `INPUT_SIGN = -1`) lalu diproses oleh kontroler PID tunggal (`balancePid`) berbasis pustaka `PID_v1` terhadap *setpoint* `0.0°`. Untuk mengompensasi distribusi beban depan sasis yang sedikit asimetris, keluaran PID diperkuat secara adaptif melalui `applyForwardBoost()` (`FWD_BOOST_GAIN = 1.30`) ketika robot condong ke depan, kemudian dilewatkan ke fungsi kompensasi gesekan statis `applySlack()` (`MOTORSLACK_A/B = 45.0`, `SLACK_DEADBAND = 1.5`) sebelum dikirim sebagai sinyal PWM 8-bit ke motor driver L298N. Sebagai proteksi perangkat, sistem dilengkapi fitur pemutus daya darurat (*safety cutoff*) yang seketika mengubah PID ke mode `MANUAL` (mencegah *integral windup*), menonaktifkan motor, serta mematikan LED indikator (`GPIO 2`) apabila kemiringan melewati batas `42.0°`. Selain itu, antarmuka Serial UART (`handleSerial()`) disediakan untuk *live tuning* parameter secara *real-time*.

### 4.1 Blok Diagram Sistem

```mermaid
flowchart LR
    SP["Setpoint (0.0°)"] --> ERR["Hitung Error & pidInput = -tiltDeg"]
    FB["tiltDeg = angle - angleOffset"] --> ERR
    ERR --> PID["PID Balance (Kp=24.0, Ki=10.0, Kd=1.1)"]
    PID --> FBOOST["Forward Boost (x1.30 saat condong depan)"]
    FBOOST --> SLACK["Deadzone Compensation (Slack=45, Deadband=1.5)"]
    SLACK --> CUTOFF{"Safety Cutoff (|tiltDeg| > 42.0°)"}
    CUTOFF -- "Aman (LED ON)" --> DRV["Driver L298N & Motor DC Kiri/Kanan"]
    CUTOFF -- "Jatuh / Stop (LED OFF)" --> ZERO["PWM = 0 & PID Mode MANUAL"]
    DRV --> PLANT["Dinamika Sasis Inverted Pendulum"]
    PLANT --> IMU["Sensor IMU (Accel Y/Z + Gyro X, DLPF 42 Hz, I2C 400 kHz)"]
    IMU --> FILTER["Complementary Filter (α=0.97) & Offset Kalibrasi"]
    FILTER --> FB
    UART["Serial UART 115200 bps (Live Tuning & Telemetri)"] -.-> PID
    UART -.-> FBOOST
    UART -.-> SLACK
```

*Gambar 4.1 Diagram Blok Aliran Sinyal dan Kendali Loop Tertutup*

### 4.2 Skematik Rangkaian dan Manajemen Daya

Jalur distribusi daya dipisahkan menjadi dua domain independen, yaitu domain daya aktuator (*high current*) dan domain daya logika mikrokontroler (*low noise*). Baterai Li-Ion 3S (11.1V - 12.6V) melalui saklar utama dihubungkan langsung ke terminal input suplai `+12V` modul motor driver L298N untuk menyuplai arus kerja motor DC gearbox. Secara paralel, tegangan baterai diturunkan menjadi 5V menggunakan modul *step-down buck converter* LM2596 untuk menyuplai pin `VIN` pada mikrokontroler ESP32 DevKit V1. Sensor IMU memperoleh suplai daya logika 3.3V stabil langsung dari pin `3V3` ESP32. Seluruh domain dihubungkan pada satu titik pembumian bersama (*common ground*) guna menyamakan level referensi sinyal logika kendali serta menghindari gangguan lonjakan induktif (*back-EMF*) dari motor DC.

![Skematik Pengkabelan Sistem](assets/Skematik%20Rangkaian.png)  
*Gambar 4.2 Skematik Pengkabelan Sistem dan Simulasi Koneksi ESP32 - IMU - L298N (catatan: pada firmware final, jalur I2C dioperasikan pada mode cepat 400 kHz)*

### 4.3 Tabel Pinout

| Pin ESP32 | Komponen Target | Pin Target | Fungsi / Keterangan |
| :--- | :--- | :--- | :--- |
| GPIO 21 | MPU-9250/6500 | SDA | Komunikasi Data I2C (*Fast-mode* 400 kHz) |
| GPIO 22 | MPU-9250/6500 | SCL | Sinyal Clock I2C (400 kHz) |
| 3V3 | MPU-9250/6500 | VCC | Suplai Daya Logika 3.3V |
| GND | MPU-9250/6500 | GND | Ground Bersama (*Common Ground*) |
| GPIO 13 | L298N | ENA | Output PWM Kecepatan Motor Kiri (`MOTOR_A_PWM`, 8-bit) |
| GPIO 12\* | L298N | IN1 | Kontrol Logika Arah Motor Kiri 1 (`MOTOR_A_IN1`) |
| GPIO 14 | L298N | IN2 | Kontrol Logika Arah Motor Kiri 2 (`MOTOR_A_IN2`) |
| GPIO 25 | L298N | ENB | Output PWM Kecepatan Motor Kanan (`MOTOR_B_PWM`, 8-bit) |
| GPIO 26 | L298N | IN3 | Kontrol Logika Arah Motor Kanan 1 (`MOTOR_B_IN3`) |
| GPIO 27 | L298N | IN4 | Kontrol Logika Arah Motor Kanan 2 (`MOTOR_B_IN4`) |
| GPIO 2 | LED Onboard | `PIN_LED` | Indikator Status Aktif Balancing (`HIGH`) / Cutoff (`LOW`) |

*\*Catatan Hardware: GPIO 12 (`MTDI`) merupakan strapping pin ESP32 yang menentukan tegangan flash internal (`VDD_SDIO`). Pin `IN1` L298N dipastikan tidak memberikan pull-up eksternal saat ESP32 melakukan boot agar tidak mengganggu proses booting.*

---

## 5. Implementasi Metode

### 5.1 Akuisisi Data, Kalibrasi, dan Filtering Sensor IMU

Perangkat lunak sistem dikembangkan menggunakan ekosistem PlatformIO dengan platform `espressif32` dan kerangka kerja Arduino pada target modul `esp32dev`. Pustaka eksternal yang digunakan tercantum pada `platformio.ini`, yaitu `electroniccats/MPU6050` untuk akuisisi data IMU dan `br3ttb/PID` untuk komputasi PID digital. Komunikasi antara ESP32 dan sensor IMU (alamat I2C `0x68`) berlangsung melalui protokol I2C pada frekuensi clock 400 kHz (*Fast-mode*) melalui `Wire.begin(21, 22)` dan `Wire.setClock(400000)`. Pada tahap inisialisasi, firmware memverifikasi register `WHO_AM_I` (`0x75`), mengonfigurasi rentang giroskop `±250 dps` (`GYRO_LSB = 131.0`), akselerometer `±2g`, serta mengaktifkan *Digital Low-Pass Filter* internal (`setDLPFMode(3)`, *bandwidth* ~42 Hz) untuk meredam getaran frekuensi tinggi langsung dari sensor.

Loop kendali utama dijalankan secara periodik dan *non-blocking* menggunakan pewaktuan presisi berbasis fungsi `micros()` dengan interval waktu tetap `LOOP_US` sebesar 5000 mikrodetik (`dt = 5 ms` atau frekuensi 200 Hz), dilengkapi pengaman batas `dt` (`if (dt <= 0.0f || dt > 0.05f) dt = 0.005f`). Data akselerometer 3 sumbu dan giroskop 3 sumbu dibaca sekaligus melalui pemanggilan `mpu.getMotion6()`.

Saat sistem pertama kali dinyalakan, fungsi `calibrateIMU()` dijalankan secara otomatis saat robot dipegang tegak dan diam selama jeda persiapan 2,5 detik. Rutinitas ini mematikan motor, mengunci PID pada mode `MANUAL`, mengambil 500 sampel giroskop untuk menghitung nilai `gyroBias` pada ketiga sumbu, serta 300 sampel akselerometer untuk menentukan titik setimbang statis awal (`angleOffset`).

Berdasarkan orientasi pemasangan fisik modul IMU pada sasis, sumbu akselerometer arah maju dipetakan pada sumbu Y (`ACC_FWD_IDX = 1`), sumbu vertikal pada sumbu Z (`ACC_UP_IDX = 2`), dan sumbu rotasi kemiringan giroskop pada sumbu X (`GYRO_TILT_IDX = 0`). Sudut statis akselerometer (`accDeg`) dihitung oleh fungsi `accelAngle()` tanpa pengurangan offset terlebih dahulu:

$$\text{accDeg} = \text{atan2f}(\text{fwd}, \text{up}) \times \frac{180.0}{\pi}$$

Kecepatan sudut kemiringan (`tiltRate`) dikonversi ke satuan derajat per detik (°/s) dengan mengurangi nilai mentah giroskop terhadap `gyroBias` lalu membaginya dengan skala sensitivitas `131.0 LSB/(°/s)`. Kedua estimasi digabungkan menggunakan *Complementary Filter* dengan koefisien `COMP_ALPHA = 0.97`:

$$\text{angle} = 0.97 \times (\text{angle} + \text{tiltRate} \times dt) + 0.03 \times \text{accDeg}$$

Selanjutnya dihitung simpangan kemiringan aktual terhadap titik tegak hasil kalibrasi serta masukan kontroler PID:

$$\text{tiltDeg} = \text{angle} - \text{angleOffset}, \qquad \text{pidInput} = \text{INPUT\_SIGN} \times \text{tiltDeg}$$

dengan `INPUT_SIGN = -1` agar arah dorongan roda selalu berlawanan arah jatuh untuk menegakkan sasis kembali.

### 5.2 Sistem Kontrol Keseimbangan, Forward Boost, dan Kompensasi Deadzone

Kendali kestabilan robot menggunakan satu kontroler PID utama (`balancePid`) dari pustaka `PID_v1` untuk menjaga `pidInput` terhadap *setpoint* `0.0°`. Batas saturasi keluaran PID diatur pada rentang `-255.0` hingga `+255.0` (`PID_OUT_LIMIT = 255.0`) dengan waktu pembaruan internal (`SetSampleTime`) sebesar `5 ms` (200 Hz), selaras dengan frekuensi akuisisi loop utama.

Peran masing-masing konstanta PID yang telah ditala pada firmware dirinci sebagai berikut:

* **Komponen Proporsional (`BALANCE_KP = 24.0`):** Memberikan gaya koreksi proporsional secara instan terhadap besarnya simpangan sudut agar robot cepat merespons kecenderungan jatuh.
* **Komponen Integral (`BALANCE_KI = 10.0`):** Mengakumulasi galat sudut kondisi tunak (*steady-state*) untuk membantu menahan beban fisik sasis yang sedikit condong ke depan tanpa harus condong berlebih.
* **Komponen Derivatif (`BALANCE_KD = 1.1`):** Menghasilkan efek redaman berdasarkan laju perubahan sudut untuk menekan *overshoot* dan osilasi di sekitar titik setimbang.

Keluaran dari `balancePid.Compute()` kemudian melewati tiga tahapan pengkondisian sebelum menggerakkan aktuator:

1. **Forward Boost (`applyForwardBoost`):** Apabila robot terdeteksi jatuh ke arah depan (`FWD_DIR_SIGN * pidInput > 0.0`), keluaran PID dikalikan dengan penguatan `FWD_BOOST_GAIN = 1.30` (dibatasi pada `±255.0`) guna mengatasi distribusi massa sasis bagian depan yang lebih berat.
2. **Kompensasi Deadzone (`applySlack`):** Untuk mengatasi gesekan statis girboks motor DC kuning, sinyal di bawah ambang `SLACK_DEADBAND = 1.5` di-nol-kan, sedangkan sinyal di atas ambang ditambahkan kompensasi dasar `MOTORSLACK_A = 45.0` dan `MOTORSLACK_B = 45.0` sesuai polaritas arahnya lalu dibatasi pada rentang PWM 8-bit (`-255` s/d `+255`). Nilai akhir dikirim ke pin arah (`IN1..IN4`) dan sinyal PWM (`analogWrite` pada `MOTOR_A_PWM` dan `MOTOR_B_PWM`).
3. **Safety Cutoff & Anti-Windup:** Apabila `!runEnabled` atau `fabsf(tiltDeg) > FALL_ANGLE` (`42.0°`), sistem memindahkan `balancePid` ke mode `MANUAL` agar akumulasi integral terhenti (*anti-windup*), mengeset `motorSpeedA = 0` dan `motorSpeedB = 0`, serta mematikan `PIN_LED`. Saat robot kembali ditegakkan ke dalam rentang aman, PID diaktifkan kembali ke mode `AUTOMATIC` dan `PIN_LED` menyala.

### 5.3 Antarmuka Live Tuning dan Telemetri Serial UART

Untuk mempercepat proses eksperimen tanpa harus melakukan kompilasi dan unggah ulang firmware setiap kali mengubah konstanta, fungsi `handleSerial()` menyediakan antarmuka perintah interaktif melalui Serial UART pada *baud rate* `115200 bps`. Perintah yang didukung meliputi `kp <v>`, `ki <v>`, `kd <v>`, `off <v>`, `fboost <v>`, `slack <v>`, `cal` (kalibrasi ulang IMU), `stop`, `start`, dan `show`. Pada saat yang sama, blok `#ifdef DEBUGGING` mencetak telemetri `Tilt`, `In`, `Out`, `MA`, dan `MB` setiap 50 ms (20 Hz) untuk pemantauan respons kendali secara *real-time*.

Konfigurasi parameter operasional kendali digital yang diimplementasikan pada `src/main.cpp` dirangkum pada Tabel 5.1.

| Parameter Sistem Kendali | Nilai Konfigurasi Teruji |
| :--- | :--- |
| Setpoint Sudut Diam (`pidSetpoint`) | 0.0° (dengan referensi `angleOffset` hasil `calibrateIMU()`) |
| Konstanta PID Keseimbangan (`BALANCE_KP, KI, KD`) | `24.0`, `10.0`, `1.1` |
| Penguatan Arah Depan (`FWD_BOOST_GAIN`) | `1.30` (`FWD_DIR_SIGN = 1.0`) |
| Filter Digital IMU | *Complementary Filter* `COMP_ALPHA = 0.97` + DLPF IMU mode 3 (~42 Hz) |
| Periode Loop Akuisisi & Filter (`LOOP_US`) | 5 ms (`LOOP_US = 5000 µs` / 200 Hz) |
| Sample Time Library PID (`SetSampleTime`) | 5 ms (200 Hz) |
| Batas Output PID & PWM (`PID_OUT_LIMIT` / `PWM_MAX_OUT`) | `-255` s/d `+255` (8-bit via `analogWrite`) |
| Kompensasi Deadzone Motor (`MOTORSLACK_A / B`) | `45.0` (`SLACK_DEADBAND = 1.5`) |
| Batas Sudut Pengaman (`FALL_ANGLE`) | `42.0°` (Motor cutoff otomatis + PID mode `MANUAL`) |
| Antarmuka Serial UART | `115200 bps` (Telemetri 20 Hz + *Live Tuning*) |

---

## 6. Hasil Pengujian dan Data Eksperimen

### 6.1 Data Telemetri Serial dan Respons Kendali

![Telemetri Serial Monitor Robot](assets/Serial%20Plotter.jpeg)  
*Gambar 6.1 Log Telemetri Real-Time Sudut Kemiringan (`Tilt`), Input (`In`), Output PID (`Out`), dan Sinyal PWM Motor (`MA`/`MB`) pada Serial Monitor*

Berdasarkan hasil pencatatan telemetri Serial Monitor pada Gambar 6.1, robot mampu mempertahankan posisi seimbang dengan deviasi sudut kemiringan (`Tilt`) berada di rentang `-1.62°` hingga `+0.27°` (simpangan kurang dari `2°` terhadap *setpoint* `0.0°`). Kombinasi *Digital Low-Pass Filter* (~42 Hz) pada IMU dan *Complementary Filter* (`α = 0.97`) menjaga pembacaan `Tilt` tetap mulus meskipun motor aktif berputar.

Respons mekanisme *Forward Boost* dan kompensasi *deadzone* teramati jelas pada log telemetri:
* Saat `Tilt = -0.88°` (`In = 0.88`), kontroler mengeluarkan `Out = 7.3`. Karena kondisi condong depan (`In > 0`), sinyal diperkuat `1.30×` lalu ditambah kompensasi `MOTORSLACK = 45` sehingga motor langsung menerima PWM `MA = 54, MB = 54`.
* Ketika simpangan meningkat menjadi `Tilt = -1.51°` dengan koreksi `Out = -40.2`, PWM melonjak responsif ke `MA = -97, MB = -97` untuk mengembalikan sasis ke posisi tegak.
* Pada simpangan kecil arah sebaliknya (`Tilt = 0.27°`, `In = -0.27`, `Out = 2.0`), kompensasi `applySlack` memastikan motor tetap menerima daya dorong di luar zona mati sebesar `MA = 46, MB = 46`.

### 6.2 Pengujian Performa di Lintasan

Pengujian dilakukan di lintasan laboratorium dengan jarak total 6 meter yang mencakup garis *start*, lintasan lurus (*check point* 1), belokan halus (*check point* 2), dan area deselerasi (*check point* 3).

| Percobaan Ke- | Jarak Tempuh (m) | Waktu Tempuh (detik) | Target Tercapai | Status | Keterangan |
| :---: | :---: | :---: | :--- | :--- | :--- |
| 1 | 1.8 | 3.2 | Check Point 1 | Jatuh | Terjadi *wheel slip* saat akselerasi awal, motor merespons terlambat. |
| 2 | 3.5 | 6.8 | Check Point 2 | Jatuh | Kehilangan keseimbangan saat belok karena nilai Kp terlalu tinggi. |
| 3 | 6.0 | 11.4 | Check Point 3 | Berhasil | Parameter PID disesuaikan, robot mampu menyelesaikan seluruh lintasan. |
| 4 | 6.0 | 10.9 | Check Point 3 | Berhasil | Gerakan stabil melewati tikungan dengan kecepatan konstan. |
| 5 | 6.0 | 11.2 | Check Point 3 | Berhasil | Respon koreksi seimbang saat menerima input maju-mundur berulang. |

---

## 7. Analisis Kendala dan Evaluasi

1. **Deadzone Motor DC:** Pada pengujian awal, keluaran PID bernilai kecil gagal memutar roda akibat gesekan statis internal girboks motor DC kuning dan inersia sasis. Hal ini memicu keterlambatan koreksi posisi saat robot mulai miring. Masalah ini diatasi dengan fungsi `applySlack` yang menetapkan zona mati `SLACK_DEADBAND = 1.5` serta menambahkan nilai kompensasi dasar `MOTORSLACK_A/B = 45.0`.
2. **Getaran Mekanis pada Sensor IMU:** Getaran sasis saat motor berputar cepat dapat mendistorsi pembacaan akselerometer. Solusinya dilakukan dengan mengaktifkan peredam fisik (*double-tape foam* di bawah sensor) serta mengombinasikan filter perangkat keras DLPF IMU mode 3 (~42 Hz) dan *Complementary Filter* dengan bobot giroskop `COMP_ALPHA = 0.97`.
3. **Posisi Titik Berat (Center of Gravity) dan Beban Depan Asimetris:** Penataan baterai di rak tingkat atas menghasilkan momen inersia terlalu besar sehingga motor lambat mengejar sudut jatuh, sedangkan posisi terlalu rendah membuat frekuensi jatuh meningkat dan robot bergetar cepat di tempat. Penempatan baterai di rak tingkat tengah (~6 cm di atas poros roda) memberikan keseimbangan inersia paling baik. Sisa ketidakseimbangan beban ke arah depan diatasi melalui penambahan komponen integral `BALANCE_KI = 10.0`, penguatan `FWD_BOOST_GAIN = 1.30`, dan kalibrasi `angleOffset` (serta opsi penyesuaian `off` via Serial UART).
4. **Penurunan Tegangan Baterai dan *Voltage Drop* L298N:** Tegangan kerja baterai 3S Li-Ion menurun dari 12.6V saat penuh menjadi sekitar 10.2V saat kapasitas berkurang. Ditambah *voltage drop* internal driver L298N sekitar 1.8V hingga 2V (karakteristik transistor BJT), torsi motor melemah meskipun nilai PWM sama. Solusi operasionalnya adalah menjaga pengujian pada rentang tegangan nominal baterai (11.1V - 12.2V) dan mengaktifkan *live tuning* melalui perintah Serial untuk menyesuaikan `kp`/`slack` bila diperlukan. Untuk pengembangan lanjutan, sistem dapat ditambah rangkaian pembagi tegangan (*voltage divider*) pada pin ADC ESP32 atau mengganti L298N dengan driver berbasis MOSFET.

---

## 8. Kesimpulan dan Video Demonstrasi

### 8.1 Kesimpulan

* Prototipe *Self-Balancing Robot* beroda dua berhasil dibangun sesuai batasan fisik dimensi kerja (lebar 18 cm x kedalaman 12 cm x tinggi 26 cm) dan mampu berdiri tegak secara mandiri di titik *start*.
* Integrasi DLPF internal IMU (~42 Hz) dan *Complementary Filter* (`COMP_ALPHA = 0.97`) pada loop deterministik berbasis `micros()` dengan interval `dt = 5 ms` (200 Hz) terbukti efektif meredam derau getaran motor serta menjaga deviasi sudut kemiringan tetap di bawah `±2°` (`-1.62°` hingga `+0.27°` pada log telemetri).
* Penalaan kendali PID (`Kp = 24.0`, `Ki = 10.0`, `Kd = 1.1`) yang dipadukan dengan *Forward Boost* (`1.30×`), kompensasi *deadzone* motor (`MOTORSLACK = 45.0`, `SLACK_DEADBAND = 1.5`), fitur *safety cutoff* `42.0°` beserta *anti-windup*, serta antarmuka *live tuning* Serial UART `115200 bps` menghasilkan respons keseimbangan robot yang stabil dan mudah ditala.
* Materi praktikum Modul 1 hingga Modul 5 (GPIO, PWM, komunikasi I2C/UART, pewaktuan periodik, serta *digital filtering* & PID) telah berhasil diintegrasikan ke dalam sistem tertanam berbasis ESP32.

### 8.2 Tautan Video Demonstrasi dan Repositori

* **Link Video Demonstrasi:** `[Isi Tautan Video Demo Uji Coba Robot]`
* **Link Repositori GitHub:** [https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git](https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git)
* **Link Pengumpulan:** [https://its.id/m/PengumpulanLaporanFPEmbed](https://its.id/m/PengumpulanLaporanFPEmbed)
