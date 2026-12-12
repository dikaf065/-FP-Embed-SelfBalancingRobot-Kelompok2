# **LAPORAN FINAL PROJECT PRAKTIKUM SISTEM TERTANAM 2026/2027**

# **SELF-BALANCING ROBOT**

**Laboratorium B401 - Departemen Teknik Komputer**  
**Institut Teknologi Sepuluh Nopember (ITS)**

## **1. Identitas Kelompok**

* **Judul Proyek:** Self-Balancing Robot
* **Kelompok:** 02
* **Repositori GitHub:** [https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git](https://www.google.com/search?q=https%3A%2F%2Fgithub.com%2Fdikaf065%2F-FP-Embed-SelfBalancingRobot-Kelompok2.git)
* **Anggota Kelompok:**
  1. Andika Fathurrahman Achiral (5024221065)
  2. Sultan Syarief Usman (5024231006)
  3. Kelvin Krismora Gultom (5024231062)

## **2. Latar Belakang dan Tujuan**

Sistem *self-balancing robot* beroda dua mengadopsi prinsip dasar *inverted pendulum* yang secara fisik berada dalam kondisi kesetimbangan labil (*unstable equilibrium*). Pusat massa robot terletak di atas titik tumpu poros roda, sehingga percepatan gravitasi akan langsung menarik sasis jatuh ke depan atau ke belakang apabila tidak ada torsi penyeimbang pada roda. Untuk menjaga posisinya tetap tegak, robot memerlukan siklus kendali tertutup (*closed-loop*) dengan frekuensi sampling tinggi. Sensor IMU membaca perubahan sudut kemiringan secara kontinu, kemudian mikrokontroler memproses data tersebut menggunakan algoritma kendali dan mengeksekusi sinyal PWM ke motor driver untuk menggerakkan roda ke arah jatuhnya robot sehingga titik tumpu kembali berada tepat di bawah pusat massa.

Tujuan dan target spesifikasi implementasi proyek ini meliputi:

* Merancang dan merakit prototipe fisik robot beroda dua dengan dimensi terukur tidak melebihi lebar 20 cm dan tinggi 30 cm.
* Memastikan robot mampu berdiri tegak secara mandiri di posisi awal (*start point*) tanpa bantuan penyangga fisik eksternal.
* Mengendalikan pergerakan robot maju, mundur, dan bermanuver melewati lintasan uji dari *check point* 1 hingga 3 secara stabil menggunakan kendali nirkabel dari smartphone tanpa terjatuh.
* Mengintegrasikan materi praktikum Modul 1 hingga Modul 5, mencakup konfigurasi GPIO dan periferal mikrokontroler, pembangkitan PWM motor DC, komunikasi data sensor via I2C/UART, pewaktuan periodik deterministik berbasis `micros()` dengan konsep pewaktuan Modul 4, serta implementasi *digital filtering* dan algoritma kendali PID.

## **3. Spesifikasi Hardware dan Bill of Materials (BOM)**

Sasis robot dirancang menggunakan konfigurasi bertingkat berbahan akrilik/PLA dengan dimensi terluar lebar 18 cm (jarak ujung roda kiri-kanan) x kedalaman 12 cm x tinggi total 26 cm, sehingga memenuhi batasan maksimal ruang uji (lebar 20 cm x tinggi 30 cm). Paket baterai diletakkan pada rak sasis tingkat tengah-bawah, sekitar 6 cm di atas poros roda. Posisi ini dipilih karena menghasilkan titik berat (*Center of Gravity*) dan momen inersia yang seimbang, tidak terlalu tinggi sehingga motor lambat mengimbangi jatuh, dan tidak terlalu rendah hingga membuat robot kaku dan bergetar cepat di tempat.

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

*\*Catatan: Komponen Sensor IMU (modul breakout MPU-92/65 berbasis IC MPU-9250/MPU-6500) dan Motor Driver (L298N) merupakan inventaris peminjaman dari Laboratorium B401 sehingga tidak dimasukkan ke dalam kalkulasi pengeluaran riil kelompok.*

## **4. Arsitektur Sistem dan Wiring Diagram**

Sistem kendali bekerja secara siklis dalam loop tertutup (*closed-loop*). Estimasi sudut aktual robot dihitung secara kontinu dari pembacaan sensor IMU MPU-9250/MPU-6500 (modul breakout MPU-92/65) menggunakan *Complementary Filter*. Saat inisialisasi awal (*startup*), sistem melakukan prosedur kalibrasi otomatis untuk mengambil rata-rata bias giroskop dan menentukan sudut *offset* awal (`angleOffset`) saat robot ditahan pada posisi tegak.

Perbedaan antara sudut aktual terfilter dengan nilai referensi (*setpoint*) diproses oleh dua instansiasi kontroler PID berbasis pustaka `PID_v1`, yaitu loop utama untuk keseimbangan sudut kemiringan (*pitch*) dan loop sekunder untuk koreksi orientasi rotasi (*yaw*). Untuk navigasi lintasan, perintah nirkabel dari smartphone melalui modul `[Isi Protokol/Aplikasi: misal Bluetooth/Wi-Fi ESP32]` digunakan untuk menggeser *setpoint pitch* saat maju atau mundur, serta memberikan selisih PWM pada motor kiri-kanan saat bermanuver belok. Output gabungan kendali kemudian dilewatkan ke modul kompensasi gesekan statis (`compensate_slack`) guna mengatasi *deadzone* motor DC, dibatasi pada rentang 8-bit `-255` sampai `+255`, lalu dieksekusi sebagai sinyal PWM ke motor driver L298N. Sebagai proteksi perangkat, sistem dilengkapi fitur pemutus daya darurat (*safety cutoff*) yang seketika menonaktifkan putaran motor apabila sudut kemiringan melewati ambang batas 45°.

### **4.1 Blok Diagram Sistem**

*Gambar 4.1 Diagram Blok Aliran Sinyal dan Kendali Loop Tertutup*

### **4.2 Skematik Rangkaian dan Manajemen Daya**

Jalur distribusi daya dipisahkan menjadi dua domain independen, yaitu domain daya aktuator (*high current*) dan domain daya logika mikrokontroler (*low noise*). Baterai Li-Ion 3S (11.1V - 12.6V) melalui saklar utama dihubungkan langsung ke terminal input suplai `+12V` modul motor driver L298N untuk menyuplai arus kerja motor DC gearbox. Secara paralel, tegangan baterai 11.1V - 12.6V diturunkan menjadi 5V menggunakan modul step-down buck converter LM2596 untuk menyuplai pin `VIN` pada mikrokontroler ESP32 DevKit V1. Sensor IMU memperoleh suplai daya logika 3.3V stabil langsung dari pin `3V3` ESP32. Seluruh domain dihubungkan pada satu titik pembumian bersama (*common ground*) guna menyamakan level referensi sinyal logika kendali serta menghindari gangguan lonjakan induktif (*back-EMF*) dari motor DC.

*Gambar 4.2 Skematik Pengkabelan Sistem dan Distribusi Daya*

### **4.3 Tabel Pinout**

| Pin ESP32 | Komponen Target | Pin Target | Fungsi / Keterangan |
| :--- | :--- | :--- | :--- |
| GPIO 21 | MPU-9250/6500 | SDA | Komunikasi Data I2C (100 kHz) |
| GPIO 22 | MPU-9250/6500 | SCL | Sinyal Clock I2C |
| 3V3 | MPU-9250/6500 | VCC | Suplai Daya Logika 3.3V |
| GND | MPU-9250/6500 | GND | Ground Bersama (*Common Ground*) |
| GPIO 13 | L298N | ENA | Output PWM Kecepatan Motor Kiri (20 kHz, 8-bit) |
| GPIO 12\* | L298N | IN1 | Kontrol Logika Arah Motor Kiri 1 |
| GPIO 14 | L298N | IN2 | Kontrol Logika Arah Motor Kiri 2 |
| GPIO 25 | L298N | ENB | Output PWM Kecepatan Motor Kanan (20 kHz, 8-bit) |
| GPIO 26 | L298N | IN3 | Kontrol Logika Arah Motor Kanan 1 |
| GPIO 27 | L298N | IN4 | Kontrol Logika Arah Motor Kanan 2 |

*\*Catatan Hardware: GPIO 12 (`MTDI`) merupakan strapping pin ESP32 yang menentukan tegangan flash internal (`VDD_SDIO`). Pin `IN1` L298N dipastikan tidak memberikan pull-up eksternal saat ESP32 melakukan boot agar tidak mengganggu proses booting.*

## **5. Implementasi Metode**

### **5.1 Akuisisi Data dan Filtering Sensor IMU**

Perangkat lunak sistem dikembangkan menggunakan ekosistem PlatformIO dengan platform `espressif32` dan kerangka kerja Arduino pada target modul `esp32dev`. Pustaka eksternal `br3ttb/PID` diintegrasikan untuk manajemen komputasi PID digital. Komunikasi antara ESP32 dan sensor IMU (modul MPU-92/65 berbasis MPU-9250/MPU-6500) berlangsung melalui protokol I2C standar pada frekuensi clock 100 kHz (*Standard-mode*) guna mempertahankan integritas sinyal dan stabilitas transmisi pada jalur pengkabelan prototipe.

Loop kendali utama dijalankan secara periodik dan *non-blocking* menggunakan pewaktuan presisi berbasis fungsi `micros()` dengan interval waktu tetap `LOOP_US` sebesar 5000 mikrodetik (`dt = 5 ms` atau frekuensi 200 Hz). Pembacaan data sensor dilakukan langsung melalui operasi baca sekuensial register internal mulai alamat `0x3B` (`REG_ACCEL_XOUT_H`) sebanyak 14 byte yang memuat data akselerometer 3 sumbu, temperatur, dan giroskop 3 sumbu.

Saat sistem pertama kali dinyalakan, fungsi `calibrateIMU()` dijalankan secara otomatis saat robot dipegang tegak dan diam. Rutinitas ini mengambil 500 sampel data giroskop untuk menghitung nilai offset bias pada ketiga sumbu rotasi, serta 300 sampel data akselerometer untuk menentukan nilai sudut kemiringan setimbang statis awal (`angleOffset`).

Sudut kemiringan statis dari sensor akselerometer dihitung menggunakan fungsi arc tangent kuadran penuh berdasarkan sumbu arah maju robot (`ACC_FWD_IDX` = sumbu X) dan sumbu vertikal (`ACC_UP_IDX` = sumbu Z):

$$\text{accelAngle} = \text{atan2f}(\text{accel\_fwd}, \text{accel\_up}) \times \frac{180.0}{\pi} - \text{angleOffset}$$

Data kecepatan sudut pada sumbu kemiringan *pitch* (sumbu Y) dan orientasi *yaw* (sumbu Z) dikonversi ke satuan derajat per detik (°/s) dengan membagi nilai pembacaan register mentah terhadap skala sensitivitas sensor sebesar `131.0 LSB/(°/s)` sesuai konfigurasi rentang ±250 dps setelah dikurangi bias hasil kalibrasi.

Untuk mengeliminasi derau frekuensi tinggi pada akselerometer dan akumulasi pergeseran (*drift*) pada hasil integrasi giroskop, kedua data digabungkan melalui *Complementary Filter* dengan koefisien penimbang `COMP_ALPHA = 0.98` (konstanta waktu $\tau \approx 0.245\text{ s}$):

$$\text{angle} = 0.98 \times (\text{angle} + \text{tiltRate} \times dt) + 0.02 \times \text{accelAngle}$$

### **5.2 Sistem Kontrol Keseimbangan dan Kompensasi PWM**

Kendali kestabilan robot memanfaatkan dua instansiasi kontroler PID dari pustaka `PID_v1`. Kontroler utama (`pid`) bertugas menjaga sudut kemiringan (*pitch*) terhadap nilai *setpoint* `0.0°` dengan batas saturasi output antara `-210` hingga `+210` dan waktu pembaruan internal (*sample time*) `10 ms` (100 Hz), sehingga output PID diperbarui setiap dua siklus akuisisi filter 200 Hz agar suku derivatif lebih stabil terhadap derau. Kontroler kedua (`rot`) disiapkan untuk meminimalkan simpangan orientasi rotasi sumbu tegak (*yaw*) dengan batas keluaran antara `-20` hingga `+20`. Pada tahap pengujian dasar, konstanta PID rotasi disetel `0.0`, sementara manuver belok diatur melalui selisih PWM dari perintah nirkabel.

Sebagai proteksi operasional, sistem menerapkan fitur pemutus darurat (*safety cutoff*). Apabila sudut kemiringan aktual melebihi batas sudut jatuh `FALL_ANGLE` sebesar `45.0°`, sistem segera mematikan sinyal penggerak motor (`PWM = 0`) dan mereset akumulasi sudut yaw agar motor tidak terus berputar liar saat robot dalam posisi terjatuh.

Untuk mengatasi karakteristik gesekan statis pada sistem transmisi roda gigi motor DC, keluaran kendali diproses melalui fungsi kompensasi celah motor (`compensate_slack`). Nilai kompensasi minimum `MOTORSLACK_A` dan `MOTORSLACK_B` ditetapkan sebesar `30.0` dengan batas toleransi zona mati (*deadband*) sebesar `2.0`. Nilai kompensasi ini diterapkan secara bertahap (*scaled slack*) sebanding dengan magnitudo sinyal keluaran PID dibagi ambang `15.0`, lalu dijumlahkan ke sinyal kendali dan dibatasi pada rentang 8-bit `-255` sampai `+255` sebelum dipetakan ke modul PWM LEDC ESP32 pada frekuensi switching 20 kHz.

Peran masing-masing komponen kendali dirinci sebagai berikut:

* **Komponen Proporsional Keseimbangan (`BALANCE_KP = 18.0`):** Merespons simpangan sudut secara proporsional untuk menggerakkan roda ke arah condong robot.
* **Komponen Integral Keseimbangan (`BALANCE_KI = 0.0`):** Dinonaktifkan pada pengujian awal agar tidak memicu osilasi kumulatif lambat (*integral windup*).
* **Komponen Derivatif Keseimbangan (`BALANCE_KD = 0.8`):** Menghasilkan gaya redaman berdasarkan kecepatan perubahan sudut kemiringan untuk mencegah lonjakan osilasi.

Konfigurasi parameter operasional kendali digital yang diimplementasikan pada firmware dirangkum pada Tabel 5.1.

| Parameter Sistem Kendali | Nilai Konfigurasi Teruji |
| :--- | :--- |
| Setpoint Sudut Diam | 0.0° (Dikalibrasi otomatis oleh `angleOffset` saat startup) |
| Konstanta Proporsional Keseimbangan (`BALANCE_KP`) | 18.0 |
| Konstanta Integral Keseimbangan (`BALANCE_KI`) | 0.0 |
| Konstanta Derivatif Keseimbangan (`BALANCE_KD`) | 0.8 |
| Konstanta PID Rotasi/Yaw (`ROTATION_KP, KI, KD`) | 0.0, 0.0, 0.0 (belok via selisih PWM manual) |
| Periode Loop Akuisisi & Filter (`LOOP_US`) | 5 ms (`LOOP_US = 5000 µs` / 200 Hz) |
| Sample Time Library PID (`SetSampleTime`) | 10 ms (100 Hz) |
| Batas Output PID Keseimbangan | -210 s/d +210 (batas akhir PWM: -255 s/d +255) |
| Kompensasi Deadzone Motor (`MOTORSLACK_A / B`) | 30 (deadband 2.0, frekuensi PWM 20 kHz, 8-bit) |
| Batas Sudut Pengaman (`FALL_ANGLE`) | 45.0° (Motor cutoff otomatis) |

## **6. Hasil Pengujian dan Data Eksperimen**

### **6.1 Grafik Serial Plotter**

*Gambar 6.1 Grafik Pembacaan Sudut IMU (Raw vs Filtered) dan Respons Sinyal Kontrol PID*

Berdasarkan pembacaan grafik, sinyal mentah akselerometer (*raw accelerometer*) menunjukkan lonjakan derau berfrekuensi tinggi dengan simpangan mencapai ±4.5° akibat getaran mekanis roda. Setelah melewati *Complementary Filter* ($\alpha = 0.98$), sinyal estimasi sudut (*filtered*) menjadi mulus dengan osilasi stabil di kisaran ±0.8° dari garis *setpoint*. Waktu pemulihan (*settling time*) ketika robot diberi gangguan dorongan fisik berkisar antara 0.4 hingga 0.6 detik sebelum kembali ke kondisi tenang.

### **6.2 Pengujian Performa di Lintasan**

Pengujian dilakukan di lintasan laboratorium dengan jarak total 6 meter yang mencakup garis *start*, lintasan lurus (*check point* 1), belokan halus (*check point* 2), dan area deselerasi (*check point* 3).

| Percobaan Ke- | Jarak Tempuh (m) | Waktu Tempuh (detik) | Target Tercapai | Status | Keterangan |
| :---: | :---: | :---: | :--- | :--- | :--- |
| 1 | 1.8 | 3.2 | Check Point 1 | Jatuh | Terjadi *wheel slip* saat akselerasi awal, motor merespons terlambat. |
| 2 | 3.5 | 6.8 | Check Point 2 | Jatuh | Kehilangan keseimbangan saat belok karena nilai Kp terlalu tinggi. |
| 3 | 6.0 | 11.4 | Check Point 3 | Berhasil | Parameter PID disesuaikan, robot mampu menyelesaikan seluruh lintasan. |
| 4 | 6.0 | 10.9 | Check Point 3 | Berhasil | Gerakan stabil melewati tikungan dengan kecepatan konstan. |
| 5 | 6.0 | 11.2 | Check Point 3 | Berhasil | Respon koreksi seimbang saat menerima input maju-mundur berulang. |

## **7. Analisis Kendala dan Evaluasi**

1. **Deadzone Motor DC:** Pada pengujian awal, keluaran PID yang bernilai rendah gagal menggerakkan rotor akibat gesekan statis internal girboks motor DC dan inersia sasis. Hal ini memicu keterlambatan koreksi posisi saat robot sedikit miring. Masalah ini diatasi secara terprogram dengan fungsi `compensate_slack` melalui penambahan nilai dasar kompensasi `MOTORSLACK` sebesar 30 yang diskalakan secara bertahap saat sinyal kendali melewati batas deadband 2.0.
2. **Getaran Mekanis pada Sensor IMU:** Penempatan modul IMU langsung pada pelat akrilik tanpa peredam menyebabkan getaran sasis saat motor berputar terdistorsi langsung ke pembacaan akselerometer. Solusinya dilakukan dengan memasang lapisan busa spons peredam getaran (*double-tape foam*) di bawah PCB sensor serta membatasi koefisien $\alpha$ filter komplementer pada angka 0.98 agar kontribusi komponen akselerometer tereduksi secara tepat.
3. **Posisi Titik Berat (Center of Gravity):** Penataan baterai di tingkat atas sasis menghasilkan momen inersia yang terlalu besar, sehingga torsi motor 12V lambat mengimbangi kecepatan jatuh robot. Sebaliknya, saat baterai diletakkan terlalu rendah dekat permukaan lantai, frekuensi jatuh alami meningkat sehingga robot menjadi kaku dan bergetar cepat di tempat. Peletakan paket baterai di rak tingkat tengah-bawah (sekitar 6 cm dari poros roda) memberikan rasio inersia paling seimbang dan mudah dikontrol oleh sistem kendali.
4. **Penurunan Tegangan Baterai dan *Voltage Drop* L298N:** Tegangan kerja baterai 3S Li-Ion menurun dari 12.6V saat terisi penuh menjadi sekitar 10.2V saat mendekati kapasitas minimum. Ditambah *voltage drop* internal driver L298N sebesar sekitar 1.8V hingga 2V (akibat penggunaan transistor BJT), daya mekanis motor berkurang cukup besar meskipun nilai PWM identik, sehingga respon motor melambat dan robot rentan jatuh. Solusi yang diterapkan adalah melakukan kalibrasi dan pengujian utama pada rentang tegangan nominal baterai (11.1V - 12.2V). Untuk pengembangan selanjutnya, sistem dapat dilengkapi rangkaian pembagi tegangan (*voltage divider*) pada pin ADC ESP32 agar tegangan baterai dapat dipantau secara langsung.

## **8. Kesimpulan dan Video Demonstrasi**

### **8.1 Kesimpulan**

* Prototipe *Self-Balancing Robot* beroda dua berhasil dibangun dan memenuhi batasan fisik dimensi kerja (lebar 18 cm x kedalaman 12 cm x tinggi 26 cm) serta mampu berdiri tegak secara mandiri di titik *start*.
* Integrasi *Complementary Filter* ($\alpha = 0.98$) terbukti efektif meredam derau getaran motor dari data akselerometer (±4.5° menjadi ±0.8°) dan menghilangkan efek *drift* giroskop dengan sampling periodik pada interval `dt = 5 ms` (200 Hz).
* Penalaan kendali PID keseimbangan dengan nilai `Kp = 18.0`, `Ki = 0.0`, dan `Kd = 0.8` yang diintegrasikan dengan modul kompensasi *deadzone* motor (`MOTORSLACK = 30`) pada driver L298N serta mekanisme pengaman jatuh *safety cutoff* 45° mampu menghasilkan performa stabilitas robot yang responsif (*settling time* 0.4 hingga 0.6 detik) dan menyelesaikan lintasan 6 meter.
* Seluruh materi praktikum Modul 1 sampai Modul 5 telah berhasil diintegrasikan ke dalam sistem tertanam berbasis ESP32 secara terkoordinasi.

### **8.2 Tautan Video Demonstrasi dan Repositori**

* **Link Video Demonstrasi:** `[Isi Tautan Video Demo Uji Coba Robot]`
* **Link Repositori GitHub:** [https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git](https://www.google.com/search?q=https%3A%2F%2Fgithub.com%2Fdikaf065%2F-FP-Embed-SelfBalancingRobot-Kelompok2.git)
* **Link Pengumpulan:** [https://its.id/m/PengumpulanLaporanFPEmbed](https://www.google.com/search?q=https%3A%2F%2Fits.id%2Fm%2FPengumpulanLaporanFPEmbed)