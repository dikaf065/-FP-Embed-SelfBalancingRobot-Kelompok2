# LAPORAN FINAL PROJECT PRAKTIKUM SISTEM TERTANAM 2026/2027

## SELF-BALANCING ROBOT

**Laboratorium B401 - Departemen Teknik Komputer**  
**Institut Teknologi Sepuluh Nopember (ITS)**

---

## 1. Identitas Kelompok

- **Judul Proyek:** Self-Balancing Robot
- **Kelompok:** 02
- **Repositori GitHub:** https://github.com/dikaf065/-FP-Embed-SelfBalancingRobot-Kelompok2.git
- **Anggota Kelompok:**
  a. Andika Fathurrahman Achiral (5024221065)
  b. Sultan Syarief Usman (5024231006)
  c. Kelvin Krismora Gultom (5024231062)

---

## 2. Latar Belakang dan Tujuan

Sistem self-balancing robot beroda dua mengadopsi prinsip dasar inverted pendulum yang secara fisik berada dalam kondisi kesetimbangan labil (unstable equilibrium). Pusat massa robot terletak di atas titik tumpu poros roda, sehingga percepatan gravitasi akan langsung menarik sasis jatuh ke depan atau ke belakang apabila tidak ada torsi penyeimbang pada roda. Untuk menjaga posisinya tetap tegak, robot memerlukan siklus kendali tertutup (closed-loop) dengan frekuensi sampling tinggi. Sensor IMU membaca perubahan sudut kemiringan secara kontinu, kemudian mikrokontroler memproses data tersebut menggunakan algoritma kendali dan mengeksekusi sinyal PWM ke motor driver untuk menggerakkan roda ke arah jatuhnya robot sehingga titik tumpu kembali berada tepat di bawah pusat massa.

Tujuan dan target spesifikasi implementasi proyek ini meliputi:

- Merancang dan merakit prototipe fisik robot beroda dua dengan dimensi terukur tidak melebihi lebar 20 cm dan tinggi 30 cm.
- Memastikan robot mampu berdiri tegak secara mandiri di posisi awal (start point) tanpa bantuan penyangga fisik eksternal.
- Mengendalikan pergerakan robot maju dan bermanuver melewati lintasan uji dari check point 1 hingga 3 secara stabil menggunakan kendali nirkabel dari smartphone tanpa terjatuh.
- Mengintegrasikan materi praktikum Modul 1 hingga Modul 5, mencakup konfigurasi GPIO dan periferal mikrokontroler, pembangkitan PWM motor DC, komunikasi data sensor via I2C/UART, pemanfaatan timer interrupt untuk menjamin waktu eksekusi yang deterministik, serta implementasi digital filtering dan algoritma kendali PID.

---

## 3. Spesifikasi Hardware dan Bill of Materials (BOM)

Sasis robot dirancang menggunakan konfigurasi bertingkat berbahan akrilik/PLA dengan ukuran terluar 18 cm x 12 cm dan tinggi total 26 cm, memenuhi batasan maksimal ruang uji (20 cm x 30 cm). Penempatan modul baterai diletakkan pada rak sasis bagian bawah tepat di atas poros motor. Konfigurasi ini ditujukan untuk meminimalkan Center of Gravity (CoG) dan menjaga inersia robot tetap terkendali saat motor melakukan akselerasi dan deselerasi mendadak.

| No | Nama Komponen | Spesifikasi | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Mikrokontroler | ESP32 DevKit V1 (Dual-core, Wi-Fi/Bluetooth) | 1 unit | 75.000 | 75.000 |
| 2 | Motor DC | Motor DC Gearbox 12V (dengan/tanpa Rotary Encoder) | 2 unit | 85.000 | 170.000 |
| 3 | Sumber Daya | Baterai Li-Ion 18650 3S (11.1V - 12.6V) | 1 paket | 90.000 | 90.000 |
| 4 | Regulator Daya | Step-Down Buck Converter LM