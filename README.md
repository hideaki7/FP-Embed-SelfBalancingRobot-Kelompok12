# Final Project Praktikum Sistem Tertanam

## Self-Balancing Robot Berbasis ESP32-S3, MPU6500, dan Kendali PID Real-Time
- **Kelompok 12**
- **Anggota**:
  1. Hasna Widyaningrum - 5024241004
  2. Samuel Hideaki Tangke Arung - 5024241062
  3. Athallah Ramadhan - 5024241074

---

## 2. Latar Belakang & Tujuan
Robot beroda dua memiliki dinamika *inverted pendulum* yang tidak stabil secara alami. Tanpa koreksi torsi roda secara terus-menerus, pusat massa robot langsung jatuh ke depan atau ke belakang akibat gravitasi. Kami merancang sistem kendali umpan balik tertutup (*closed-loop control*) pada mikrokontroler `ESP32-S3` untuk membaca kemiringan sasis secara cepat dan menggerakkan kedua roda ke arah jatuh agar robot tetap tegak.

Proyek ini menargetkan dua capaian fungsional utama:
- Robot berdiri tegak secara mandiri di atas dua roda tanpa penyangga eksternal.
- Robot bergerak maju menempuh lintasan uji sepanjang 1 meter melalui kendali jarak jauh berbasis Wi-Fi tanpa jatuh.

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)

| Kategori | Komponen | Jml | Spesifikasi | Harga Satuan | Subtotal |
| :--- | :--- | :---: | :--- | :---: | :---: |
| Rangka | Sasis 3D Print + Pengunci | 1 set | `Sasis_v7_6_plus_Pengunci_PrintReady.stl` (~121g PLA) | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Adaptor Bodi Motor N20 + Baut M3 | 2 + 4 | Lubang kolong 22.6 x 19.6 mm | Rp - *(menyusul)* | Rp - *(menyusul)* |
| Penggerak | Motor DC N20 | 2 | 6V 300 RPM, as 3 mm D-shaft | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Roda N20 | 2 | Diameter 34 mm, lebar 7 mm | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Kapasitor Keramik `100nF` (`104`) | 2 | Non-polar, disolder langsung pada terminal tiap motor | Rp - *(menyusul)* | Rp - *(menyusul)* |
| Kontrol | `ESP32-S3-DevKitC-1 N16R8` | 1 | Dual USB-C, 240 MHz Dual-Core | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Driver Motor `TB6612FNG` | 1 | Dual H-Bridge 16-pin + female header | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Sensor IMU `MPU6500` / `GY-6500` | 1 | I2C (`GPIO 16/17`, alamat `0x68`) | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Step-Down `LM2596` | 1 | Output diset `5.00 V` menuju pin `5V` ESP32-S3 | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | Elko `470uF 35V` + Terminal `KF301` | 2 + 1 | Filter jalur `VM +7.4V` dan `+5.00V` | Rp - *(menyusul)* | Rp - *(menyusul)* |
| | PCB Lubang Double-Layer | 1 | 70 x 90 mm, terpasang di rel Lantai 2 | Rp - *(menyusul)* | Rp - *(menyusul)* |
| Daya | Saklar `KCD1-101` + Holder 2S + 2x `18650` | 1 set | 7.4V nominal / 8.4V penuh | Rp - *(menyusul)* | Rp - *(menyusul)* |
| **Total Biaya** | | | | | **Rp - *(menyusul)*** |

### Desain Mekanik & Sasis Prototipe
Kami mencetak rangka utama menggunakan material PLA pada sasis v7 dengan pemisahan tiga lantai: Lantai 1 untuk kedua motor N20 dan roda, Lantai 2 untuk PCB kontrol beserta driver dan mikrokontroler, serta Lantai 3 untuk penempatan baterai 2S 18650.

![Desain Sasis Posisi Berdiri](assets/sasis_berdiri.png)

![Desain Sasis Orientasi Cetak](assets/sasis_cetak.png)

---

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Diagram Blok Sistem
![Diagram Blok Sistem](assets/block_diagram.svg)

### 4.2 Skematik Wiring & Pemisahan Daya (Proteus Schematic Style)
![Skematik Wiring Proteus](assets/wiring_diagram.svg)

| Fungsi | Pin ESP32-S3 | Pin Modul Tujuan | Keterangan |
| :--- | :---: | :--- | :--- |
| I2C Data | `GPIO 16` | `MPU6500` `SDA` | I2C 400 kHz |
| I2C Clock | `GPIO 17` | `MPU6500` `SCL` | I2C 400 kHz |
| PWM Motor Kiri | `GPIO 9` | `TB6612FNG` `PWMA` | LEDC 20 kHz 8-bit |
| Arah Motor Kiri | `GPIO 10`, `GPIO 11` | `TB6612FNG` `AIN2`, `AIN1` | GPIO Output |
| Standby Driver | `GPIO 12` | `TB6612FNG` `STBY` | `LOW` saat jatuh atau disarm |
| Arah Motor Kanan | `GPIO 13`, `GPIO 14` | `TB6612FNG` `BIN1`, `BIN2` | GPIO Output |
| PWM Motor Kanan | `GPIO 8` | `TB6612FNG` `PWMB` | LEDC 20 kHz 8-bit |
| Emergency Arm/Kill | `GPIO 0` | Tombol `BOOT` onboard | Tekan singkat untuk toggle |

Kami memisahkan suplai daya aktuator (`VM +7.4V` langsung dari baterai melalui saklar `KCD1-101` ke `TB6612FNG`) dari jalur logika (`+5.00V` hasil regulasi `LM2596` menuju pin `5V` `ESP32-S3`, serta `3V3` untuk logika `TB6612FNG` dan `MPU6500`) dengan satu titik referensi `GND` bersama dan kapasitor elko `470uF` di tiap rel tegangan.

---

## 5. Implementasi Metode (Inti Teknis)

### 5.1 Data Akuisisi, Periferal, & Filtering
Pada tingkat perangkat keras, kami menginisialisasi seluruh pin arah motor `TB6612FNG` (`AIN1`, `AIN2`, `BIN1`, `BIN2`, `STBY`) serta tombol `BOOT` (`GPIO 0`) menggunakan antarmuka GPIO dasar seperti pada Modul 1. Untuk mengendalikan kecepatan kedua motor DC N20, kami mengonfigurasi dua kanal LEDC PWM beresolusi 8-bit pada frekuensi 20 kHz (`ledcAttach` dan `ledcWrite`) beserta konversi tanda perintah menjadi logika putar maju, mundur, dan *short brake* seperti pada Modul 2.

Pembacaan orientasi robot berjalan melalui protokol I2C berkecepatan 400 kHz pada pin `GPIO 16` (`SDA`) dan `GPIO 17` (`SCL`), serta pengiriman telemetri ke komputer dan antarmuka web melalui komunikasi serial 115200 baud seperti pada Modul 3. Dalam [imu.h](src/imu.h), firmware mengaktifkan *Digital Low-Pass Filter* (DLPF) internal `MPU6500` pada register `CONFIG = 0x03` (~41 Hz untuk *gyroscope* agar delay fase tetap kecil) dan `ACCEL_CONFIG_2 = 0x04` (~21.2 Hz untuk *accelerometer* agar getaran mekanis sasis teredam). Saat robot dinyalakan dalam kondisi diam, firmware mengambil rata-rata 300 sampel untuk menghitung bias *gyroscope* dan menjaganya agar tidak tertimpa apabila robot terdeteksi bergerak.

Untuk menjamin waktu cuplik yang konsisten, kami memisahkan tugas ke dua inti prosesor `ESP32-S3` menggunakan FreeRTOS, hardware timer interrupt 200 Hz (`dt = 5 ms`), serta Task Watchdog (`1500 ms`) seperti pada Modul 4. Inti prosesor **Core 1** menjalankan `controlTask` berprioritas tinggi yang dibangunkan oleh ISR timer setiap 5 ms, sementara **Core 0** menangani Wi-Fi SoftAP, HTTP WebServer, dan pembacaan Serial tanpa mengganggu ketepatan waktu loop kendali. Pada tahap pemrosesan data di [control.h](src/control.h), sudut mentah *accelerometer* (`atan2(-ax, az)`) digabung dengan integrasi laju *gyroscope* menggunakan *Complementary Filter* seperti pada Modul 5:

$$\theta_k = \alpha(\theta_{k-1} + \omega_k \cdot dt) + (1 - \alpha)\theta_{\text{acc}, k}$$

Nilai bobot akhir $\alpha = 0.982$ meredam lonjakan akselerasi linear akibat getaran motor sambil tetap mengoreksi *drift* sudut secara cepat.

### 5.2 Sistem Kontrol & Proses Tuning
Pengendalian keseimbangan menerapkan algoritma PID (*Proportional-Integral-Derivative*) dengan suku derivatif langsung dari laju *gyroscope* (*derivative on measurement*) seperti pada Modul 5:

$$u = K_p (\theta_{\text{filtered}} - \theta_{\text{target}}) + \text{clamp}\left(\int K_i e \, dt\right) + K_d \omega_{\text{gyro}}$$

Firmware menambahkan *conditional anti-windup* dengan peluruhan ringan pada suku integral agar torsi tidak terus menumpuk saat motor mencapai batas daya, *soft deadzone ramp* (`minPwm`) pada rentang perintah kecil untuk menghilangkan hentakan awal, serta pemutus motor otomatis apabila kemiringan melebihi `Fall Limit`. Untuk pengendalian jarak jauh lewat HP, kami membangun halaman web lokal ([index.html](web/index.html)) yang tertanam langsung di memori flash `ESP32-S3` (`http://192.168.4.1`) dan server lokal berbasis Python (`http://localhost:8080`). Perintah maju dan mundur menggeser $\theta_{\text{target}}$ sebesar `Max Sudut Gerak` sehingga robot bergerak mengikuti aksi kendali keseimbangan, sedangkan perintah belok memberikan selisih PWM diferensial antar kedua roda.

Proses tuning berlangsung secara bertahap lewat halaman web secara *live* sebelum disimpan ke memori NVS (`Preferences`). Pada awalnya kami menguji motor *gearbox* kuning dengan `minPwm` tinggi (50-80), namun celah gigi (*backlash*) memicu getaran kuat sehingga kami beralih ke motor DC N20 yang jauh lebih presisi dengan `minPwm = 22`. Kami mematikan `Ki` terlebih dahulu untuk mencari `Setpoint` mekanis di sekitar `-4.9°` dan menaikkan `Kp` hingga robot mampu menahan beban, lalu menyetel `Kd = 0.6` untuk meredam ayunan balik, `Ki = 105` untuk menahan posisi diam, serta menyamakan kecepatan roda kiri dan kanan dengan `Trim Kiri = 0.84` dan `Trim Kanan = 1.01`.

![Parameter Tuning Akhir pada Antarmuka Web](assets/tuning_akhir.jpg)

| Parameter | Nilai Akhir | Keterangan |
| :--- | :---: | :--- |
| `Kp` (Proporsional) | `62` | Penguatan koreksi sudut utama |
| `Ki` (Integral) | `105` | Penahan posisi terhadap *steady-state drift* |
| `Kd` (Derivatif) | `0.6` | Peredam kecepatan sudut jatuh |
| `Setpoint` | `-4.9°` | Sudut keseimbangan mekanis sasis |
| `Alpha Filter` | `0.982` | Bobot *gyroscope* pada *Complementary Filter* |
| `Min PWM` | `22` | Kompensasi *deadzone* motor N20 |
| `Max PWM` | `155` | Batas PWM aman untuk kestabilan daya |
| `Trim Kiri / Trim Kanan` | `0.84 / 1.01` | Penyeimbang perbedaan kecepatan kedua motor |
| `Fall Limit` | `70°` | Batas kemiringan pemutus motor |
| `Max Sudut Gerak` | `4°` | Pergeseran sudut target saat maju/mundur |
| `Max PWM Belok` | `45` | Selisih PWM diferensial untuk berbelok |

---

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Grafik Serial Plotter (Raw vs Filtered & Respon PWM)
Grafik di bawah diambil dari cuplikan data telemetri pada [telemetry_data.csv](assets/telemetry_data.csv) berdurasi 10,54 detik (105 sampel). Selama fase berdiri di sekitar target `-3.35°` hingga menerima perintah gerak (`target` bergeser ke `-7.35°` dan `-1.88°`), data mentah *accelerometer* (`Raw Accel`) berfluktuasi antara `-10.68°` sampai `+6.78°` akibat getaran dan percepatan sasis, sedangkan keluaran *Complementary Filter* (`Filtered Pitch`) tetap halus mengikuti garis target dengan respon PWM yang teratur.

![Grafik Serial Plotter Raw vs Filtered](assets/serial_plotter_chart.svg)

### 6.2 Tabel Pengujian Performa di Lintasan
Pengujian gerak maju melalui kendali jarak jauh Wi-Fi dilakukan pada lintasan lurus sepanjang **1 meter** sebanyak 3 kali percobaan.

| Percobaan | Jarak Tempuh (m) | Waktu Tempuh (detik) | Status | Catatan Parameter |
| :---: | :---: | :---: | :---: | :--- |
| 1 | 1.0 | 4 | Berhasil | `Kp=62, Ki=105, Kd=0.6, Setpoint=-4.9°` |
| 2 | 1.0 | 4 | Berhasil | `Kp=62, Ki=105, Kd=0.6, Setpoint=-4.9°` |
| 3 | 1.0 | 5 | Berhasil | `Kp=62, Ki=105, Kd=0.6, Setpoint=-4.9°` |

---

## 7. Analisis Kendala & Evaluasi
Selama perakitan dan pengujian lapangan, kami menemukan tiga kendala utama beserta evaluasinya:

1. **Akurasi pembacaan `MPU6500` menurun**: Pembacaan sudut mentah sensor sempat menunjukkan fluktuasi dan *offset* yang kurang stabil. Kemungkinan penyebabnya adalah proses penyolderan header atau kabel dilakukan tanpa mencabut modul `MPU6500` terlebih dahulu, sehingga paparan panas berlebih dari solder memengaruhi sensitivitas komponen MEMS internal. Sebagai mitigasi, kami melakukan kalibrasi bias *gyroscope* ulang saat kondisi diam dan memperkuat filter *hardware* DLPF pada register sensor.
2. **Trade-off getaran mekanis terhadap nilai PWM**: Saat `Kp` atau batas PWM disetel tinggi agar torsi koreksi cepat, bodi robot ikut bergetar cukup kuat ketika mempertahankan keseimbangan. Sebaliknya, saat nilai PWM diturunkan untuk meredam getaran, tenaga motor tidak cukup kuat untuk menahan kemiringan ketika robot terdorong. Kami mengatasinya dengan memasang kapasitor `100nF` pada terminal motor N20, menurunkan `Min PWM` ke `22`, serta menambahkan *soft deadzone ramp* pada kode kendali.
3. **Dudukan PCB pada rel sasis kurang rapat**: Celah pada slot rel Lantai 2 membuat PCB kontrol tidak terkunci sepenuhnya kaku. Setiap kali robot terjatuh selama proses tuning awal, PCB sedikit bergeser terhadap sasis sehingga mengubah titik berat relatif terhadap `MPU6500` dan menggeser nilai `Setpoint` (`-3°` hingga `-6°`). Penambahan pengunci sasis membantu menahan pergeseran tersebut, diikuti penyesuaian ulang tombol `Ambil Sudut Sekarang -> Setpoint` di antarmuka web sebelum percobaan lintasan.

---

## 8. Kesimpulan & Video Demonstrasi
- Robot *self-balancing* berbasis `ESP32-S3`, `MPU6500`, `TB6612FNG`, dan dua motor DC N20 berhasil mengintegrasikan materi Modul 1 sampai Modul 5 ke dalam loop kendali *real-time* 200 Hz beserta antarmuka web lokal untuk tuning PID dan *remote control* nirkabel.
- Melalui kombinasi *Complementary Filter* (`alpha = 0.982`) dan kendali PID (`Kp = 62`, `Ki = 105`, `Kd = 0.6`, `Setpoint = -4.9°`), robot mampu berdiri secara mandiri dan menyelesaikan seluruh 3 kali percobaan gerak maju sejauh 1 meter dalam waktu 4 hingga 5 detik.
- **Tautan Video Demonstrasi**: [Video Demonstrasi Robot Self-Balancing Kelompok 12 (Google Drive)]([https://drive.google.com/drive/folders/REPLACE_WITH_DEMO_VIDEO_LINK](https://drive.google.com/drive/folders/1Jgx-AAJaWnhrFg7JmRyihCqwgquN66tt?usp=drive_link))
