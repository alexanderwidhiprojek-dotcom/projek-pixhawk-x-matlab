# [AGENT 1] Matriks Kepatuhan Hardware Pixhawk (Standar Latihan vs Final)

## 1. Perbandingan Spesifikasi & Kelayakan Lomba

| Seri Pixhawk | Arsitektur / MCU | RAM / Flash | IMU & Isolasi Getar | Output PWM | Kelayakan Jalur B (MAVLink Offboard) | Kelayakan Jalur A (Simulink Code-Gen) | Status Resmi di Kompetisi |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| **Pixhawk 2.4.8** *(FMUv2)* | STM32F427 (168 MHz) | 256 KB / 2 MB *(banyak clone terbatas 1 MB akibat errata silikon)* | Dual IMU lama, **tanpa peredam getar & pemanas** | 8 Main + 6 Aux (14) | **LULUS TERBATAS** (aman untuk bench-test & latihan dasar, rawan limit log/EKF) | **TIDAK LAYAK / DILARANG** (memori habis, banyak fitur ArduPilot dipangkas) | **HANYA UNTUK LATIHAN / BENCH TEST.** Dilarang untuk Final Hari 2 & Jalur A. |
| **Pixhawk 4** *(FMUv5)* | STM32F765 (216 MHz) | 512 KB / 2 MB | Dual IMU, tanpa pemanas internal | 8 Main + 8 Aux (16) | **LULUS** | **LULUS** (resmi didukung PX4/ArduPilot) | **LOLOS FINAL** (bila unit sehat; catatan: sudah *discontinued*). |
| **Pixhawk 4 Mini** *(FMUv5)* | STM32F765 (216 MHz) | 512 KB / 2 MB | Dual IMU, tanpa IO board | **8 PWM saja** | **LULUS TERBATAS** (cukup untuk Quad + 1 servo dropper) | **LULUS TERBATAS** | **LOLOS BERSYARAT** (hanya untuk Quad-X; tidak cukup untuk Hexa/VTOL kompleks). |
| **Pixhawk 6C / 6C Mini** *(FMUv6C)* | STM32H743 (480 MHz) | **1 MB / 2 MB** | Dual IMU modern + **foam peredam getar internal** | 16 (6C) / 14 (6C Mini) | **SANGAT DIREKOMENDASIKAN** | **SANGAT DIREKOMENDASIKAN** | **STANDAR UTAMA REKOMENDASI PANITIA (Best Value & Ringan).** |
| **Pixhawk 6X** *(FMUv6X)* | STM32H753 (480 MHz) | **1 MB / 2 MB** | **Triple IMU + Dual Baro**, pemanas & isolasi, **Ethernet 100 Mbps** | 16 PWM | **SANGAT DIREKOMENDASIKAN** | **SANGAT DIREKOMENDASIKAN** | **LOLOS FINAL (Tier Premium, siap upgrade Companion Computer).** |
| **Cube Orange / Cube Orange+** | STM32H753 *(Orange)* / STM32H757 *(Orange+)* | **1 MB / 2 MB** | **Triple IMU (2 terisolasi & berpemanas)**, dual power input | 14 PWM (via Carrier Board) | **SANGAT DIREKOMENDASIKAN** | **SANGAT DIREKOMENDASIKAN** | **STANDAR UTAMA TESTBED PANITIA (Paling Tahan Banting).** |

---

## 2. Aturan Keras Hardware (Hardware Compliance Rules)

### Wajib Lolos untuk Final Hari 2
1. **Flight Controller:** Minimal generasi **STM32F7 / STM32H7** (**Pixhawk 6C, 6C Mini, 6X, Pixhawk 4, Cube Orange, atau Cube Orange+**).
2. **GPS + Kompas Eksternal:** Modul GPS berbasis u-blox M8N / M9N / M10 terpasang pada tiang (*mast*) minimal 10 cm di atas pelat daya untuk menghindari interferensi magnetik arus ESC.
3. **Tautan Telemetri (Jalur B):** Radio Telemetri SiK 433 MHz atau 915 MHz (daya 100 mW–500 mW) dengan **NetID unik per wahana** agar tidak terjadi tabrakan frekuensi saat 2–3 unit beroperasi bergantian.
4. **Radio Control (RC) Fisik:** Sistem 2.4 GHz minimal 6 channel (misal Radiomaster/FrSky/FlySky) dengan **Channel 5 dikonfigurasi sebagai saklar 3-posisi (`STABILIZE` / `LOITER` / `GUIDED`)** dan *receiver failsafe* aktif.
5. **Baterai & Power Module:** LiPo 3S–6S kondisi sehat (resistansi internal merata, tidak kembung) dengan **Power Module terkalibrasi tegangan & arusnya** serta *Buzzer / Safety Switch* berfungsi.

### Dilarang Keras pada Final Hari 2
* **Pixhawk 2.4.8 clone** (khususnya versi 1 MB Flash yang memangkas fitur EKF3/Fence/Lua dan konektor JST-GH/DF13 longgar).
* Penggunaan kabel USB panjang sebagai pengganti radio telemetri saat terbang bebas.
* Mematikan `ARMING_CHECK` (`ARMING_CHECK = 0`) saat sesi terbang Hari 2.
* Menggunakan baterai LiPo dengan tegangan per sel $<3.75	ext{ V}$ saat hendak lepas landas atau sel tidak seimbang ($\Delta V > 0.05	ext{ V}$).
