# [AGENT 3] Silabus Workshop Intensif: Fondasi Pixhawk hingga Deployment MATLAB (4 Sesi)

**Target Peserta:** Seluruh tim peserta kompetisi (15 tim finalis / calon finalis).  
**Format:** 4 Sesi × 3–4 Jam (dapat dilaksanakan dalam 2 Hari Intensif atau 4 pertemuan mingguan).  
**Prinsip Pedagogi Mentor:** Peserta **dilarang** menyentuh Simulink/MATLAB untuk terbang sebelum lulus **Tahap 1 (Fondasi Pixhawk & Safety Non-MATLAB)**. Tujuannya agar peserta paham apa yang terjadi di balik layar autopilot dan tidak panik saat *hardware troubleshooting*.

---

## Ringkasan Peta Kurikulum 4 Sesi

| Sesi | Tajuk Modul | Proporsi Teori : Praktik | Luaran Wajib (*Exit Gate*) |
| :---: | :--- | :---: | :--- |
| **Sesi 1** | **Fondasi Hardware Pixhawk, ArduCopter & Safety (Non-MATLAB)** | 30% : 70% | Pixhawk ter-*flash* ArduCopter 4.5.x, semua sensor & RC CH5 terkalibrasi, *failsafe* diverifikasi di QGC/MP. |
| **Sesi 2** | **Setup Toolchain MATLAB R2025b+, ArduPilot SITL & Koneksi MAVLink** | 25% : 75% | MATLAB berhasil tersambung dua arah ke SITL (UDP) & ke Pixhawk meja (Serial/MAVProxy), membaca `LOCAL_POSITION_NED` & `RC_CHANNELS`. |
| **Sesi 3** | **Bedah Starter Template 1:1 & Desain Algoritma Peserta** | 30% : 70% | Peserta berhasil mengisi `student_mission_controller.m` / blok Simulink Kotak Kosong hingga misi lengkap lulus di SITL (`Sim Score >= 80`). |
| **Sesi 4** | **Sim-to-Real Verification & Bench-Test Tanpa Baling-Baling** | 15% : 85% | Kode identik dari Sesi 3 lolos *Bench-Test* fisik di Pixhawk meja (verifikasi RC CH5 *override*, *watchdog*, dan servo CH9 *dropper*). |

---

## Rincian Materi per Sesi

### Sesi 1 — Fondasi Pixhawk & Keselamatan Terbang (Non-MATLAB) [3.5 Jam]
* **1.1 Arsitektur Kelistrikan & Sinyal Pixhawk (45 menit):**
  * Pembagian jalur daya terpisah: Power Module $\to$ `POWER1` (otak), BEC/5V rail $\to$ *Servo Rail* (khusus aktuator servo *dropper* CH9 agar tidak membuat Pixhawk *brownout*!).
  * Perbedaan seri Pixhawk (2.4.8 vs 6C vs Cube Orange+), jalur `TELEM1` (Radio), `GPS1` (GPS+I2C Kompas), `RCIN`/`SBUS`, `MAIN OUT 1–4` (Motor Quad-X), `AUX OUT 1` (`SERVO9` Dropper).
  * **Aturan Emas Keselamatan:** Baling-baling **WAJIB LEPAS** di seluruh sesi dalam ruangan.
* **1.2 Flashing Firmware & Kalibrasi Wajib di Mission Planner / QGC (75 menit):**
  * Memilih target board yang benar (`CubeOrangePlus` vs `CubeOrange` vs `Pixhawk6C`), *Update Bootloader* bila diperlukan.
  * Urutan kalibrasi wajib: **Frame Class (Quad-X)** $\to$ **Accelerometer** $\to$ **Compass (External Priority)** $\to$ **Radio Calibration (AETR)** $\to$ **Flight Modes pada CH5 (`STABILIZE` / `LOITER` / `GUIDED`)**.
* **1.3 Konfigurasi Failsafe & Parameter Standar Panitia (60 menit):**
  * Memuat file `.param` panitia (`FENCE_*`, `FS_GCS_ENABLE`, `FS_THR_ENABLE`, `BATT_FS_*`, `SERVO9_FUNCTION = 0`).
  * Praktik simulasi gagal radio (matikan remote di meja $\to$ cek perubahan mode ke `RTL` di HUD QGC) dan uji respon servo CH9 via tab *Servo/Motor Test*.
* **1.4 Uji Kelulusan Sesi 1 (30 menit):**
  * Mentor memeriksa *PreArm status* tiap tim (harus bersih dari error IMU/Kompas/RC; toleransi hanya pada `No GPS Fix` jika di dalam ruangan).

### Sesi 2 — Setup Toolchain MATLAB R2025b+, SITL & MAVLink Bridge [3.5 Jam]
* **2.1 Instalasi & Verifikasi Toolbox MATLAB (45 menit):**
  * Verifikasi perintah `ver` di Command Window: pastikan `MATLAB`, `Simulink`, dan `UAV Toolbox` aktif pada R2025b (atau R2026a/b).
  * Penjelasan kebijakan lintas versi: pertukaran wajib via `.m`, cara pakai `Simulink.exportToVersion` bila ada anggota memakai R2026.
* **2.2 Setup ArduCopter SITL & MAVProxy Splitter (60 menit):**
  * Menjalankan ArduCopter SITL sebagai simulator *digital twin* Hari 1 dengan dua output UDP simultan: `127.0.0.1:14550` (ke QGC untuk visualisasi 2D/3D) dan `127.0.0.1:14551` (ke MATLAB untuk kendali).
  * Menjelaskan cara kerja MAVProxy pada Hari 2 untuk memecah 1 port COM Radio Telemetri menjadi 2 port UDP agar **QGC (layar proyektor MathWorks) dan MATLAB bisa menyala bersamaan tanpa bentrok COM Port**.
* **2.3 Bedah Protokol MAVLink2 di MATLAB (60 menit):**
  * Memahami `mavlinkdialect("common.xml")`, `mavlinkio`, `mavlinksub`, dan konvensi frame **NED (North-East-Down)** — penekanan khusus bahwa **sumbu $Z$ negatif berarti NAIK** ($z = -2.5	ext{ m}$ berarti ketinggian $2.5	ext{ m}$ di atas tanah!).
* **2.4 Praktik Koneksi Pertama (45 menit):**
  * Menjalankan tes *read-only* telemetri pada SITL lalu pindah ke Pixhawk fisik di meja menggunakan `lock_mavlink_interface.m`.

### Sesi 3 — Starter Template 1:1 & Perancangan Algoritma Misi Peserta [4 Jam]
* **3.1 Arsitektur Area Terkunci vs Kotak Kosong Peserta (45 menit):**
  * Memahami apa yang **dilarang diubah** (`config_competition_params.m`, `lock_safety_envelope.m`, `lock_mavlink_interface.m`) dan apa yang **menjadi penilaian utama** (`student_mission_controller.m` / subsistem `Student_Controller` di Simulink).
  * Memahami cara kerja saklar 1-baris `MODE = 'OFFLINE_6DOF' | 'SITL' | 'HARDWARE'`.
* **3.2 Membangun Model Simulink Otomatis (`build_starter_simulink_model.m`) (45 menit):**
  * Menjalankan skrip builder agar setiap laptop (baik R2025b maupun R2026) menghasilkan file `.slx` bersih sesuai versinya sendiri.
* **3.3 Implementasi Outer-Loop Control & Mission State Machine (105 menit):**
  * Merancang kontroler posisi-ke-kecepatan (PD/PID dengan *anti-windup* dan *feedforward* halus) serta *State Machine* 6 tahap (`IDLE -> TAKEOFF -> NAV_WP1 -> NAV_WP2 -> HOVER_DROP -> RTL_LAND`).
  * Menguji algoritma di `OFFLINE_6DOF` lalu di `ArduCopter SITL` hingga *overshoot* rendah, *settling time* cepat, dan *payload drop* aktif tepat di atas target.
* **3.4 Analisis Grafik & Skor Sim-to-Real (`evaluate_sim_to_real.m`) (45 menit):**
  * Cara membaca metrik RMSE 3D, *Altitude Error*, *Drop Precision*, dan ekspor grafik standar untuk laporan penjurian Hari 1.

### Sesi 4 — Hardware Integration & Bench-Test Tanpa Baling-Baling [3.5 Jam]
* **4.1 Prosedur Pindah dari SITL ke Pixhawk Fisik (30 menit):**
  * Mengubah `MODE = 'SITL'` $\to$ `MODE = 'HARDWARE'`, mencocokkan port COM / UDP MAVProxy, dan memeriksa laju *heartbeat* (1 Hz) serta telemetri `LOCAL_POSITION_NED` (20 Hz).
* **4.2 Simulasi Uji Bench-Test Hari 1 (120 menit):**
  * **Tes 1 — Verifikasi CH5 Override:** Pindahkan saklar CH5 di remote dari `GUIDED` ke `LOITER` $\to$ pastikan `lock_safety_envelope.m` langsung memblokir output perintah MATLAB dan mencetak status `[SAFETY OVERRIDE ACTIVE]`.
  * **Tes 2 — Verifikasi Watchdog:** Cabut kabel radio/hentikan *heartbeat* simulasi $\to$ pastikan deteksi *timeout* $<3$ detik memicu abort aman.
  * **Tes 3 — Verifikasi Aktuator Dropper:** Jalankan pemicu *state* `HOVER_DROP` $\to$ verifikasi servo CH9 bergerak fisik dari posisi *LOCK* (`1100 µs`) ke *RELEASE* (`1900 µs`).
  * **Tes 4 — Uji Arah Respon Motor (Tanpa Prop):** Verifikasi arah koreksi motor/sikap dan konsistensi sumbu NED.
* **4.3 Klinik Troubleshooting & Brief Scrutineering Pra-Lomba (60 menit):**
  * Sesi tanya-jawab error spesifik tiap tim dan penjelasan syarat video bukti *hover* manual (jika tim membawa wahana sendiri).
