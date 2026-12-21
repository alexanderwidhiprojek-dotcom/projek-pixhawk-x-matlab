# [AGENT 1] Audit Kelayakan Arsitektur MATLAB × Pixhawk (Jalur A vs Jalur B)

## 1. Definisi Operasional "Full MATLAB" pada Ekosistem Pixhawk

Berbeda dengan drone edukasi tertutup seperti Parrot Mambo/Minidrone yang bersifat *plug-and-play* di dalam Simulink, **Pixhawk adalah flight controller kelas industri/riset berbasis RTOS (NuttX/ChibiOS)** yang menuntut prosedur konfigurasi dan keselamatan fisik di luar MATLAB. Agar tidak terjadi kesalahpahaman antara panitia, mentor, peserta, dan pihak MathWorks, definisi **"Coding Full MATLAB"** dikunci secara eksplisit sebagai berikut:

* **Wajib 100% di MATLAB/Simulink:** Seluruh algoritma *guidance*, *trajectory generation*, *outer-loop control* (posisi/kecepatan/yaw), *mission state machine*, estimasi/filtering tambahan, serta logika pemicu aktuator (*payload dropper* servo CH9).
* **Alat Non-MATLAB yang Sah & Wajib (Bukan Bagian Coding Misi):**
  1. **QGroundControl (QGC) / Mission Planner:** Hanya untuk *flashing* firmware dasar, kalibrasi sensor (akselerometer, giroskop, kompas, radio RC, ESC), inspeksi *pre-arm check*, dan perekaman/unduh *DataFlash log* (`.bin`).
  2. **ArduPilot SITL (atau WSL2 Toolchain):** Sebagai simulator *Software-in-the-Loop* Hari 1 yang menjalankan firmware autopilot identik dengan Hari 2.
  3. **Transmitter RC Fisik (2.4 GHz):** Wajib terhubung langsung ke receiver Pixhawk sebagai **Hard Safety Override (Channel 5)** yang dapat merebut kendali dari MATLAB kapan saja dalam $<50	ext{ ms}$.

---

## 2. Perbandingan Objektif Dua Arsitektur Resmi MathWorks × Pixhawk

| Kriteria Evaluasi | Jalur A: Simulink Onboard Code-Gen (`PX4 / ArduPilot Support Package` + `Embedded Coder`) | Jalur B: MATLAB/Simulink MAVLink Offboard (`UAV Toolbox mavlinkio` + ArduCopter `GUIDED`) |
| :--- | :--- | :--- |
| **Mekanisme Kerja** | Model Simulink dikompilasi menjadi C++ (`Embedded Coder`) lalu di-*flash* langsung menggantikan/menyisip pada modul firmware di dalam mikrokontroler Pixhawk. | Algoritma MATLAB/Simulink berjalan di laptop GCS dan mengirim perintah kecepatan/posisi/servo ke ArduCopter mode `GUIDED` via protokol MAVLink2 (UDP saat SITL, Radio Telemetri/Serial saat Hari 2). |
| **Lisensi Toolbox Wajib** | `MATLAB`, `Simulink`, `UAV Toolbox`, `MATLAB Coder`, `Simulink Coder`, **`Embedded Coder`**, + Support Package (PX4 atau ArduPilot). | `MATLAB`, `Simulink`, `UAV Toolbox` (memiliki fungsi native `mavlinkdialect`, `mavlinkio`, `mavlinksub`). **Tidak wajib `Embedded Coder`.** |
| **Jalur Hari 1 (Simulasi) $\to$ Hari 2 (Terbang)** | Host Target Simulation (jMAVSim/Gazebo/SITL) $\to$ ganti *Hardware Board Target* $\to$ *Build & Deploy* via USB (waktu kompilasi 5–20 menit). | ArduCopter SITL via UDP (`127.0.0.1:14550`) $\to$ ganti 1 variabel `MODE = 'HARDWARE'` ke COM Port Radio Telemetri (`57600` bps) dalam **< 10 detik tanpa re-compile**. |
| **Kesesuaian 1:1 Sim-to-Real** | Tinggi secara arsitektur onboard, tetapi sangat sensitif terhadap perbedaan massa/inersia jika peserta menimpa *inner-loop attitude/rate controller*. | **Sangat tinggi & deterministik:** firmware *inner-loop* (EKF3 + rate/attitude PID) yang jalan di ArduCopter SITL Hari 1 **identik baris-per-baris** dengan firmware ArduCopter di Pixhawk Hari 2. |
| **Kompatibilitas Hardware Pixhawk** | **Ketat:** Wajib generasi STM32F7/H7 (Pixhawk 4, 6C, 6X, Cube Orange/Orange+). **Pixhawk 2.4.8 (F427) sering gagal *flash overflow* / tidak didukung resmi untuk model kompleks.** | **Universal:** Jalan mulus di **semua versi Pixhawk** (2.4.8 untuk latihan meja, hingga 6C/6X/Cube Orange+ untuk final). |
| **Risiko Lapangan untuk 15 Finalis dalam 1 Hari** | **Tinggi:** Rawan macet di *toolchain* WSL2, konflik Python (`empy`), *update bootloader* Cube Orange+, waktu *flashing* per tim lama, dan risiko *flip/crash* jika PID *inner-loop* peserta tidak stabil. | **Rendah (Terkendali):** Tidak ada proses *flash* firmware peserta ke chip saat Hari 2. Stabilitas dasar selalu dijaga ArduCopter; pilot *safety* tinggal flip CH5 ke `LOITER` jika skrip peserta error. |
| **Ketergantungan Tautan Radio** | **Mandiri (*Fully Onboard*):** Tetap berjalan walau sinyal laptop putus. | **Butuh tautan telemetri (SiK 433/915 MHz atau Wi-Fi 5 GHz):** Wajib dilengkapi *watchdog* komunikasi & ArduPilot `FS_GCS_ENABLE` untuk otomatis `RTL`/`LAND` jika sinyal putus $>3$ detik. |
| **Nilai Pamer di Depan MathWorks** | Sangat impresif (*end-to-end Model-Based Design*), cocok untuk *roadmap* tahun ke-2 saat hardware seragam telah didukung penuh. | Sangat solid & profesional bila didampingi **Live Telemetry Dashboard MATLAB + Grafik Sim-vs-Real Real-Time**, meminimalkan risiko demo gagal/crash di depan sponsor. |

---

## 3. Keputusan Final Arsitektur Kompetisi

**KEPUTUSAN: Tetapkan JALUR B (MATLAB/Simulink MAVLink Offboard 1:1 SITL $\to$ ArduCopter Hardware) sebagai JALUR UTAMA WAJIB bagi seluruh 15 Finalis.**

### Alasan Rekayasa di Balik Keputusan
1. **Menyelamatkan Jadwal 3 Hari 2 Malam untuk 15 Tim:** Dengan Jalur B, pergantian antar tim di Hari 2 tidak memerlukan *flashing firmware* ulang maupun *re-calibration*. Tim cukup menancapkan dongle radio telemetri (atau mengarahkan laptop ke port radio *ground station* panitia), menjalankan *bench check* singkat, dan langsung terbang dalam slot 20 menit per tim.
2. **Keamanan Maksimal di Depan Perwakilan MathWorks:** Bagi sponsor seperti MathWorks, **15 tim terbang bersih tanpa *crash* dengan kesesuaian grafik simulasi-vs-realitas yang terukur** jauh lebih meyakinkan untuk meloloskan proposal *support hardware* tahun depan dibandingkan 10 tim gagal *build* WSL2 dan 2 drone jatuh akibat *rate controller* osilasi.
3. **Transisi Halus dari Masa Latihan ke Final:** Mentor yang masih menggunakan Pixhawk 2.4.8 di meja kerja dapat langsung mengetes seluruh *Starter Template* hari ini juga, lalu memindahkannya tanpa ubahan kode ke Pixhawk 6C / Cube Orange+ pada hari final.
4. **Kesiapan Upgrade ke Jalur A (Roadmap Tahun Depan):** Struktur blok *Starter Template* tetap dipisah antara *Guidance/Outer-Loop* (Area Peserta) dan *Safety/Interface* (Area Panitia). Tahun depan, apabila MathWorks memberikan dukungan unit seragam (misal Pixhawk 6C/Cube Orange+) dan lisensi `Embedded Coder`, blok Area Peserta tersebut dapat langsung di-*deploy* ke jalur *Onboard Code-Gen* atau *Companion Computer C++ Codegen*.

---

## 4. Spesifikasi Protokol MAVLink2 & Parameter ArduCopter Terverifikasi

Seluruh pesan yang digunakan pada *Starter Template* mengacu pada **MAVLink Common Message Set (MAVLink 2.0)** dan **ArduCopter 4.5.x**:

### A. Daftar MAVLink Message ID & Command ID Resmi
| Nama Pesan / Command | ID Resmi | Arah | Laju / Fungsi dalam Kompetisi |
| :--- | :---: | :---: | :--- |
| `HEARTBEAT` | **MsgID 0** | Dua arah | 1 Hz — Monitor status *armed*, `custom_mode` ArduCopter, dan *GCS watchdog*. |
| `SYS_STATUS` | **MsgID 1** | Drone $\to$ MATLAB | 2 Hz — Tegangan baterai (`voltage_battery` mV), arus, dan status kesehatan sensor. |
| `LOCAL_POSITION_NED` | **MsgID 32** | Drone $\to$ MATLAB | 20 Hz — Posisi lokal $(x, y, z)$ [m] & kecepatan $(v_x, v_y, v_z)$ [m/s] frame NED terhadap *Home*. |
| `GLOBAL_POSITION_INT` | **MsgID 33** | Drone $\to$ MATLAB | 10 Hz — Latitude, Longitude, `relative_alt` [mm] untuk verifikasi *geofence* & log GPS. |
| `RC_CHANNELS` | **MsgID 65** | Drone $\to$ MATLAB | 10 Hz — Membaca PWM **Channel 5 (`chan5_raw`)** untuk verifikasi saklar *Safety Override* pilot. |
| `COMMAND_LONG` | **MsgID 76** | MATLAB $\to$ Drone | Event — Mengirim perintah Arm/Disarm, Mode, Takeoff, Land, RTL, dan Servo Payload. |
| `COMMAND_ACK` | **MsgID 77** | Drone $\to$ MATLAB | Event — Konfirmasi eksekusi perintah (`MAV_RESULT_ACCEPTED = 0`). |
| `SET_POSITION_TARGET_LOCAL_NED` | **MsgID 84** | MATLAB $\to$ Drone | 10–20 Hz — Mengirim setpoint kecepatan $(v_x, v_y, v_z)$ & `yaw_rate` pada `MAV_FRAME_LOCAL_NED (1)` atau `MAV_FRAME_BODY_OFFSET_NED (9)`. |
| `STATUSTEXT` | **MsgID 253** | Drone $\to$ MATLAB | Event — Menampilkan pesan *PreArm failure* atau *Failsafe* langsung di console MATLAB. |
| `MAV_CMD_NAV_RETURN_TO_LAUNCH` | **CmdID 20** | via MsgID 76 | Memerintahkan wahana kembali ke titik *Home*. |
| `MAV_CMD_NAV_LAND` | **CmdID 21** | via MsgID 76 | Pendaratan vertikal terkendali di posisi saat ini. |
| `MAV_CMD_NAV_TAKEOFF` | **CmdID 22** | via MsgID 76 | Lepas landas otonom ke ketinggian target (param7 = alt [m]). |
| `MAV_CMD_DO_SET_MODE` | **CmdID 176** | via MsgID 76 | Pindah mode ArduCopter (`param1 = 1` custom flag, `param2 = custom_mode`). |
| `MAV_CMD_DO_SET_SERVO` | **CmdID 183** | via MsgID 76 | Menggerakkan servo *payload dropper* (`param1 = 9` untuk AUX1/CH9, `param2 = PWM µs`). |
| `MAV_CMD_COMPONENT_ARM_DISARM` | **CmdID 400** | via MsgID 76 | Arm (`param1 = 1`) / Disarm (`param1 = 0`). |

### B. Kode `custom_mode` ArduCopter & Parameter Wajib
* **ArduCopter `custom_mode`:** `STABILIZE = 0`, `ALT_HOLD = 2`, `AUTO = 3`, `GUIDED = 4`, `LOITER = 5`, `RTL = 6`, `LAND = 9`, `BRAKE = 17`.
* **Parameter Kunci ArduCopter (Wajib Disimpan sebagai `.param` Standar Panitia):**
  * `SERIAL1_PROTOCOL = 2` (MAVLink2 pada `TELEM1` untuk Radio SiK), `SERIAL1_BAUD = 57` (57600 bps).
  * `FLTMODE_CH = 5`, `FLTMODE1 = 0` (STABILIZE), `FLTMODE4 = 5` (LOITER), `FLTMODE6 = 4` (GUIDED).
  * `FENCE_ENABLE = 1`, `FENCE_TYPE = 3` (Alt Max + Circle), `FENCE_ALT_MAX = 10` [m], `FENCE_RADIUS = 25` [m], `FENCE_ACTION = 1` (RTL or Land).
  * `FS_GCS_ENABLE = 1` (Always RTL bila heartbeat MATLAB putus), `FS_GCS_TIMEOUT = 3` [s].
  * `FS_THR_ENABLE = 1` (Always RTL bila sinyal RC hilang), `FS_THR_VALUE = 975`.
  * `BATT_FS_LOW_ACT = 2` (RTL), `BATT_FS_CRT_ACT = 1` (Land).
  * `SERVO9_FUNCTION = 0` (Manual via MAVLink `MAV_CMD_DO_SET_SERVO` untuk mekanisme *dropper* pada port AUX1).
  * `ARMING_CHECK = 1` (Seluruh proteksi *pre-arm* aktif penuh saat Hari 2).
  * `AHRS_EKF_TYPE = 3`, `EK3_ENABLE = 1`.
