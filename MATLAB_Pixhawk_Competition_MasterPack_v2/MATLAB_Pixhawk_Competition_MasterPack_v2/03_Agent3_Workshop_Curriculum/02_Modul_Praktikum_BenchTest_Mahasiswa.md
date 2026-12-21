# [AGENT 3] Modul Praktikum Mahasiswa: Uji Bench-Test Pixhawk × MATLAB (Tanpa Baling-Baling)

> **PERINGATAN KESELAMATAN WAJIB:**  
> Sebelum menyambungkan baterai LiPo di dalam ruangan, **SELURUH 4 BALING-BALING WAJIB DILEPAS** dan disimpan di luar meja kerja. Pelanggaran aturan ini berakibat penghentian praktikum seketika.

---

## Perlengkapan Meja Kerja
1. 1 unit Pixhawk (2.4.8 untuk latihan / 6C / Cube Orange+) + Power Module + GPS/Kompas + Buzzer + Safety Switch.
2. 1 set Radio Telemetri SiK (Air Module terpasang di `TELEM1`, Ground Module di USB laptop) atau kabel USB data berkualitas.
3. 1 set Transmitter & Receiver RC 2.4 GHz (minimal 6 channel, CH5 = saklar 3 posisi).
4. 1 unit Servo *dummy* terpasang pada port **AUX1 (`SERVO9`)** dengan suplai 5V BEC terpisah pada *servo rail*.
5. Laptop terpasang **MATLAB R2025b+**, **Mission Planner / QGC**, dan folder `02_Agent2_SimToReal_StarterTemplate`.

---

## Langkah Kerja Praktikum (Berurutan — Jangan Lompat Tahap)

### Tahap A: Uji Offline & SITL (Pastikan Kode Bersih Sebelum Sentuh Hardware)
1. Buka MATLAB, arahkan *Current Folder* ke `02_Agent2_SimToReal_StarterTemplate`.
2. Jalankan `run_competition_flight('OFFLINE_6DOF')`. Pastikan muncul grafik trajektori mulus tanpa error sintaks dan `Sim Status: PASS`.
3. Jalankan `build_starter_simulink_model` untuk membangkitkan `vtol_competition_starter.slx` sesuai versi MATLAB laptopmu.
4. Jalankan ArduCopter SITL di terminal, lalu uji `run_competition_flight('SITL')`. Pastikan wahana di peta QGC lepas landas ke $2.5	ext{ m}$, melewati `WP1` & `WP2`, memicu *dropper*, dan kembali mendarat di *Home*.

### Tahap B: Verifikasi Hardware di QGC / Mission Planner
1. Lepas semua baling-baling. Sambungkan Pixhawk ke QGC/Mission Planner.
2. Pastikan parameter kunci cocok:
   * `FLTMODE_CH = 5`, `FLTMODE1 = 0 (STABILIZE)`, `FLTMODE4 = 5 (LOITER)`, `FLTMODE6 = 4 (GUIDED)`.
   * `SERVO9_FUNCTION = 0`.
   * `SERIAL1_PROTOCOL = 2`, `SERIAL1_BAUD = 57`.
3. Gerakkan saklar CH5 di remote RC dan pastikan mode di HUD berpindah akurat (`STABILIZE` $\leftrightarrow$ `LOITER` $\leftrightarrow$ `GUIDED`).
4. **Klik DISCONNECT** pada QGC/Mission Planner (atau gunakan MAVProxy *splitter* ke UDP `14550` dan `14551`) agar port COM tidak terkunci.

### Tahap C: Uji Koneksi & Safety Envelope di MATLAB (`MODE = 'HARDWARE'`)
1. Buka `config_competition_params.m` — **hanya ubah** `cfg.hw_connection_type` (`'udp'` jika via MAVProxy, atau `'serial'`) dan `cfg.hw_serial_port` sesuai Device Manager.
2. Jalankan `run_competition_flight('HARDWARE', true)` *(argumen kedua `true` = `BENCH_TEST_ONLY`, mencegah perintah takeoff penuh dan hanya menjalankan protokol verifikasi safety)*.
3. Centang 4 indikator lulus di Command Window MATLAB:
   * `[PASS 1/4] HEARTBEAT & SYS_STATUS diterima stabil (>= 1 Hz), Tegangan Baterai terbaca valid.`
   * `[PASS 2/4] RC CH5 Override Teruji: Saat saklar digeser dari GUIDED ke LOITER, MATLAB langsung menahan perintah gerak dalam < 100 ms.`
   * `[PASS 3/4] Watchdog Teruji: Saat paket dihentikan > 2.5 detik, sistem otomatis masuk state SAFETY_ABORT.`
   * `[PASS 4/4] Aktuator Dropper CH9 Teruji: Servo AUX1 bergerak dari 1100 µs (LOCK) ke 1900 µs (RELEASE) lalu kembali ke 1100 µs.`
4. Simpan log hasil bench-test (`bench_result_<NamaTim>.mat`) untuk diverifikasi oleh mentor.
