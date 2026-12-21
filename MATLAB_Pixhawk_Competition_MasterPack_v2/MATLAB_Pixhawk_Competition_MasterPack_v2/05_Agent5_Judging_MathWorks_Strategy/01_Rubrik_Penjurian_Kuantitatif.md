# [AGENT 5] Rubrik Penjurian Kuantitatif Berbobot (Skala 100 Poin)

Sistem penilaian dirancang **objektif, berbasis data log (bukan opini subyektif)**, dan secara khusus menghargai **konsistensi 1:1 antara Simulasi Hari 1 dan Hardware Deployment Hari 2** — metrik yang paling diperhatikan oleh akademisi maupun pihak MathWorks.

---

## Ringkasan Bobot Penilaian Total (100%)

| Pilar Penilaian | Bobot | Sumber Data Utama | Penilai Utama |
| :--- | :---: | :--- | :--- |
| **1. Hari 1 — Desain Algoritma & Performa Simulasi (SITL)** | **30%** | Kode `.m`/`.slx` *Code Freeze*, log SITL, presentasi 10 menit | Juri Eksternal (Akademisi) + Internal |
| **2. Hari 2 — Eksekusi Misi Hardware Deployment (Lapangan)** | **40%** | Log `.bin` ArduPilot + observasi *dropzone* & waktu misi | Juri Eksternal (Praktisi UAV) + Internal |
| **3. Skor Sim-to-Real Consistency (Kesesuaian Hari 1 vs Hari 2)** | **20%** | Output otomatis `evaluate_sim_to_real.m` (Sim vs Real log) | Otomatis Skrip + Verifikasi Juri |
| **4. Kepatuhan Safety, Bench-Test & Kualitas Rekayasa MATLAB** | **10%** | Lembar *Bench-Test* Hari 1 + kepatuhan SOP & *clean code* | Mentor & Safety Officer |
| **TOTAL** | **100%** | | |

---

## Rincian Sub-Kriteria & Formula Kuantitatif

### Pilar 1: Desain Algoritma & Performa Simulasi Hari 1 (30 Poin)
* **1A. Kinerja Trajektori SITL (12 poin):**
  * 3D Tracking RMSE terhadap lintasan acuan: $\le 0.25	ext{ m}$ (12 pt), $0.26	ext{–}0.50	ext{ m}$ (9 pt), $0.51	ext{–}0.80	ext{ m}$ (6 pt), $> 0.80	ext{ m}$ (3 pt).
* **1B. Kestabilan & Kualitas Kontrol (10 poin):**
  * *Altitude overshoot* saat *takeoff* $\le 10\%$ (5 pt), *settling time* di titik *hover* $\le 4.0	ext{ s}$ tanpa osilasi sisa (5 pt).
* **1C. Kualitas Arsitektur MATLAB/Simulink & Kemandirian Logika (8 poin):**
  * 100% algoritma murni MATLAB/Simulink, bebas *hardcode* koordinat statis, dilengkapi *anti-windup*, komentar jelas, serta pemahaman tim saat tanya jawab juri.

### Pilar 2: Eksekusi Misi Hardware Deployment Hari 2 (40 Poin)
* **2A. Autonomous Takeoff & Stabilisasi Awal (8 poin):** Lepas landas otonom mulus ke $2.5	ext{ m} \pm 0.3	ext{ m}$ tanpa *override*.
* **2B. Navigasi Multi-Waypoint (12 poin):** Berhasil melewati `WP1` (6 pt) dan `WP2` (6 pt) dalam radius toleransi $1.0	ext{ m}$ secara berurutan.
* **2C. Presisi Payload Drop via Servo CH9 (12 poin):**
  * Jarak jatuhnya beban dari titik pusat *Dropzone*:
    * $\le 0.5	ext{ m}$ = **12 poin**
    * $0.51	ext{–}1.0	ext{ m}$ = **9 poin**
    * $1.01	ext{–}2.0	ext{ m}$ = **6 poin**
    * $> 2.0	ext{ m}$ (lepas di luar zona) = **3 poin**
    * Gagal melepas beban = **0 poin**
* **2D. Return-to-Launch & Presisi Pendaratan (8 poin):** Kembali dan mendarat otonom di *Home Pad* (radius $\le 1.0	ext{ m}$ = 8 pt; $1.01	ext{–}2.0	ext{ m}$ = 5 pt; mendarat aman di dalam arena = 3 pt).

### Pilar 3: Skor Sim-to-Real Consistency (20 Poin — Dihitung Otomatis!)
Dihitung dari perbandingan sinyal `LOCAL_POSITION_NED` pada log Simulasi Hari 1 ($p_{\text{sim}}(t)$) terhadap log Terbang Nyata Hari 2 ($p_{\text{real}}(t)$) setelah penyelarasan berbasis progres misi ternormalisasi ($\tau \in [0, 1]$ sejak fase `TAKEOFF` hingga `DONE`, sehingga perlambatan ringan akibat angin lapangan tidak memicu error fase semu):

$$E_{\text{S2R}} = \sqrt{\frac{1}{2N}\sum_{k=1}^{N} \left( \min_{j} \| p_{\text{real}}(\tau_k) - p_{\text{sim}}(\tau_j) \|_2^2 + \min_{j} \| p_{\text{sim}}(\tau_k) - p_{\text{real}}(\tau_j) \|_2^2 \right)}$$

$$\text{Skor Sim-to-Real (0–20)} = 20 \times \max\left(0,\; 1 - \frac{E_{\text{S2R}}}{E_{\text{max}}}\right), \quad \text{dengan } E_{\text{max}} = 2.0\text{ m}$$

* Tambahan pemeriksaan kualitatif: urutan transisi *state* (`IDLE -> TAKEOFF -> WP1 -> WP2 -> DROP -> RTL`) di Hari 2 harus 100% cocok dengan Hari 1; apabila urutan *state* menyimpang atau terpaksa *abort* di tengah jalan, skor Pilar 3 dipotong proporsional sesuai persentase misi yang terselesaikan.

### Pilar 4: Safety, Bench-Test & Kepatuhan SOP (10 Poin)
* Lulus *Bench-Test* Hari 1 di percobaan pertama tanpa modifikasi pasca-*Code Freeze* (5 poin).
* Kepatuhan penuh SOP Lapangan Hari 2, *zero* pelanggaran *geofence*, dan eksekusi selesai di *Attempt 1* tanpa *Pilot Safety Override* (5 poin).

### Aturan Penalti & Diskualifikasi Mutlak
* **Penalti -5 poin:** Butuh *Attempt 2* akibat *bug* inisialisasi peserta; atau butuh perbaikan terbatas pasca-*Bench-Test*.
* **Penalti -10 poin:** Memicu *Pilot Safety Override* karena algoritma tidak stabil/keluar koridor.
* **DISKUALIFIKASI MUTLAK:** Memodifikasi file Area Terkunci (`lock_*.m`), menyembunyikan kode kontrol non-MATLAB (Python/C++ diam-diam di luar MAVProxy), atau melanggar aturan lepas baling-baling di ruang *bench-test*.
