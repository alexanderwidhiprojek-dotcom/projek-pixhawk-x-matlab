# MATLAB × Pixhawk Autonomous Drone Competition — Master Engineering Pack (v1.0)

Paket ini adalah cetak biru teknis, operasional, kurikulum workshop, kode *Starter Template* MATLAB/Simulink, rubrik penjurian, dan hasil verifikasi QA untuk kompetisi UAV berbasis **Pixhawk + MATLAB R2025b+** (pengganti platform Parrot) dengan target **15 tim finalis** dalam format **3 Hari 2 Malam** yang dihadiri langsung oleh perwakilan MathWorks/MATLAB pada Hari 2.

---

## Keputusan Konfigurasi Kunci (Baseline Konsisten Seluruh Dokumen)

| Variabel Sistem | Keputusan Standar (AUTO-Locked) | Rasional Rekayasa |
| :--- | :--- | :--- |
| **Versi MATLAB** | **MATLAB R2025b (Update terbaru)** sebagai *baseline* (kompatibel maju ke R2026a/b) | Mendukung penuh `UAV Toolbox` (`mavlinkio`) serta add-on resmi PX4 & ArduPilot; file `.m` dan `.slx` dari R2025b terbuka langsung di R2026a/b. |
| **Arsitektur Wajib Lomba** | **Jalur B — MATLAB/Simulink MAVLink Offboard 1:1 (SITL $\to$ Pixhawk)** | Risiko *crash* & gagal *build* paling rendah untuk 15 tim; kode peserta 100% identik antara Hari 1 & Hari 2; jalan di semua seri Pixhawk; *inner-loop* & RC *override* tetap dijaga ArduCopter. |
| **Jalur Opsional / Bonus** | **Jalur A — Simulink Onboard Code-Gen (PX4/ArduPilot + Embedded Coder)** | Disediakan sebagai *compliance guide* & jalur riset/tahun depan jika lisensi `Embedded Coder` dan board STM32H7 (6C/6X/Cube Orange+) tersedia merata. |
| **Hardware Hari 2** | **Rekomendasi Utama: 2–3 Unit Wahana Standar Panitia (*Shared Testbed*, 2 aktif + 1 cadangan)** berbasis **Pixhawk 6C / Cube Orange+** (ArduCopter 4.5.x). Alternatif BYOD tetap disediakan SOP *Scrutineering*. | Menjamin 15 tim selesai terbang dalam 1 hari tanpa antrean macet akibat masalah solderan, ESC, atau kalibrasi kompas tim. |
| **Misi Standar Lomba** | **Quadcopter VTOL Terukur:** `TAKEOFF (2.5 m)` $\to$ `WP1` $\to$ `WP2` $\to$ `PRECISION HOVER & PAYLOAD DROP (Servo CH9)` $\to$ `RTL / AUTO-LAND` di *Home Pad* dalam batas *Geofence*. | 100% dapat diselesaikan murni dari MATLAB/Simulink + Pixhawk tanpa ketergantungan *Companion Computer*/ComVis; terukur secara kuantitatif (RMSE & Sim-to-Real). |
| **Workshop Mentor** | **4 Sesi Terstruktur (12–16 jam):** Fondasi Pixhawk Non-MATLAB $\to$ Toolchain MATLAB & SITL $\to$ Starter Template & Desain Algoritma $\to$ Bench Test Tanpa Baling-Baling. | Mencegah peserta kaget saat pindah dari simulasi murni ke hardware Pixhawk asli. |
| **Komitmen "Full MATLAB"** | **100% algoritma *outer-loop control*, *trajectory guidance*, *state machine*, dan *payload trigger* ditulis di MATLAB/Simulink.** | QGroundControl/Mission Planner, WSL2/SITL, dan RC fisik secara eksplisit ditetapkan sebagai alat *setup*, kalibrasi, dan *safety override* wajib. |

---

## Peta Isi Paket

1. **`01_Agent1_Research_Feasibility/`** — Audit kelayakan Jalur A vs B, matriks kompatibilitas hardware Pixhawk (2.4.8 hingga Cube Orange+), parameter ArduPilot & MAVLink MsgID standar, serta register *known-issues*.
2. **`02_Agent2_SimToReal_StarterTemplate/`** — Paket kode MATLAB/Simulink siap pakai (Area Terkunci Panitia vs Area Kotak Kosong Peserta), builder model `.slx` R2025b+, simulator 6-DOF offline, dan skrip evaluator *Sim-to-Real*.
3. **`03_Agent3_Workshop_Curriculum/`** — Silabus 4 sesi dari nol, modul praktikum *bench test* mahasiswa, dan *Playbook Troubleshooting Mentor* (18 error lapangan paling umum + solusi cepat).
4. **`04_Agent4_Competition_Ops_Safety/`** — Rundown realistis 3H2M untuk 15 tim, checklist *scrutineering* pra-lomba & *bench-test* Hari 1, SOP keselamatan lapangan Hari 2, serta *Contingency Plan B*.
5. **`05_Agent5_Judging_MathWorks_Strategy/`** — Rubrik penjurian kuantitatif (100 poin), panduan Juri Internal vs Eksternal, *Playbook Showcase* untuk pihak MathWorks, serta workbook Excel penilaian otomatis (`.xlsx`).
6. **`06_Agent6_QA_Audit_Verification/`** — Laporan audit silang Agen 1–5, skrip QA otomatis Python, laporan hasil uji JSON, dan grafik bukti simulasi numerik *Sim-to-Real*.
