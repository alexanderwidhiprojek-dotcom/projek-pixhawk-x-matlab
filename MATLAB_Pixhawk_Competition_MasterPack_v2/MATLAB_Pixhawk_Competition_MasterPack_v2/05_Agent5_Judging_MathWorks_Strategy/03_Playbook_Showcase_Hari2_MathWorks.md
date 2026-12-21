# [AGENT 5] Playbook Showcase Hari 2 — Strategi Meyakinkan Pihak MathWorks

**Tujuan Strategis Hari 2:** Perwakilan MATLAB/MathWorks datang menonton untuk mengevaluasi satu pertanyaan utama: **"Apakah tim penyelenggara ini cukup matang secara teknis, aman secara operasional, dan layak mendapatkan dukungan *hardware* (sponsor board/drone/lisensi) untuk tahun depan?"**

---

## 1. Apa yang Harus Tampil di Layar Tenda VIP (Dual-Screen Setup)

Jangan biarkan tamu MathWorks hanya melihat drone terbang kecil di kejauhan tanpa tahu bahwa **MATLAB-lah yang sedang mengendalikannya secara *real-time***. Siapkan **2 layar/TV besar (minimal 55 inch) atau 2 proyektor** tepat di tenda VIP:

* **Layar Kiri — Operational Awareness (QGroundControl via MAVProxy Port 14550):**
  * Menampilkan peta satelit lapangan, batas *Geofence* merah, jejak lintasan *real-time* wahana, status mode **`GUIDED`**, jumlah satelit GPS, dan tegangan baterai.
* **Layar Kanan — MATLAB Live Telemetry & Sim-to-Real Proof (MATLAB R2025b via Port 14551):**
  * Menampilkan *live plot* 2 panel yang langsung di-update dari MATLAB:
    1. **Panel Atas:** Garis putus-putus **Lintasan Simulasi Hari 1 (SITL)** ditumpuk langsung dengan titik bergerak **Posisi Nyata Hari 2 (Pixhawk)** — tamu MathWorks langsung melihat bukti visual **1:1 Sim-to-Real** di udara!
    2. **Panel Bawah:** *State Machine* aktif (`TAKEOFF -> WP1 -> WP2 -> HOVER_DROP -> RTL`), perintah kecepatan $(v_x, v_y, v_z)$ yang sedang dihitung algoritma MATLAB, dan indikator status `RC SAFETY OVERRIDE: READY`.

---

## 2. Tiga Narasi Kunci yang Wajib Disampaikan ke Perwakilan MathWorks

1. **Disiplin *Model-Based Workflow* (Bukan Sekadar "Terbang Pakai Remote"):**
   * Tunjukkan bukti *hash SHA-256 Code Freeze*: kode MATLAB yang hari ini mengendalikan Pixhawk di udara adalah **100% kode identik** dengan yang lolos simulasi kemarin tanpa ditulis ulang.
2. **Skalabilitas & Manajemen Risiko Kelas Industri:**
   * Jelaskan alasan strategis penggunaan *Starter Template* (Area Terkunci *Safety Envelope* vs Kotak Kosong Peserta), sistem *Bench-Test* Hari 1 tanpa baling-baling, dan *Hard Safety Override* CH5. Ini membuktikan bahwa jika tahun depan MathWorks menyumbangkan/mensponsori hardware mahal (misal Pixhawk 6C/6X/Cube), **hardware mereka berada di tangan penyelenggara yang aman dan profesional**.
3. **Roadmap Tahun Depan (Upgrade Path yang Jelas):**
   * Sajikan satu halaman *One-Pager Roadmap*:
     * **Tahun Ini (Fase 1 — Terbukti Hari Ini):** 15 tim sukses *Full MATLAB MAVLink Offboard (1:1 SITL $\to$ Pixhawk)* dengan metrik *Sim-to-Real* terukur dan *zero safety incident*.
     * **Tahun Depan (Fase 2 — Dengan Dukungan Hardware MathWorks):** Upgrade ke **Simulink *Onboard Code Generation* (`Embedded Coder` + PX4/ArduPilot Support Package)** menggunakan unit seragam **Pixhawk 6C / Cube Orange+** (dan opsi ekspansi ke *Companion Computer C++ Codegen* untuk misi *Computer Vision* KRTI VTOL).

---

## 3. Paket Laporan Pascakegiatan (Serahkan Sebelum Perwakilan Pulang / Maks H+3)
Siapkan ringkasan 1 halaman berisi 5 angka nyata dari Hari 2:
1. Jumlah total finalis yang sukses *deploy* dan terbang dari MATLAB (target: **15/15 tim**).
2. Rata-rata & rekor terbaik **Skor Sim-to-Real Consistency** (3D RMSE simulasi vs terbang nyata).
3. Jumlah insiden keselamatan (**Target: 0 cedera, 0 kerusakan properti**).
4. Daftar kampus peserta & total mahasiswa yang terlatih di workshop MATLAB R2025b+ (`UAV Toolbox`).
5. Rincian kebutuhan dukungan *hardware* spesifik tahun depan (misal 5–6 unit *kit* Pixhawk 6C/Cube + lisensi `Embedded Coder` kompetisi).
