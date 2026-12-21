# [FIELD EXECUTION KIT] Template Komunikasi Resmi (Siap Kirim)

---

## TEMPLATE A — Pesan Sinkronisasi Teknis ke PIC MATLAB / MathWorks

**Subjek:** Konfirmasi Arsitektur Teknis MATLAB R2025b × Pixhawk & Agenda Showcase Hari 2

Yth. Tim MathWorks / Perwakilan MATLAB,

Menindaklanjuti penyesuaian platform kompetisi dari Parrot ke ekosistem Pixhawk, kami telah menyelesaikan perancangan standar teknis *end-to-end* untuk 15 tim finalis dengan target **100% kesesuaian 1:1 antara Simulasi Hari 1 dan Hardware Deployment Hari 2**:

1. **Definisi "Full MATLAB":** Seluruh algoritma *outer-loop control*, *trajectory guidance*, *mission state machine*, dan pemicu aktuator *payload* (Servo CH9) ditulis 100% di MATLAB/Simulink R2025b+ (`UAV Toolbox`). Alat non-MATLAB (QGroundControl/Mission Planner, MAVProxy, dan remote RC fisik) digunakan secara ketat hanya untuk kalibrasi sensor dan *Hard Safety Override* (Channel 5).
2. **Arsitektur Fase 1 (Tahun Ini):** Kami menetapkan jalur **MAVLink2 Offboard 1:1 (ArduCopter SITL $\to$ Pixhawk 6C/Cube Orange+)** dengan mekanisme *Code Freeze* SHA-256 pada Hari 1 dan *Bench-Test* wajib tanpa baling-baling. Pendekatan ini menjamin seluruh 15 finalis dapat terbang aman, rapi, dan tepat waktu di Hari 2 tanpa risiko kegagalan *build* di lapangan.
3. **Fasilitas Showcase Hari 2:** Kami menyiapkan tenda *Viewing Deck* dengan tampilan *Dual-Screen* (Layar Kiri: QGC *Live Map* + *Geofence*; Layar Kanan: **MATLAB Live Sim-to-Real Overlay** yang menumpuk lintasan simulasi Hari 1 terhadap posisi aktual Pixhawk di udara secara *real-time*).

Kami sangat menantikan kehadiran Bapak/Ibu pada Hari 2 serta sesi evaluasi penutupan untuk membahas potensi kolaborasi dukungan *hardware* (unit Pixhawk seragam & *Embedded Coder* untuk jalur *Onboard Code-Gen*) pada penyelenggaraan tahun depan.

Hormat kami,  
**[Nama Mentor Utama]**  
Lead Technical Mentor — Panitia Kompetisi UAV MATLAB × Pixhawk

---

## TEMPLATE B — Surat / Pesan Undangan Juri Eksternal (Akademisi & Praktisi UAV)

**Subjek:** Undangan Menjadi Dewan Juri Eksternal — Final Kompetisi Autonomous Drone MATLAB × Pixhawk

Yth. Bapak/Ibu **[Nama & Gelar Akademisi / Praktisi UAV]**,

Kami dari panitia penyelenggara kompetisi UAV otonom berbasis **MATLAB/Simulink & Pixhawk** bermaksud mengundang Bapak/Ibu untuk bergabung sebagai **Juri Eksternal** pada babak Final (15 Tim Finalis) yang akan diselenggarakan selama 2 hari inti:
* **Hari 1 (Penjurian Simulasi & Arsitektur Algoritma):** Evaluasi desain kontroler MATLAB/Simulink, hasil SITL, dan sesi tanya jawab teknis (10 menit/tim).
* **Hari 2 (Evaluasi Hardware Deployment Lapangan):** Observasi terbang otonom 15 finalis di lapangan serta sidang pleno rekapitulasi skor berbasis data *flight log* (termasuk metrik objektif *Sim-to-Real Consistency*).

Seluruh rubrik kuantitatif (skala 100 poin) dan skrip evaluasi log otomatis telah kami siapkan agar proses penjurian berjalan transparan dan objektif. Mohon konfirmasi kesediaan Bapak/Ibu agar kami dapat segera mengirimkan *Handbook Juri* beserta jadwal rincinya.

Terima kasih atas perhatian dan dukungan Bapak/Ibu.

Hormat kami,  
**[Nama Ketua Panitia / Mentor Utama]**

---

## TEMPLATE C — Pengumuman Resmi & Checklist Pra-Workshop ke 15 Tim Finalis

**Pengumuman Teknis Resmi — Standar Platform Pixhawk × MATLAB R2025b+**

Halo seluruh Tim Finalis! Berikut 5 aturan wajib yang harus disiapkan sebelum mengikuti Workshop Teknis:

1. **Software Wajib:** Instal **MATLAB R2025b (Update terbaru)** atau lebih baru (R2026a/b) dengan toolbox aktif: `MATLAB`, `Simulink`, dan `UAV Toolbox`. *(Catatan: Tim yang memakai R2026 wajib menukar kode melalui file `.m` atau mengekspor `.slx` via `Simulink.exportToVersion(..., 'R2025b')`)*.
2. **Aturan "Full MATLAB":** Seluruh algoritma misi & kendali wajib ditulis di dalam **Area Peserta (`student_mission_controller.m`)** pada *Starter Template* resmi panitia. Memodifikasi file Area Terkunci (`lock_*.m`) akan terdeteksi otomatis oleh auditor hash SHA-256 dan berakibat **diskualifikasi**.
3. **Standar Hardware:** Pixhawk 2.4.8 **hanya diizinkan untuk latihan meja/bench-test** dan **tidak diperbolehkan untuk terbang Final Hari 2** (minimal generasi STM32F7/H7: Pixhawk 6C, 6X, 4, atau Cube Orange/Orange+).
4. **Wajib Lulus Sesi 1 Workshop:** Sebelum menyentuh MATLAB, seluruh tim wajib menguasai kalibrasi sensor, saklar *safety override* RC CH5, dan aturan lepas baling-baling di ruang praktik.
5. **Code Freeze 1:1:** Algoritma yang lolos simulasi Hari 1 akan dikunci *hash*-nya dan **wajib identik** saat diterbangkan di Hari 2 di hadapan dewan juri dan perwakilan MathWorks.

Silakan unduh *Starter Template* resmi dan jalankan `run_competition_flight('OFFLINE_6DOF')` sebagai tes kesiapan laptop sebelum hari workshop.
