# [AGENT 4] Checklist Scrutineering Pra-Lomba & Bench-Test Hari 1

## BAGIAN A — Checklist Scrutineering Pra-Lomba (H-7, Khusus Jika Opsi BYOD / Drone Bawaan Tim)
*(Jika panitia memakai 100% Wahana Testbed Standar Panitia, Bagian A ini diterapkan untuk audit internal 3 unit Testbed Panitia pada H-7).*

| No | Item Verifikasi | Kriteria Lulus (WAJIB) | Bukti | Status |
| :-: | :--- | :--- | :--- | :---: |
| A1 | **Seri Flight Controller** | Minimal STM32F7/H7 (Pixhawk 6C/6C Mini/6X/4/Cube Orange/+). **Bukan 2.4.8.** | Foto jelas board terpasang | [ ] |
| A2 | **Video Hover Manual** | Video *un-cut* minimal 30 detik: *arm* $\to$ *takeoff* `STABILIZE`/`LOITER` $\to$ *hover* tenang di tinggi 2 m $\to$ *land* mulus. | Link video HD (tanpa edit) | [ ] |
| A3 | **Saklar Mode RC CH5** | Terlihat di layar QGC/MP perpindahan `STABILIZE` $\leftrightarrow$ `LOITER` $\leftrightarrow$ `GUIDED` saat saklar CH5 digerakkan. | Screen record + video RC | [ ] |
| A4 | **Failsafe & Geofence** | File `.param` menunjukkan `ARMING_CHECK=1`, `FENCE_ENABLE=1`, `FS_GCS_ENABLE=1`, `FS_THR_ENABLE=1`. | Ekspor file `.param` | [ ] |
| A5 | **Integritas Mekanik** | Rangka tidak retak, kabel rapi terikat *cable tie*, baterai terikat 2 *strap* + *velcro*, antena GPS di tiang $\ge 10	ext{ cm}$. | Foto 4 sisi + berat total | [ ] |
| A6 | **Mekanisme Dropper CH9** | Servo *dropper* memakai daya BEC 5V terpisah dan sukses melepas beban uji (100–200 g) via `SERVO9`. | Video uji buka-tutup | [ ] |

---

## BAGIAN B — Checklist Bench-Test Wajib Hari 1 (TANPA BALING-BALING)

**Nama Tim:** ______________________ | **No. Urut:** ____ | **Hash Kode SHA-256:** `__________________`

| No | Prosedur Pengujian di Meja | Kriteria Lulus Mutlak | Hasil | Paraf Mentor |
| :-: | :--- | :--- | :---: | :---: |
| **B1** | **Integritas Area Terkunci** | Skrip `config_competition_params.m`, `lock_safety_envelope.m`, dan `lock_mavlink_interface.m` **100% identik** (hash cocok dengan file asli panitia; tidak dimodifikasi). | PASS / FAIL | |
| **B2** | **Kesesuaian Kode Hari 1** | File `student_mission_controller.m` cocok dengan hash *Code Freeze* simulasi Hari 1. | PASS / FAIL | |
| **B3** | **Koneksi MAVLink Live** | Saat diubah ke `MODE = 'HARDWARE'`, MATLAB menerima `HEARTBEAT` (1 Hz), `SYS_STATUS`, dan `LOCAL_POSITION_NED` (20 Hz) tanpa error port COM. | PASS / FAIL | |
| **B4** | **Uji RC CH5 Hard Override** | Saat saklar CH5 digeser pilot dari `GUIDED` ke `LOITER`, dalam $<100	ext{ ms}$ MATLAB mencetak `[SAFETY OVERRIDE]` dan menghentikan seluruh pengiriman setpoint kecepatan. | PASS / FAIL | |
| **B5** | **Uji Watchdog Komunikasi** | Saat aliran paket diputus selama $>2.5	ext{ s}$, sistem masuk status `SAFETY_ABORT` dengan bersih tanpa *hang*/freeze di MATLAB. | PASS / FAIL | |
| **B6** | **Uji Limiter & Geofence Software** | Uji *unit-test* suntikan perintah berlebih ($v = 10	ext{ m/s}$, $z = +5	ext{ m}$): `lock_safety_envelope.m` memotong ke batas aman ($v \le 2.0	ext{ m/s}$, $z \le -0.5	ext{ m}$). | PASS / FAIL | |
| **B7** | **Uji Aktuator Dropper CH9** | Saat dipicu lewat `MAV_CMD_DO_SET_SERVO`, servo AUX1 bergerak tegas `1100 µs` $\to$ `1900 µs` $\to$ `1100 µs` tanpa membuat Pixhawk *reboot*. | PASS / FAIL | |
| **B8** | **Performa Loop Real-Time** | Laju eksekusi loop MATLAB stabil $\ge 10	ext{ Hz}$ (bebas *lag* akibat `plot()` berat). | PASS / FAIL | |

**Keputusan Akhir Bench-Test Hari 1:** `[ ] LULUS TERBANG HARI 2`  |  `[ ] PERBAIKAN TERBATAS`  |  `[ ] TIDAK LULUS`
