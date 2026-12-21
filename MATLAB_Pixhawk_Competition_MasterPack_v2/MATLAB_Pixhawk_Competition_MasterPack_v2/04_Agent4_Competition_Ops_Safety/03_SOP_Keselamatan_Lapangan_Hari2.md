# [AGENT 4] SOP Keselamatan Lapangan Hari 2 (Demo MathWorks & 15 Finalis)

Keselamatan adalah metrik nomor satu di depan tamu sponsor. Satu insiden keselamatan jauh lebih fatal daripada satu tim gagal menyelesaikan misi.

---

## 1. Zonasi Lapangan Terbang (Wajib Dibatasi Police Line / Kerucut)

* **Zona Merah — Arena Terbang Aktif (Radius minimal 25 m × 25 m + ruang bebas atas 15 m):**
  * **Hanya boleh dimasuki** saat wahana `DISARMED` dan baterai tercabut, oleh maksimal 2 orang (*Loader* panitia & *Pilot Safety*).
  * Saat wahana `ARMED`, **ZERO PERSONEL** di dalam Zona Merah.
* **Zona Kuning — Pit Area & Tenda Pilot Safety (Jarak minimal 8 m di belakang garis takeoff):**
  * Ditempati oleh **Pilot Safety Panitia** (memegang remote RC fisik dengan jari siap di saklar CH5), **1 Operator Laptop Tim** yang sedang giliran, dan **1 Safety Officer**.
  * Disarankan memasang **jaring pengaman (*safety net*)** tinggi 3–4 m di antara Zona Merah dan Zona Kuning/Hijau.
* **Zona Hijau — Tenda Viewing Deck VIP (MathWorks, Juri, Penonton) & Paddock Tim:**
  * Jarak minimal 12–15 m dari titik *takeoff*, berada di belakang posisi Pilot Safety (tidak pernah di bawah jalur lintasan misi).
  * Dilengkapi 2 layar besar/proyektor: **Layar 1 (QGC Live Map + HUD)** dan **Layar 2 (MATLAB Live Telemetry & Grafik Sim-vs-Real)**.

---

## 2. Protokol Pilot Safety Override (Aturan "Two-Person Rule")

1. **Pilot Safety Panitia** memegang kendali otoritas tertinggi di lapangan untuk setiap penerbangan.
2. **Prosedur Launch:**
   * Pilot Safety menyalakan RC, memastikan CH5 di posisi **`LOITER`**.
   * Operator Tim menjalankan skrip MATLAB (`run_competition_flight('HARDWARE')`) — sistem menunggu dalam kondisi `WAIT_PILOT_GUIDED`.
   * Safety Officer meneriakkan **"CLEAR PROP — AREA STERIL!"** dan memastikan seluruh personel keluar Zona Merah.
   * Pilot Safety melakukan *arming* atau memindahkan saklar CH5 ke **`GUIDED`** setelah semua indikator GPS (`sat >= 10`, `HDOP <= 1.5`) & tegangan baterai (`>= 4.10 V/sel`) hijau.
3. **Pemicu Wajib ABORT / OVERRIDE Seketika (Tanpa Diskusi):**
   * Drone menyimpang $>3	ext{ m}$ keluar koridor lintasan atau mendekati batas *geofence*.
   * Terjadi osilasi sikap (roll/pitch) tajam $>25^\circ$ yang tidak mereda dalam 1 detik.
   * Drone menukik cepat ke arah tanah atau mengarah ke Zona Kuning/Hijau.
   * Sinyal telemetri putus $>3$ detik tanpa respons `RTL` otomatis.
   * **Tindakan Pilot Safety:** Seketika flip CH5 ke **`LOITER`** (untuk menghentikan gerak di udara) atau **`STABILIZE`** (bila GPS bermasalah), lalu mendaratkan wahana secara manual. Operator tim **dilarang** menyentuh tombol apapun setelah *override* diumumkan.

---

## 3. Manajemen Baterai LiPo & Pencegahan Kebakaran

* Semua baterai LiPo disimpan dalam **LiPo Fireproof Bag** di tenda teduh (terhindar dari paparan matahari langsung).
* Wajib tersedia minimal **2 unit APAR (CO2 / Dry Chemical) + 1 ember pasir kering** di tenda *charging*.
* **Ambang Terbang:** Baterai hanya boleh terbang bila tegangan awal $\ge 4.12	ext{ V/sel}$ (misal $\ge 16.48	ext{ V}$ untuk 4S). Jika di tengah misi tegangan menyentuh $3.65	ext{ V/sel}$ (*under load*), ArduPilot `BATT_FS_LOW_ACT = 2` otomatis memicu `RTL`.
* Baterai yang habis terbang wajib didinginkan minimal 15 menit sebelum diisi ulang (*charging* maksimal laju `1C`).

---

## 4. Protokol Kejadian Crash / Insiden

1. Pilot Safety segera memicu **`DISARM` / Motor Kill Switch** sesaat setelah benturan.
2. **Tunggu 10 detik** sebelum mendekat untuk memastikan tidak ada asap/api pada baterai LiPo (*thermal runaway*).
3. Safety Officer mendekat memakai sarung tangan tahan panas, segera mencabut konektor XT60 baterai, dan memindahkan baterai mencurigakan ke ember pasir.
4. Sesi terbang dihentikan sementara (`HOLD`), Unit Testbed cadangan (Unit C) diaktifkan agar jadwal tidak macet, sementara Unit yang *crash* dievakuasi ke tenda teknis untuk diunduh log `.bin`-nya.
