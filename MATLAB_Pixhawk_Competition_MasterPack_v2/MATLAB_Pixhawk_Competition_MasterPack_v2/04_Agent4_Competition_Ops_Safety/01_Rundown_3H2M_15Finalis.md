# [AGENT 4] Rundown Operasional 3 Hari 2 Malam (15 Tim Finalis)

**Strategi Anti-Macet untuk 15 Tim:**
1. **Bench-Test Wajib Selesai di Hari 1:** Tidak ada tim yang boleh melakukan *debugging* kabel, COM Port, atau error sintaks di lapangan terbang Hari 2.
2. **Sistem 2 Arena / 2 Testbed Bergantian (*Ping-Pong Queue*):** Gunakan **2 unit Wahana Testbed aktif** (Unit A & Unit B, masing-masing dengan NetID radio terpisah) + **1 unit Cadangan Panas (Unit C)**. Sementara Tim $N$ terbang memakai Unit A, Tim $N+1$ sudah *staging* di tenda koneksi dengan Unit B.
3. **Alokasi Waktu Ketat per Tim di Hari 2:** **18 menit total per tim** (4 menit konek & *pre-flight check* + 8 menit eksekusi misi [maks 2 *attempt*] + 3 menit *disarm* & unduh log + 3 menit transisi). Total 15 tim = **4,5 jam terbang bersih**, memberi ruang cadangan (*buffer*) 1,5 jam untuk cuaca/angin dan sesi demo khusus MathWorks.

---

## HARI 0 (Sore/Malam Kedatangan — Cek-In & Briefing)
| Waktu | Agenda | Penanggung Jawab | Target Luaran |
| :--- | :--- | :--- | :--- |
| 15.00 – 17.30 | Registrasi 15 Finalis, *check-in* penginapan, pembagian ID & nomor urut | Kesekretariatan | 15 tim hadir terverifikasi |
| 19.00 – 20.30 | **Technical Meeting Final:** Penguncian aturan Hari 1–2, batas *geofence*, alur *Ping-Pong Testbed*, aturan keselamatan RC CH5 | Mentor Utama & Safety Officer | Berita acara TM ditandatangani 15 ketua tim |
| 20.30 – 21.30 | Verifikasi awal laptop peserta (cek MATLAB R2025b+, MAVProxy, & *Starter Template* versi resmi) | Tim Asisten Mentor | Tidak ada laptop yang masih belum siap *toolchain* |

---

## HARI 1 (Simulasi Terkunci, Penjurian Hari 1 & Bench-Test Wajib)
| Waktu | Agenda | Penanggung Jawab | Target Luaran |
| :--- | :--- | :--- | :--- |
| 08.00 – 08.30 | Pembukaan & Pengumuman Parameter Misi Final (koordinat WP & zona *drop* diumumkan resmi) | Ketua Panitia & Juri | Seluruh tim menerima file `mission_waypoints_final.mat` yang sama |
| 08.30 – 11.30 | **Sesi Finalisasi Algoritma & Simulasi SITL (3 Jam):** Tim menyesuaikan *tuning* di dalam Kotak Kosong `student_mission_controller.m` dan menjalankan verifikasi SITL | Mentor & Pengawas | Seluruh tim menghasilkan grafik + log simulasi Hari 1 |
| 11.30 – 12.00 | **CODE FREEZE HARI 1:** Seluruh tim mengunggah folder kode terkunci (`.m` + `.slx` + log SITL) ke server lokal panitia (hash SHA-256 dicatat!) | Tim IT & Juri | Kode Hari 1 terkunci 1:1 — **dilarang ubah algoritma untuk Hari 2** |
| 12.00 – 13.00 | ISHOMA | Semua | — |
| 13.00 – 16.30 | **Paralel 2 Jalur:**<br>• **Ruang A (Penjurian Simulasi):** Presentasi singkat 10 menit/tim + cek hasil SITL & kode.<br>• **Ruang B (Bench-Test Wajib Tanpa Baling-Baling):** 3 meja *bench-test* (12 menit/tim) — cek koneksi MAVLink, CH5 *override*, *watchdog*, dan servo CH9. | Juri (Ruang A) & Mentor + Safety Officer (Ruang B) | **15/15 tim mendapatkan stempel "LULUS BENCH-TEST"** |
| 16.30 – 17.30 | **Klinik Perbaikan Terbatas (Khusus Tim Gagal Bench-Test):** Perbaikan hanya diizinkan pada konfigurasi koneksi/bug fatal atas supervisi mentor (penalti minor dicatat bila menyentuh algoritma). | Mentor & Juri | Daftar *Start List* resmi Hari 2 ditetapkan |
| 18.30 – 20.00 | Persiapan Panitia: *Charging* seluruh baterai LiPo (12–16 pack), uji terbang *hover* 3 unit Testbed (A, B, C) di lapangan, cek tenda layar proyektor MathWorks | Tim Teknis & Pilot Safety | 3 unit Testbed 100% *flight-ready* |

---

## HARI 2 (Hardware Deployment Lapangan — Dihadiri Pihak MATLAB/MathWorks)
| Waktu | Agenda | Penanggung Jawab | Target Luaran |
| :--- | :--- | :--- | :--- |
| 06.30 – 07.30 | Setup Lapangan, Zona Steril, Tendangan Angin (*anemometer*), kalibrasi kompas Testbed A/B/C, uji layar *Live Telemetry Dashboard* | Tim Teknis & Safety Officer | Lapangan steril, 3 unit lulus *pre-flight hover test* |
| 07.30 – 08.00 | Penyambutan Perwakilan MathWorks/MATLAB & Juri Eksternal + *Safety Briefing* 5 menit | Ketua Panitia & Mentor | Tamu VIP di tenda *Viewing Deck* dengan layar GCS + MATLAB |
| 08.00 – 08.15 | **DEMO PEMBUKA PANITIA (Baseline Flight):** 1 terbang bersih memakai algoritma *baseline* mentor untuk menunjukkan alur 1:1 SITL $\to$ Pixhawk ke pihak MathWorks | Mentor & Pilot Safety | Ekspektasi visual & keamanan langsung terbangun |
| 08.15 – 10.30 | **Sesi Terbang Batch 1 (Tim 1 – Tim 7):** Sistem *Ping-Pong* Testbed A & B (18 menit/tim) | Pilot Safety, MC Teknis, Juri | 7 tim selesai terbang + log `.bin` & `.mat` terkumpul |
| 10.30 – 10.50 | *Technical Break*, rotasi baterai *charging*, & **Sesi Q&A Singkat bersama Perwakilan MathWorks** sambil menampilkan grafik *Sim-vs-Real* Batch 1 | Mentor & Stakeholder Lead | MathWorks melihat data kuantitatif *real-time* |
| 10.50 – 12.15 | **Sesi Terbang Batch 2 (Tim 8 – Tim 11)** | Pilot Safety & Juri | 11 tim kumulatif selesai |
| 12.15 – 13.15 | ISHOMA & *Re-charging* Baterai (menghindari puncak angin siang) | Semua | — |
| 13.15 – 14.45 | **Sesi Terbang Batch 3 (Tim 12 – Tim 15)** + Slot *Buffer* (30 menit untuk *re-flight* akibat gangguan teknis panitia/cuaca) | Pilot Safety & Juri | 15/15 tim tuntas |
| 14.45 – 15.45 | **Rekapitulasi Skor Sim-to-Real & Sidang Pleno Juri** (menjalankan `evaluate_sim_to_real.m` pada log resmi seluruh 15 tim) | Juri Internal & Eksternal | Peringkat final & penerima penghargaan khusus |
| 15.45 – 16.45 | **Awarding, Penutupan & Sesi Evaluasi Khusus bersama MathWorks** (menyerahkan *Executive Summary Report* + proposal *hardware support* tahun depan) | Ketua Panitia, Mentor, MathWorks | Penutupan resmi & tindak lanjut kerja sama |

---

## HARI 3 (Pagi — Kepulangan)
| Waktu | Agenda | Penanggung Jawab |
| :--- | :--- | :--- |
| 07.00 – 10.00 | Sarapan, *check-out* penginapan, pembagian sertifikat & salinan *flight log* untuk dokumentasi kampus peserta, kepulangan 15 finalis | Kesekretariatan |
