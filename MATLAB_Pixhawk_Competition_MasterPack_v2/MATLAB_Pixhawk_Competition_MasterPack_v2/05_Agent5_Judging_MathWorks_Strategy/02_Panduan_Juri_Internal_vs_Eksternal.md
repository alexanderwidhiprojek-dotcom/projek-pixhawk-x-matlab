# [AGENT 5] Panduan Rekrutmen & Pembagian Peran Juri (Internal vs Eksternal)

Untuk menjaga kredibilitas kompetisi di mata peserta maupun pihak MathWorks, komposisi dewan juri **tidak boleh seluruhnya berasal dari internal kampus/panitia**. Komposisi ideal adalah **5 Juri (3 Eksternal + 2 Internal)**.

---

## 1. Komposisi & Profil Rekrutmen Ideal

| Slot Juri | Asal | Profil Ideal | Fokus Penilaian Utama |
| :--- | :--- | :--- | :--- |
| **Juri 1 (Ketua Dewan Juri)** | **Eksternal — Akademisi Kendali / Robotika** | Dosen Teknik Elektro / Teknik Dirgantara / Teknik Komputer dari kampus lain dengan riset *Control Systems* atau *UAV Guidance*. | Validitas matematis kontroler MATLAB, stabilitas sistem, *anti-windup*, dan kualitas analisis *Sim-to-Real*. |
| **Juri 2** | **Eksternal — Praktisi Industri UAV** | *Flight Control Engineer* / *Systems Engineer* dari perusahaan drone nasional (pemetaan/pertanian/pertahanan) atau alumni juara nasional KRTI. | Kelayakan *hardware deployment*, keamanan misi, ketahanan terhadap angin lapangan, dan realisme arsitektur Pixhawk. |
| **Juri 3** | **Eksternal — Akademisi / Komunitas MATLAB-UAV** | Peneliti/praktisi yang terbiasa dengan *Model-Based Design*, Simulink, atau juri nasional kontes robotika (KRTI/KRI). | Kepatuhan aturan "Full MATLAB", kerapian struktur model/kode, dan orisinalitas solusi tim. |
| **Juri 4** | **Internal — Dosen Pembina / Perwakilan Jurusan** | Dosen pembina keilmuan kendali/embedded di kampus penyelenggara. | Konsistensi penilaian lintas tim, moderasi waktu sidang pleno, dan administrasi nilai. |
| **Juri 5 (Non-Voting / Teknis Lapangan)** | **Internal — Mentor Teknis / Safety Officer** | Mentor utama yang memahami *Starter Template* & Pilot Safety. | Menyediakan bukti objektif *hash Code Freeze*, hasil *Bench-Test*, catatan *override*, dan eksekusi skrip `evaluate_sim_to_real.m` (tidak memihak tim internal). |

---

## 2. Protokol Anti-Konflik Kepentingan (*Conflict of Interest*)
* Apabila terdapat tim finalis yang berasal dari kampus penyelenggara, **Juri Internal dilarang memberi bobot subjektif yang menentukan** pada tim tersebut—nilai presentasi tim tuan rumah sepenuhnya dikunci oleh rata-rata **3 Juri Eksternal**.
* Seluruh perhitungan skor **Pilar 3 (Sim-to-Real Consistency)** dijalankan secara transparan oleh skrip `evaluate_sim_to_real.m` di depan dewan juri menggunakan log `.bin` asli Pixhawk dan log SITL Hari 1.
* Lembar penilaian diinput langsung ke workbook **`04_Competition_Scorecard_and_Scrutineering.xlsx`** agar peringkat terbentuk otomatis tanpa rekap manual rawan salah hitung.
