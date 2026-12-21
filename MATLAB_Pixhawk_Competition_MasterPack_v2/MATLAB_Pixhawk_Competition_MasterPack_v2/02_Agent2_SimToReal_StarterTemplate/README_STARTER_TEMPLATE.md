# [AGENT 2] Starter Template 1:1 Sim-to-Real (MATLAB R2025b+ × Pixhawk)

## Prinsip Inti: Zero Code Rewrite (Hari 1 $\to$ Hari 2)

Seluruh kode dalam folder ini memisahkan secara tegas antara **Area Terkunci Panitia** dan **Area Peserta ("Kotak Kosong")**:

| File | Hak Akses | Fungsi Utama |
| :--- | :---: | :--- |
| `config_competition_params.m` | **TERKUNCI PANITIA** *(kecuali `hw_serial_port`)* | Menyimpan koordinat misi NED, batas kecepatan, geofence, parameter MAVLink, ambang CH5 & servo CH9. |
| `lock_safety_envelope.m` | **TERKUNCI PANITIA** | Memaksa saturasi kecepatan/yaw, *geofence*, *watchdog* komunikasi $>2.5	ext{ s}$, proteksi *dropper*, dan **RC CH5 Hard Override**. |
| `lock_mavlink_interface.m` | **TERKUNCI PANITIA** | Pembungkus MAVLink2 (`UAV Toolbox`) yang identik untuk UDP SITL maupun Serial/UDP Hardware Pixhawk. |
| `run_competition_flight.m` | **TERKUNCI PANITIA** | Titik masuk tunggal (`'OFFLINE_6DOF'`, `'SITL'`, `'HARDWARE'`), loop 20 Hz, *live plot* 4 Hz, dan penyimpan log `.mat`. |
| `student_mission_controller.m` | **AREA PESERTA (EDIT DI SINI)** | Algoritma *Outer-Loop Control* (PD/PID/LQR/MPC), *Trajectory Guidance*, dan *Mission State Machine* peserta. |
| `build_starter_simulink_model.m` | **BUILDER OTOMATIS (.slx)** | Membangkitkan model Simulink `vtol_competition_starter.slx` kompatibel R2025b, R2026a, maupun R2026b tanpa bentrok versi. |
| `offline_plant_6dof_sim.m` | **SIMULATOR OFFLINE** | Model dinamika quadcopter (dengan opsi angin & noise) untuk uji cepat tanpa ArduPilot SITL. |
| `evaluate_sim_to_real.m` | **EVALUATOR JURI & TIM** | Menghitung metrik kuantitatif Hari 1 vs Hari 2 (3D RMSE, Overshoot, Drop Error, Sim-to-Real Score 0–20) + plot 4 panel. |

## Cara Menjalankan Cepat (3 Mode Identik)

```matlab
% 1. Uji cepat offline (hanya butuh MATLAB standar, tanpa SITL/Pixhawk):
run_competition_flight('OFFLINE_6DOF');

% 2. Uji Hari 1 — ArduCopter SITL via UDP (127.0.0.1:14551):
run_competition_flight('SITL');

% 3. Uji Bench-Test Hari 1 — Pixhawk fisik TANPA BALING-BALING:
run_competition_flight('HARDWARE', true);

% 4. Eksekusi Terbang Hari 2 — Pixhawk fisik di lapangan:
run_competition_flight('HARDWARE', false);

% 5. Membangkitkan model Simulink (.slx) sesuai versi MATLAB lokal:
build_starter_simulink_model();

% 6. Evaluasi Skor Sim-to-Real (Simulasi Hari 1 vs Flight Log Hari 2):
evaluate_sim_to_real('log_SITL_latest.mat', 'log_HARDWARE_latest.mat');
```
