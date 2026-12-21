# Simulasi 3D Drone & Sistem Pixhawk x MATLAB (R2025b+)

Paket ini berisi skrip simulasi 3D quadcopter melewati arena rintangan (dengan 3D APF + tangential swirl) serta file pendukung setup dan koneksi ke Pixhawk ArduCopter mode GUIDED.

## Daftar File
1. simulate_drone_obstacle_course.m  -- Simulasi 3D arena rintangan (Pick-Up, Gawang, 3 Pilar Slalom APF, Lorong Beratap, Dropzone CH9, Return Wall) dengan 3 mode: 'OFFLINE', 'SITL', dan 'HARDWARE'.
2. simulasi_drone_rintangan_3d.png   -- Hasil verifikasi 4-panel (Arena 3D, Tampak Atas XY, Profil Ketinggian, dan Bukti Clearance > 0 m).
3. pixhawk_matlab_guided.param       -- Parameter standar ArduCopter 4.5.x untuk integrasi MATLAB (TELEM1 MAVLink2, FLTMODE_CH=5, FENCE, FS_GCS/THR, SERVO9_FUNCTION=0, EKF3). Muat via Compare Params di Mission Planner/QGC.
4. test_pixhawk_connection.m         -- Skrip uji koneksi dasar Pixhawk <-> MATLAB di meja (tanpa baling-baling): baca HEARTBEAT/LOCAL_POSITION_NED/RC_CHANNELS, uji servo CH9, dan kirim paket velocity aman (type_mask = 1479).
5. run_pixhawk_matlab_system.m       -- Skrip navigasi waypoint dasar 1:1 ('OFFLINE', 'SITL', 'HARDWARE').

## Cara Menjalankan di MATLAB R2025b+
```matlab
% 1. Jalankan simulasi 3D arena rintangan (offline, tanpa SITL/Pixhawk):
res = simulate_drone_obstacle_course();

% 2. Jalankan cepat tanpa animasi 3D (langsung plot analisis 4-panel):
res = simulate_drone_obstacle_course('OFFLINE', false);

% 3. Sambungkan ke ArduCopter SITL (UDP 14551, butuh UAV Toolbox):
res = simulate_drone_obstacle_course('SITL', true);

% 4. Uji koneksi Pixhawk fisik di meja (BALING-BALING WAJIB LEPAS):
test_pixhawk_connection('udp', 14551);       % via MAVProxy
% atau: test_pixhawk_connection('serial', 'COM5');

% 5. Deployment ke Pixhawk fisik via MAVProxy UDP 14551:
res = simulate_drone_obstacle_course('HARDWARE', false);
```
