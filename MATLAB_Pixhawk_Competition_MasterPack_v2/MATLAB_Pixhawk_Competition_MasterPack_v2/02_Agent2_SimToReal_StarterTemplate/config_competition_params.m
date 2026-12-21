function cfg = config_competition_params()
% CONFIG_COMPETITION_PARAMS  Parameter terkunci standar kompetisi MATLAB x Pixhawk.
%   [AREA TERKUNCI PANITIA] — Dilarang mengubah parameter safety/misi saat lomba.
%   Kompatibel: MATLAB R2025b, R2026a, R2026b.

    %% 1. Versi & Identitas Paket
    cfg.template_version = '1.0.0-R2025b';
    cfg.loop_rate_hz     = 20;                    % Laju kontrol utama (Hz)
    cfg.dt               = 1 / cfg.loop_rate_hz;  % 0.05 detik
    cfg.plot_decimation  = 5;                     % Update grafik 4 Hz (20/5) agar tidak lag
    cfg.max_mission_sec  = 180;                   % Batas durasi misi maksimal (detik)

    %% 2. Koneksi 1:1 (SITL UDP <-> Hardware Pixhawk)
    % Hari 1 (SITL via MAVProxy splitter: 14550 -> QGC, 14551 -> MATLAB)
    cfg.sitl_local_port  = 14551;
    cfg.sitl_remote_ip   = '127.0.0.1';
    cfg.sitl_remote_port = 14551;

    % Hari 2 (Hardware Pixhawk via MAVProxy UDP [direkomendasikan] atau Serial langsung)
    cfg.hw_connection_type = 'udp';               % 'udp' (via MAVProxy) atau 'serial'
    cfg.hw_udp_local_port  = 14551;
    cfg.hw_serial_port     = 'COM5';              % Sesuaikan dengan Device Manager (port MAVLink, BUKAN SLCAN)
    cfg.hw_serial_baud     = 57600;               % 57600 (SiK Radio TELEM1) atau 921600 (direct UART)

    %% 3. Parameter Protokol ArduCopter & MAVLink2
    cfg.ardu_mode_stabilize = uint32(0);
    cfg.ardu_mode_alt_hold  = uint32(2);
    cfg.ardu_mode_guided    = uint32(4);
    cfg.ardu_mode_loiter    = uint32(5);
    cfg.ardu_mode_rtl       = uint32(6);
    cfg.ardu_mode_land      = uint32(9);

    % Bitmask SET_POSITION_TARGET_LOCAL_NED (MsgID 84):
    % 1479 = 0b0000010111000111 -> abaikan pos, accel, yaw; AKTIFKAN vx, vy, vz, yaw_rate
    cfg.type_mask_vel_yawrate = uint16(1479);

    %% 4. Batas Keselamatan Keras (LOCKED SAFETY ENVELOPE)
    cfg.safety.max_vel_xy_mps    = 2.0;    % Batas kecepatan horizontal [m/s]
    cfg.safety.max_vel_z_mps     = 1.0;    % Batas kecepatan vertikal [m/s]
    cfg.safety.max_yaw_rate_rps  = 0.6;    % Batas laju yaw [rad/s]
    cfg.safety.geofence_radius_m = 25.0;   % Radius silinder geofence dari Home [m]
    cfg.safety.min_alt_m         = 0.5;    % Ketinggian aman minimum saat navigasi [m]
    cfg.safety.max_alt_m         = 10.0;   % Ketinggian aman maksimum (FENCE_ALT_MAX) [m]
    cfg.safety.watchdog_timeout_s = 2.5;   % Abort jika heartbeat hilang > 2.5 detik
    cfg.safety.min_batt_volt_v   = 14.6;   % Ambang aman baterai 4S (3.65 V/sel)

    % RC Channel 5 Hard Override (3-position switch: ~1000 STABILIZE, ~1500 LOITER, ~2000 GUIDED)
    cfg.safety.ch5_guided_min_us = 1750;   % Hanya izinkan perintah MATLAB jika CH5 >= 1750 us

    %% 5. Aktuator Payload Dropper (Servo AUX1 = Channel 9)
    cfg.dropper.servo_channel    = 9;      % SERVO9_FUNCTION = 0 di ArduCopter
    cfg.dropper.pwm_lock_us      = 1100;   % Posisi terkunci (tahan beban)
    cfg.dropper.pwm_release_us   = 1900;   % Posisi terbuka (lepas beban)
    cfg.dropper.safe_drop_radius = 2.5;    % Safety gate: dropper hanya boleh buka dekat titik drop [m]

    %% 6. Koordinat Misi Standar dalam Frame NED (North, East, Down) [meter]
    % CATATAN KRITIS NED: z NEGATIF = NAIK KE ATAS! (z = -2.5 artinya ketinggian 2.5 m)
    cfg.mission.home_ned        = [0.0;   0.0;  0.0];
    cfg.mission.takeoff_alt_m   = 2.5;
    cfg.mission.wp1_ned         = [8.0;   0.0; -2.5];   % Waypoint 1: 8 m Utara, tinggi 2.5 m
    cfg.mission.wp2_ned         = [8.0;   8.0; -2.5];   % Waypoint 2: 8 m Utara, 8 m Timur
    cfg.mission.dropzone_ned    = [0.0;   8.0; -2.0];   % Dropzone: 8 m Timur, turun ke tinggi 2.0 m
    cfg.mission.wp_radius_m     = 0.6;                  % Toleransi tercapainya waypoint [m]
    cfg.mission.drop_hover_sec  = 2.0;                  % Durasi hover stabil sebelum lepas beban [s]
    cfg.mission.drop_vel_tol    = 0.20;                 % Kecepatan maks saat melepas beban [m/s]

    %% 7. Parameter Plant Offline (untuk MODE = 'OFFLINE_6DOF')
    cfg.plant.tau_vel_xy        = 0.35;   % Konstanta waktu respon kecepatan horizontal inner-loop [s]
    cfg.plant.tau_vel_z         = 0.30;   % Konstanta waktu respon kecepatan vertikal [s]
    cfg.plant.tau_yaw           = 0.25;   % Konstanta waktu respon yaw rate [s]
    cfg.plant.wind_ned_mps      = [0.0; 0.0; 0.0]; % Set non-zero untuk simulasi uji ketahanan angin
    cfg.plant.pos_noise_std_m   = 0.02;   % Noise GPS/EKF3 nominal [m]
end
