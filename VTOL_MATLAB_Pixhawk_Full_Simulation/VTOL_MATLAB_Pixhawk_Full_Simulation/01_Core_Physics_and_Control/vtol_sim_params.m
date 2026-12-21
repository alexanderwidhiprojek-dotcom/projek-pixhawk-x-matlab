function P = vtol_sim_params()
%VTOL_SIM_PARAMS Parameter fisik, aktuator, kendali (dengan D-LPF inner & outer),
%   model baterai 4S LiPo, dan geometri arena 3D KRTI VTOL.
%   Konvensi Frame: NED (X=Maju/Keluar Lorong, Y=Kanan, Z=Bawah -> Alt = -Z).

    % --- Fisika Wahana (Quad-X VTOL 2.5 kg + 0.5 kg payload) ---
    P.g         = 9.80665;
    P.m0        = 2.50;
    P.m_pay     = 0.50;
    P.J         = diag([0.032, 0.032, 0.058]);
    P.arm_L     = 0.275;
    P.c_drag    = diag([0.18, 0.18, 0.25]);

    % --- Aktuator Motor/ESC ---
    P.k_tau     = 0.016;
    P.f_min     = 0.50;
    P.f_max     = 14.0;
    P.tau_mot   = 0.035;
    P.pwm_min   = 1100.0;
    P.pwm_max   = 1950.0;

    % --- Model Baterai 4S LiPo (16.4V nominal, 5000 mAh) ---
    P.batt_v0     = 16.4;
    P.batt_rint   = 0.032;
    P.batt_cap_Ah = 5.0;
    P.curr_base   = 1.8;
    P.curr_k      = 0.095;

    % --- Laju Eksekusi Loop ---
    P.dt_inner  = 0.004;       % 250 Hz (Inner loop: Attitude + Rate + LPF + Mixer)
    P.dt_outer  = 0.020;       % 50 Hz  (Outer loop: Pos/Vel + Guidance + Visual Servo)

    % --- Outer Loop: Position P + Velocity PID + LPF ---
    P.kp_pos    = [1.15; 1.15; 1.75];
    P.kp_vel    = [2.40; 2.40; 3.80];
    P.ki_vel    = [0.45; 0.45; 1.80];
    P.kd_vel    = [0.08; 0.08; 0.12];
    P.v_max     = [2.60; 2.60; 1.40];
    P.a_max     = [4.50; 4.50; 5.00];
    P.tilt_max  = deg2rad(24);
    P.vel_fc    = 8.0;         % Cutoff LPF kecepatan & suku D outer loop (Hz)

    % --- Inner Loop: Attitude P + Rate PID + Gyro/D-Term LPF ---
    P.kp_att    = [6.50; 6.50; 3.50];
    P.kp_rate   = [0.22; 0.22; 0.30];
    P.ki_rate   = [0.18; 0.18; 0.15];
    P.kd_rate   = [0.007; 0.007; 0.002];
    P.rate_max  = deg2rad([220; 220; 120]);
    P.d_lpf_fc  = 18.0;        % Cutoff LPF orde-1 suku D rate loop (Hz)
    P.gyro_fc   = 30.0;        % Cutoff LPF gyro (Hz)

    % --- Ambang Sensor & EKF ---
    P.lidar_min     = 0.08;
    P.lidar_max     = 12.0;
    P.flow_q_min    = 100;
    P.gps_sats_min  = 10;
    P.gps_hdop_max  = 1.5;
    P.rc_auto_min   = 1700;

    % --- Geometri Arena KRTI VTOL (meter, NED) ---
    P.arena.indoor_x  = [-1.0, 5.0];
    P.arena.indoor_y  = [-3.0, 3.0];
    P.arena.indoor_h  = 3.5;
    P.arena.tunnel_x  = [5.0, 8.0];
    P.arena.tunnel_y  = [-1.2, 1.2];
    P.arena.tunnel_h  = 2.6;
    P.arena.pickup_xy = [2.5; -1.0];
    P.arena.drop_xy   = [14.0; 2.0];
    P.arena.drop_rad  = 0.5;
    P.arena.land_xy   = [11.0; -1.5];
end
