function [cmd, state_out] = student_mission_controller(telem, cfg, state_in, dt)
% STUDENT_MISSION_CONTROLLER  === AREA PESERTA ("KOTAK KOSONG") ===
%   Seluruh algoritma kendali outer-loop (PID/LQR/MPC), trajectory guidance,
%   dan Mission State Machine peserta WAJIB ditulis di dalam fungsi ini.
%
%   ATURAN KERAS:
%     1. Kode ini akan dijalankan IDENTIK 1:1 pada Hari 1 (SITL) dan Hari 2 (Hardware).
%     2. Dilarang membuka koneksi serial/UDP langsung dari fungsi ini.
%     3. Keluaran fungsi ini selalu disaring oleh lock_safety_envelope.m.
%
%   State Misi Standar:
%     1 = TAKEOFF     (naik ke ketinggian jelajah -2.5 m NED)
%     2 = NAV_WP1     (terbang ke Waypoint 1)
%     3 = NAV_WP2     (terbang ke Waypoint 2)
%     4 = HOVER_DROP  (stabilisasi di atas Dropzone lalu lepas beban servo CH9)
%     5 = RTL_HOME    (kembali ke titik Home pada ketinggian jelajah)
%     6 = AUTO_LAND   (turun vertikal presisi ke Home Pad)
%     7 = DONE        (misi selesai)

    %% Inisialisasi state internal pada iterasi pertama
    if isempty(state_in)
        state_out.phase         = 1;            % Mulai dari TAKEOFF
        state_out.phase_name    = 'TAKEOFF';
        state_out.int_err       = [0; 0; 0];    % Integral error untuk anti-windup
        state_out.hover_timer_s = 0.0;          % Timer stabilisasi dropzone
        state_out.drop_done     = false;
        state_out.target_ned    = [0; 0; -cfg.mission.takeoff_alt_m];
    else
        state_out = state_in;
    end

    %% Parameter Kontroler Outer-Loop PD+I Peserta (Silakan di-tuning!)
    Kp_xy   = 0.75;   % Gain proporsional horizontal [1/s]
    Ki_xy   = 0.22;   % Gain integral horizontal (melawan angin samping)
    Kd_xy   = 0.22;   % Redaman kecepatan horizontal
    Kp_z    = 0.90;   % Gain proporsional vertikal [1/s]
    Ki_z    = 0.05;
    Kd_z    = 0.20;
    I_limit = 0.85;   % Anti-windup clamping [m/s]

    pos = telem.pos_ned(:);
    vel = telem.vel_ned(:);

    cmd.vx           = 0.0;
    cmd.vy           = 0.0;
    cmd.vz           = 0.0;
    cmd.yaw_rate     = 0.0;
    cmd.drop_trigger = false;
    cmd.request_land = false;

    %% MISSION STATE MACHINE
    switch state_out.phase
        case 1  % TAKEOFF
            state_out.phase_name = 'TAKEOFF';
            target = [cfg.mission.home_ned(1); cfg.mission.home_ned(2); -cfg.mission.takeoff_alt_m];
            if abs(pos(3) - target(3)) < 0.25 && abs(vel(3)) < 0.25
                state_out.phase   = 2;
                state_out.int_err = [0; 0; 0]; % Reset integral saat pindah state
            end

        case 2  % NAV_WP1
            state_out.phase_name = 'NAV_WP1';
            target = cfg.mission.wp1_ned(:);
            if norm(pos - target) < cfg.mission.wp_radius_m
                state_out.phase   = 3;
                state_out.int_err = [0; 0; 0];
            end

        case 3  % NAV_WP2
            state_out.phase_name = 'NAV_WP2';
            target = cfg.mission.wp2_ned(:);
            if norm(pos - target) < cfg.mission.wp_radius_m
                state_out.phase         = 4;
                state_out.int_err       = [0; 0; 0];
                state_out.hover_timer_s = 0.0;
            end

        case 4  % HOVER_DROP
            state_out.phase_name = 'HOVER_DROP';
            target = cfg.mission.dropzone_ned(:);
            err_xy = hypot(pos(1) - target(1), pos(2) - target(2));
            err_z  = abs(pos(3) - target(3));
            spd_xy = hypot(vel(1), vel(2));

            if (err_xy < 0.35) && (err_z < 0.25) && (spd_xy < cfg.mission.drop_vel_tol)
                state_out.hover_timer_s = state_out.hover_timer_s + dt;
            else
                state_out.hover_timer_s = max(0.0, state_out.hover_timer_s - 0.5 * dt);
            end

            if state_out.hover_timer_s >= cfg.mission.drop_hover_sec
                cmd.drop_trigger    = true;
                state_out.drop_done = true;
                state_out.phase     = 5;
                state_out.int_err   = [0; 0; 0];
            end

        case 5  % RTL_HOME
            state_out.phase_name = 'RTL_HOME';
            target = [cfg.mission.home_ned(1); cfg.mission.home_ned(2); -cfg.mission.takeoff_alt_m];
            if hypot(pos(1) - target(1), pos(2) - target(2)) < cfg.mission.wp_radius_m
                state_out.phase   = 6;
                state_out.int_err = [0; 0; 0];
            end

        case 6  % AUTO_LAND
            state_out.phase_name = 'AUTO_LAND';
            target = [cfg.mission.home_ned(1); cfg.mission.home_ned(2); 0.0];
            cmd.request_land = true;
            if (-pos(3)) <= 0.15
                state_out.phase = 7;
            end

        otherwise % DONE (7)
            state_out.phase_name = 'DONE';
            target = [cfg.mission.home_ned(1); cfg.mission.home_ned(2); 0.0];
            cmd.request_land = true;
            state_out.target_ned = target;
            return;
    end

    state_out.target_ned = target;

    %% OUTER-LOOP POSITION-TO-VELOCITY PID + ANTI-WINDUP
    err = target - pos;
    state_out.int_err = state_out.int_err + err * dt;

    % Anti-windup clamping
    state_out.int_err(1) = max(min(state_out.int_err(1), I_limit / max(Ki_xy, 1e-6)), -I_limit / max(Ki_xy, 1e-6));
    state_out.int_err(2) = max(min(state_out.int_err(2), I_limit / max(Ki_xy, 1e-6)), -I_limit / max(Ki_xy, 1e-6));
    state_out.int_err(3) = max(min(state_out.int_err(3), I_limit / max(Ki_z,  1e-6)), -I_limit / max(Ki_z,  1e-6));

    cmd.vx = Kp_xy * err(1) + Ki_xy * state_out.int_err(1) - Kd_xy * vel(1);
    cmd.vy = Kp_xy * err(2) + Ki_xy * state_out.int_err(2) - Kd_xy * vel(2);
    cmd.vz = Kp_z  * err(3) + Ki_z  * state_out.int_err(3) - Kd_z  * vel(3);

    % Turun terkendali saat AUTO_LAND
    if state_out.phase == 6
        cmd.vz = 0.45; % NED positif = turun 0.45 m/s
    end
end
