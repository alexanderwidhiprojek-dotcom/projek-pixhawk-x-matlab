function results = simulate_drone_obstacle_course(mode_str, animate_3d)
% SIMULATE_DRONE_OBSTACLE_COURSE  Simulasi 3D Drone Quadcopter Melewati Arena Rintangan.
%   Kompatibel: MATLAB R2025b+ (kompatibel maju ke R2026a/b).
%   Arsitektur 1:1 dengan Pixhawk ArduCopter GUIDED (Frame NED: Z negatif = NAIK).
%
%   Cara Menjalankan:
%     simulate_drone_obstacle_course()                   % Default: OFFLINE + Animasi 3D
%     simulate_drone_obstacle_course('OFFLINE', false)   % Cepat tanpa animasi
%     simulate_drone_obstacle_course('SITL', true)       % Konek ArduCopter SITL (UDP 14551)
%     simulate_drone_obstacle_course('HARDWARE', false)  % Konek Pixhawk via MAVProxy UDP 14551
%
%   Rintangan yang Dibangun (Arena 28m x 18m x 6m):
%     1. Zona Pick-Up (N=4, E=0, Alt=0.8m) -> hover 1.5s (Gripper CH9 LOCK)
%     2. Gawang Vertikal / Gate (N=8.5, bukaan E=[-1.2, 1.2], Alt=[1.2, 3.2])
%     3. Hutan 3 Pilar Slalom (Pilar 1-3 di N=12.5..17.6) -> dihindari OTOMATIS oleh 3D APF!
%     4. Lorong / Tunnel Beratap (N=21.5, E=3.5..9.5, lebar 2.6m, atap Alt=3.0m)
%     5. Zona Drop Payload (N=21.5, E=13.5, Alt=2.0m) -> hover 2.0s (Servo CH9 RELEASE)
%     6. Dinding Penghalang Pulang / Return Wall (N=11.0, E=4.5..12.5, tinggi 2.8m)
%        -> drone naik ke Alt=4.2m lalu pulang dan AUTO_LAND di Home (0,0,0).

    if nargin < 1 || isempty(mode_str),   mode_str   = 'OFFLINE'; end
    if nargin < 2 || isempty(animate_3d), animate_3d = true;      end
    mode_str = upper(char(mode_str));

    %% 1. Definisi Arena Rintangan & Parameter Fisik
    drone_radius = 0.30;   % Radius bodi + baling-baling [m]
    dt           = 0.05;   % 20 Hz loop (identik rate MAVLink Pixhawk)
    max_steps    = round(120.0 / dt);

    % Pilar Silinder: [N_center, E_center, radius, height_m]
    cylinders = [ ...
        12.5,  0.30, 0.55, 4.5;   % Pilar 1 (menghalangi jalur lurus)
        15.2, -1.35, 0.55, 4.5;   % Pilar 2
        17.6,  1.05, 0.55, 4.5];  % Pilar 3

    % Rintangan Kotak (AABB): [N_min, N_max, E_min, E_max, Alt_min, Alt_max]
    boxes = [ ...
         8.3,  8.7, -1.7, -1.2, 0.0, 3.6;  % Gate Tiang Kiri
         8.3,  8.7,  1.2,  1.7, 0.0, 3.6;  % Gate Tiang Kanan
         8.3,  8.7, -1.7,  1.7, 3.2, 3.6;  % Gate Palang Atas
         8.3,  8.7, -1.7,  1.7, 0.0, 1.2;  % Gate Palang Bawah
        22.8, 23.2,  3.5,  9.5, 0.0, 3.3;  % Dinding Utara Lorong
        19.8, 20.2,  3.5,  9.5, 0.0, 3.3;  % Dinding Selatan Lorong
        19.8, 23.2,  3.5,  9.5, 3.0, 3.3;  % Atap Lorong (tinggi bukaan 3.0 m)
        10.7, 11.3,  4.5, 12.5, 0.0, 2.8]; % Dinding Penghalang Pulang

    % Fase Misi (Target dalam Frame NED: [N, E, D], dimana Alt = -D)
    % Kolom: {NamaFase, [N; E; D], tol_m, hold_sec, cruise_vxy}
    phases = { ...
        'TAKEOFF',       [ 0.0;  0.0; -2.0], 0.35, 0.0, 2.00; ...
        'PICKUP_DESC',   [ 4.0;  0.0; -0.8], 0.30, 1.5, 2.00; ...
        'PICKUP_CLIMB',  [ 4.0;  0.0; -2.2], 0.35, 0.0, 2.00; ...
        'GATE_ENTRY',    [ 6.5;  0.0; -2.2], 0.45, 0.0, 2.00; ...
        'GATE_EXIT',     [10.3;  0.0; -2.2], 0.50, 0.0, 1.45; ...
        'SLALOM_EXIT',   [21.5;  0.0; -2.1], 0.60, 0.0, 1.45; ... % 1 WP -> 3 pilar dihindari APF!
        'TUNNEL_ENTRY',  [21.5;  2.5; -1.7], 0.45, 0.0, 2.00; ...
        'TUNNEL_EXIT',   [21.5; 10.6; -1.7], 0.55, 0.0, 1.45; ...
        'DROPZONE',      [21.5; 13.5; -2.0], 0.30, 2.0, 2.00; ...
        'RETURN_CLIMB',  [21.5; 13.5; -4.2], 0.40, 0.0, 2.00; ...
        'RETURN_HOME',   [ 0.0;  0.0; -4.2], 0.50, 0.0, 2.00; ...
        'AUTO_LAND',     [ 0.0;  0.0;  0.0], 0.15, 0.0, 2.00};

    %% 2. Koneksi Opsional ke ArduCopter SITL / Pixhawk Hardware (UAV Toolbox)
    use_mav = ~strcmp(mode_str, 'OFFLINE');
    if use_mav
        dialect = mavlinkdialect('common.xml');
        client  = mavlinkio(dialect, 'SystemID', 255, 'ComponentID', 190, ...
                            'AutopilotType', 'MAV_AUTOPILOT_INVALID');
        connect(client, 'UDP', 'LocalPort', 14551);
        cleanupObj = onCleanup(@() disconnect(client)); %#ok<NASGU>
        subHB  = mavlinksub(client, 'HEARTBEAT',          'BufferSize', 5);
        subPos = mavlinksub(client, 'LOCAL_POSITION_NED', 'BufferSize', 10);
        subRC  = mavlinksub(client, 'RC_CHANNELS',        'BufferSize', 5);
        fprintf('[MAVLINK] Mode %s aktif pada UDP 14551.\n', mode_str);
    else
        fprintf('[OFFLINE] Menjalankan simulasi 3D arena rintangan penuh di MATLAB...\n');
    end

    %% 3. Setup Visualisasi 3D Arena (Jika animate_3d = true)
    if animate_3d
        fig3d = figure('Name', 'Simulasi 3D Drone x Arena Rintangan (MATLAB)', ...
                       'Color', 'w', 'Position', [80 80 1050 680]);
        ax3 = axes('Parent', fig3d);
        hold(ax3, 'on'); grid(ax3, 'on'); view(ax3, -42, 26);
        draw_3d_arena(ax3, cylinders, boxes);
        hTrail = plot3(ax3, NaN, NaN, NaN, 'b-', 'LineWidth', 2.2, 'DisplayName', 'Lintasan Drone');
        hDrone = plot3(ax3, 0, 0, 0, 'ro', 'MarkerSize', 9, 'MarkerFaceColor', 'r', 'DisplayName', 'Quadcopter');
        hArm1  = plot3(ax3, [0 0], [0 0], [0 0], 'k-', 'LineWidth', 2.2, 'HandleVisibility', 'off');
        hArm2  = plot3(ax3, [0 0], [0 0], [0 0], 'k-', 'LineWidth', 2.2, 'HandleVisibility', 'off');
        hTitle = title(ax3, 'Memulai Simulasi...');
        xlabel(ax3, 'East [m]'); ylabel(ax3, 'North [m]'); zlabel(ax3, 'Altitude [m]');
        xlim(ax3, [-4 16]); ylim(ax3, [-2 25]); zlim(ax3, [0 5.5]);
        legend(ax3, 'Location', 'northeast');
    end

    %% 4. Parameter Kontroler Outer-Loop PID + Anti-Windup + Plant
    Kp_xy = 0.85; Ki_xy = 0.18; Kd_xy = 0.25;
    Kp_z  = 1.05; Ki_z  = 0.08; Kd_z  = 0.22;
    I_lim = 0.60;

    % Gangguan angin offline (ubah ke [0.35; -0.30; 0] untuk uji ketahanan angin!)
    wind_ned  = [0.0; 0.0; 0.0];
    tau_xy    = 0.35;
    tau_z     = 0.30;
    noise_std = 0.015;

    pos = [0; 0; 0];
    vel = [0; 0; 0];
    int_err     = [0; 0; 0];
    phase_idx   = 1;
    hover_timer = 0.0;
    mode_id     = 4;
    ch5_us      = 2000;

    t_log   = zeros(1, max_steps);
    pos_log = zeros(3, max_steps);
    vel_log = zeros(3, max_steps);
    cmd_log = zeros(3, max_steps);
    clr_log = zeros(1, max_steps);
    min_clr = 999.0;
    n_steps = 0;

    rng(42);
    t0 = tic;

    %% 5. LOOP SIMULASI & KENDALI UTAMA (20 Hz)
    for k = 1:max_steps
        if use_mav
            t_now = toc(t0);
            mHB = latestmsgs(subHB, 1);
            if ~isempty(mHB), mode_id = double(mHB.Payload.custom_mode); end
            mRC = latestmsgs(subRC, 1);
            if ~isempty(mRC), ch5_us = double(mRC.Payload.chan5_raw); end
            mPos = latestmsgs(subPos, 1);
            if ~isempty(mPos)
                pos = [double(mPos.Payload.x); double(mPos.Payload.y); double(mPos.Payload.z)];
                vel = [double(mPos.Payload.vx); double(mPos.Payload.vy); double(mPos.Payload.vz)];
            end
            meas_pos = pos;
        else
            t_now = (k - 1) * dt;
            meas_pos = pos + noise_std * randn(3, 1);
            meas_pos(3) = min(meas_pos(3), 0.0);
        end

        p_name   = phases{phase_idx, 1};
        tgt      = phases{phase_idx, 2};
        tol      = phases{phase_idx, 3};
        hold_sec = phases{phase_idx, 4};

        % Hitung jarak bebas ke rintangan & gaya tolak 3D APF + Tangential Swirl
        [clr, v_rep] = compute_apf_and_clearance(pos, tgt, cylinders, boxes, drone_radius);
        if (-pos(3)) > 0.30 && clr < min_clr
            min_clr = clr;
        end

        % Cek transisi fase misi
        dist_tgt = norm(tgt - meas_pos);
        spd_xy   = hypot(vel(1), vel(2));

        if strcmp(p_name, 'AUTO_LAND')
            if (-meas_pos(3)) <= 0.12
                n_steps = k;
                t_log(k) = t_now; pos_log(:,k) = pos; vel_log(:,k) = vel;
                clr_log(k) = clr;
                fprintf('[t=%.2fs] MISI SELESAI — Mendarat mulus di Home Pad!\n', t_now);
                break;
            end
        elseif hold_sec > 0
            if dist_tgt < tol && spd_xy < 0.25
                hover_timer = hover_timer + dt;
            else
                hover_timer = max(0.0, hover_timer - 0.5 * dt);
            end
            if hover_timer >= hold_sec
                if strcmp(p_name, 'PICKUP_DESC')
                    fprintf('[t=%.2fs] PICK-UP SELESAI (Gripper CH9 -> 1100 us) di [%.2f, %.2f, %.2f]\n', ...
                        t_now, pos(1), pos(2), pos(3));
                    if use_mav, send_servo_ch9(dialect, client, 1100); end
                elseif strcmp(p_name, 'DROPZONE')
                    fprintf('[t=%.2fs] PAYLOAD DROPPED (Servo CH9 -> 1900 us) di [%.2f, %.2f, %.2f]\n', ...
                        t_now, pos(1), pos(2), pos(3));
                    if use_mav, send_servo_ch9(dialect, client, 1900); end
                end
                phase_idx   = phase_idx + 1;
                hover_timer = 0.0;
                int_err     = [0; 0; 0];
            end
        else
            if dist_tgt < tol
                phase_idx = phase_idx + 1;
                int_err   = [0; 0; 0];
            end
        end

        p_name      = phases{phase_idx, 1};
        tgt         = phases{phase_idx, 2};
        v_cruise_xy = phases{phase_idx, 5};
        err         = tgt - meas_pos;

        % Safety Gate RC CH5 Hard Override (identik Pixhawk GUIDED)
        if (ch5_us < 1750) || (mode_id ~= 4)
            v_cmd = [0; 0; 0];
        else
            % 1) Gaya Tarik (Outer-loop PID) — DI-CLAMP DULU agar APF selalu menang!
            int_err = int_err + err * dt;
            int_err(1:2) = max(min(int_err(1:2), I_lim / Ki_xy), -I_lim / Ki_xy);
            int_err(3)   = max(min(int_err(3),   I_lim / Ki_z),  -I_lim / Ki_z);

            v_att = [ ...
                Kp_xy * err(1) + Ki_xy * int_err(1) - Kd_xy * vel(1); ...
                Kp_xy * err(2) + Ki_xy * int_err(2) - Kd_xy * vel(2); ...
                Kp_z  * err(3) + Ki_z  * int_err(3) - Kd_z  * vel(3)];

            v_att_xy = hypot(v_att(1), v_att(2));
            if v_att_xy > v_cruise_xy
                v_att(1:2) = v_att(1:2) * (v_cruise_xy / v_att_xy);
            end
            v_att(3) = max(min(v_att(3), 0.9), -1.0);

            % 2) Gabungkan Gaya Tarik + Gaya Tolak Rintangan (3D APF)
            v_cmd = v_att + v_rep;
            if strcmp(p_name, 'AUTO_LAND')
                v_cmd(3) = 0.55; % Turun halus (+Z NED)
            end

            % 3) Saturasi Safety Envelope Keras (maks 2.2 m/s horizontal)
            v_xy = hypot(v_cmd(1), v_cmd(2));
            if v_xy > 2.2
                v_cmd(1:2) = v_cmd(1:2) * (2.2 / v_xy);
            end
            v_cmd(3) = max(min(v_cmd(3), 1.0), -1.2);

            if use_mav
                send_velocity_ned(dialect, client, v_cmd(1), v_cmd(2), v_cmd(3));
            end
        end

        % Update dinamika plant offline (inner-loop velocity tracking ArduCopter)
        if ~use_mav
            acc = [(v_cmd(1) + wind_ned(1) - vel(1)) / tau_xy; ...
                   (v_cmd(2) + wind_ned(2) - vel(2)) / tau_xy; ...
                   (v_cmd(3) + wind_ned(3) - vel(3)) / tau_z];
            vel = vel + acc * dt;
            pos = pos + vel * dt;
            if pos(3) > 0.0
                pos(3) = 0.0;
                vel(3) = min(vel(3), 0.0);
            end
        else
            el = toc(t0) - t_now;
            if el < dt, pause(dt - el); end
        end

        % Simpan log
        t_log(k)     = t_now;
        pos_log(:,k) = pos;
        vel_log(:,k) = vel;
        cmd_log(:,k) = v_cmd;
        clr_log(k)   = clr;
        n_steps      = k;

        % Update Animasi 3D (setiap 4 iterasi agar mulus)
        if animate_3d && mod(k, 4) == 0 && isvalid(fig3d)
            e_now = pos(2); n_now = pos(1); a_now = -pos(3);
            set(hTrail, 'XData', pos_log(2, 1:k), 'YData', pos_log(1, 1:k), 'ZData', -pos_log(3, 1:k));
            set(hDrone, 'XData', e_now, 'YData', n_now, 'ZData', a_now);
            set(hArm1,  'XData', [e_now-0.35 e_now+0.35], 'YData', [n_now-0.35 n_now+0.35], 'ZData', [a_now a_now]);
            set(hArm2,  'XData', [e_now-0.35 e_now+0.35], 'YData', [n_now+0.35 n_now-0.35], 'ZData', [a_now a_now]);
            set(hTitle, 'String', sprintf('Fase: %s | t=%.1fs | Alt=%.2fm | Clearance=%.2fm', ...
                p_name, t_now, a_now, clr));
            drawnow limitrate;
        end
    end

    %% 6. Rekap Hasil & Grafik Evaluasi 4-Panel
    results.t               = t_log(1:n_steps);
    results.pos_ned         = pos_log(:, 1:n_steps);
    results.vel_ned         = vel_log(:, 1:n_steps);
    results.cmd_vel         = cmd_log(:, 1:n_steps);
    results.clearance_m     = clr_log(1:n_steps);
    results.min_clearance_m = min_clr;
    results.collision_free  = (min_clr > 0.0);

    fprintf('==========================================================\n');
    fprintf(' DURASI MISI        : %.2f detik\n', results.t(end));
    fprintf(' MIN CLEARANCE      : %.3f m (Radius drone = %.2f m)\n', min_clr, drone_radius);
    fprintf(' STATUS TABRAKAN    : %s\n', ternary_str(results.collision_free, 'BEBAS TABRAKAN (PASS)', 'TABRAKAN (FAIL)'));
    fprintf('==========================================================\n');

    plot_4panel_summary(results, cylinders, boxes);
end

%% ==================== FUNGSI LOKAL: 3D APF & COLLISION ====================
function [clearance, v_rep] = compute_apf_and_clearance(pos_ned, target_ned, cylinders, boxes, r_drone)
    min_d = 999.0;
    v_rep = [0; 0; 0];

    d_infl_cyl = 2.00;
    d_infl_box = 1.05;

    goal_xy = target_ned(1:2) - pos_ned(1:2);
    gn = hypot(goal_xy(1), goal_xy(2));
    if gn > 1e-6, goal_dir = goal_xy / gn; else, goal_dir = [1; 0]; end

    % 1) Pilar Silinder (Tolakan + Tangential Swirl agar bebas local minima)
    for i = 1:size(cylinders, 1)
        [d, nrm] = dist_to_cylinder(pos_ned, cylinders(i, :));
        if d < min_d, min_d = d; end
        if d < d_infl_cyl
            clr_c = max(d - r_drone, 0.05);
            d_eff_max = d_infl_cyl - r_drone;
            mag = min(1.85 * ((d_eff_max - clr_c) / d_eff_max) / (clr_c + 0.15), 3.2);
            t_left  = [-nrm(2);  nrm(1)];
            t_right = [ nrm(2); -nrm(1)];
            if dot(t_left, goal_dir) >= dot(t_right, goal_dir)
                tang = t_left;
            else
                tang = t_right;
            end
            v_rep(1:2) = v_rep(1:2) + mag * nrm(1:2) + 0.90 * mag * tang;
        end
    end

    % 2) Rintangan Kotak (Gawang, Dinding Lorong, Atap, Return Wall)
    for i = 1:size(boxes, 1)
        [d, nrm] = dist_to_box(pos_ned, boxes(i, :));
        if d < min_d, min_d = d; end
        if d < d_infl_box
            clr_b = max(d - r_drone, 0.05);
            d_eff_max = d_infl_box - r_drone;
            mag = min(0.85 * ((d_eff_max - clr_b) / d_eff_max) / (clr_b + 0.18), 1.8);
            v_rep = v_rep + mag * nrm;
        end
    end

    clearance = min_d - r_drone;
end

function [dist, nrm] = dist_to_box(pos_ned, b)
    n = pos_ned(1); e = pos_ned(2); a = -pos_ned(3);
    cn = min(max(n, b(1)), b(2));
    ce = min(max(e, b(3)), b(4));
    ca = min(max(a, b(5)), b(6));
    dx = n - cn; dy = e - ce; dz = a - ca;
    dist = sqrt(dx*dx + dy*dy + dz*dz);
    if dist < 1e-9
        nrm = [0; 0; 0];
    else
        nrm = [dx/dist; dy/dist; -dz/dist]; % +Alt adalah -D di NED
    end
end

function [dist, nrm] = dist_to_cylinder(pos_ned, c)
    n = pos_ned(1); e = pos_ned(2); a = -pos_ned(3);
    dn = n - c(1); de = e - c(2); r = c(3); h = c(4);
    rho = hypot(dn, de);
    r_gap = max(0.0, rho - r);
    if a >= 0 && a <= h
        a_gap = 0.0;
    elseif a > h
        a_gap = a - h;
    else
        a_gap = -a;
    end
    dist = hypot(r_gap, a_gap);
    if dist < 1e-9
        nrm = [0; 0; 0]; return;
    end
    if rho > 1e-6, un = dn/rho; ue = de/rho; else, un = 1; ue = 0; end
    if r_gap > 0 && a_gap == 0
        nrm = [un; ue; 0];
    elseif r_gap == 0 && a_gap > 0
        if a > h, sgn = -1; else, sgn = 1; end
        nrm = [0; 0; sgn];
    else
        if a > h, az = -a_gap; else, az = a_gap; end
        nrm = [r_gap*un/dist; r_gap*ue/dist; az/dist];
    end
end

%% ==================== FUNGSI LOKAL: MAVLINK HELPERS ====================
function send_velocity_ned(dialect, client, vx, vy, vz)
    msg = createmsg(dialect, 'SET_POSITION_TARGET_LOCAL_NED');
    msg.Payload.target_system    = uint8(1);
    msg.Payload.target_component = uint8(1);
    msg.Payload.coordinate_frame = uint8(1);      % MAV_FRAME_LOCAL_NED
    msg.Payload.type_mask        = uint16(1479);  % Vel + YawRate only
    msg.Payload.vx = single(vx); msg.Payload.vy = single(vy); msg.Payload.vz = single(vz);
    msg.Payload.yaw_rate = single(0);
    sendmsg(client, msg);
end

function send_servo_ch9(dialect, client, pwm_us)
    cmd = createmsg(dialect, 'COMMAND_LONG');
    cmd.Payload.target_system    = uint8(1);
    cmd.Payload.target_component = uint8(1);
    cmd.Payload.command          = uint16(183); % MAV_CMD_DO_SET_SERVO
    cmd.Payload.param1           = single(9);
    cmd.Payload.param2           = single(pwm_us);
    sendmsg(client, cmd);
end

%% ==================== FUNGSI LOKAL: VISUALISASI 3D ====================
function draw_3d_arena(ax, cylinders, boxes)
    % Gambar Pilar Silinder
    [Xc, Yc, Zc] = cylinder(1, 24);
    for i = 1:size(cylinders, 1)
        nc = cylinders(i,1); ec = cylinders(i,2); r = cylinders(i,3); h = cylinders(i,4);
        surf(ax, ec + r*Xc, nc + r*Yc, h*Zc, 'FaceColor', [0.85 0.25 0.20], ...
             'EdgeColor', 'none', 'FaceAlpha', 0.80, 'HandleVisibility', 'off');
    end
    % Gambar Kotak (Gate, Lorong, Return Wall)
    for i = 1:size(boxes, 1)
        b = boxes(i, :);
        if i <= 4, col = [0.95 0.55 0.10]; alpha_v = 0.82;
        elseif i <= 7, col = [0.25 0.45 0.70]; alpha_v = 0.35;
        else, col = [0.45 0.25 0.65]; alpha_v = 0.70;
        end
        draw_box_3d(ax, b(3), b(4), b(1), b(2), b(5), b(6), col, alpha_v);
    end
    % Tandai Home, Pick-Up, dan Dropzone
    plot3(ax, 0,    0,    0.05, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k', 'DisplayName', 'Home Pad');
    plot3(ax, 0,    4.0,  0.05, 'ms', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'DisplayName', 'Zona Pick-Up');
    plot3(ax, 13.5, 21.5, 0.05, 'gs', 'MarkerSize', 11, 'MarkerFaceColor', 'g', 'DisplayName', 'Zona Drop (CH9)');
end

function draw_box_3d(ax, xmin, xmax, ymin, ymax, zmin, zmax, col, alpha_v)
    V = [xmin ymin zmin; xmax ymin zmin; xmax ymax zmin; xmin ymax zmin; ...
         xmin ymin zmax; xmax ymin zmax; xmax ymax zmax; xmin ymax zmax];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'FaceAlpha', alpha_v, ...
          'EdgeColor', [0.2 0.2 0.2], 'LineWidth', 0.5, 'HandleVisibility', 'off');
end

function plot_4panel_summary(res, cylinders, boxes)
    figure('Name', 'Analisis Telemetri & Clearance Rintangan', 'Color', 'w', 'Position', [120 120 1120 680]);
    % 1) Tampak Atas XY
    subplot(2,2,1); hold on; grid on; axis equal;
    th = linspace(0, 2*pi, 40);
    for i = 1:size(cylinders, 1)
        fill(cylinders(i,2) + cylinders(i,3)*cos(th), cylinders(i,1) + cylinders(i,3)*sin(th), ...
             [0.85 0.25 0.20], 'FaceAlpha', 0.75, 'HandleVisibility', 'off');
    end
    for i = [1 2 5 6 8]
        b = boxes(i,:);
        fill([b(3) b(4) b(4) b(3)], [b(1) b(1) b(2) b(2)], [0.3 0.45 0.7], ...
             'FaceAlpha', 0.5, 'HandleVisibility', 'off');
    end
    plot(res.pos_ned(2,:), res.pos_ned(1,:), 'b-', 'LineWidth', 2.0, 'DisplayName', 'Lintasan Drone');
    xlabel('East [m]'); ylabel('North [m]'); title('Tampak Atas (XY)'); legend('Location', 'best');

    % 2) Profil Ketinggian
    subplot(2,2,2); hold on; grid on;
    plot(res.t, -res.pos_ned(3,:), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Altitude Drone');
    yline(3.0, 'b--', 'Atap Lorong (3.0 m)');
    yline(2.8, 'm:',  'Tinggi Return Wall (2.8 m)');
    xlabel('Waktu [s]'); ylabel('Altitude [m]'); title('Profil Ketinggian (-Z NED)'); legend('Location', 'best');

    % 3) Jarak Bebas (Clearance) ke Rintangan Terdekat
    subplot(2,2,3); hold on; grid on;
    plot(res.t, min(res.clearance_m, 4.0), 'k-', 'LineWidth', 1.8);
    yline(0.0, 'r--', 'Batas Tabrakan (0 m)', 'LineWidth', 1.5);
    xlabel('Waktu [s]'); ylabel('Clearance [m]');
    title(sprintf('Jarak Bebas Rintangan (Min = %.3f m)', res.min_clearance_m));

    % 4) Kecepatan Aktual
    subplot(2,2,4); hold on; grid on;
    v_xy = hypot(res.vel_ned(1,:), res.vel_ned(2,:));
    plot(res.t, v_xy, 'b-', 'LineWidth', 1.8, 'DisplayName', 'v_{xy} Horizontal');
    plot(res.t, -res.vel_ned(3,:), 'g-', 'LineWidth', 1.5, 'DisplayName', 'v_{climb} Vertikal');
    xlabel('Waktu [s]'); ylabel('Kecepatan [m/s]'); title('Profil Kecepatan Drone'); legend('Location', 'best');
end

function s = ternary_str(cond, a, b)
    if cond, s = a; else, s = b; end
end
