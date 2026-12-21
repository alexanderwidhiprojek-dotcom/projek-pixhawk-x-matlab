function sim_out = run_pixhawk_matlab_system(mode_str)
% RUN_PIXHAWK_MATLAB_SYSTEM  Simulasi & Deployment 1:1 (OFFLINE / SITL / HARDWARE).
%   mode_str:
%     'OFFLINE'  -> Simulasi penuh plant quadcopter di MATLAB (tanpa SITL/Pixhawk)
%     'SITL'     -> Konek ke ArduCopter SITL di UDP 14551
%     'HARDWARE' -> Konek ke Pixhawk fisik via MAVProxy UDP 14551 (kode IDENTIK!)

    if nargin < 1, mode_str = 'OFFLINE'; end
    mode_str = upper(char(mode_str));

    dt = 0.05;               % 20 Hz loop
    max_t = 60.0;
    N = round(max_t / dt);
    v_max_xy = 2.0;          % Limit aman horizontal [m/s]
    v_max_z  = 1.0;          % Limit aman vertikal [m/s]
    ch5_min_guided = 1750;   % Ambang override RC CH5 [us]

    % Waypoint dalam Frame NED (INGAT: Z NEGATIF = NAIK!)
    wps = [ 0.0,  0.0, -2.5;   % 1. Takeoff ke 2.5 m
            8.0,  0.0, -2.5;   % 2. Maju Utara 8 m
            8.0,  8.0, -2.5;   % 3. Geser Timur 8 m
            0.0,  8.0, -2.0;   % 4. Titik Drop (turun ke 2.0 m)
            0.0,  0.0, -2.5;   % 5. Kembali ke atas Home
            0.0,  0.0,  0.0 ]; % 6. Land

    % Gain Outer-Loop PID (Posisi -> Setpoint Kecepatan ke Pixhawk GUIDED)
    Kp_xy = 0.75; Ki_xy = 0.22; Kd_xy = 0.22;
    Kp_z  = 0.90; Ki_z  = 0.05; Kd_z  = 0.20;
    I_lim = 0.85;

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
    end

    pos = [0; 0; 0]; vel = [0; 0; 0];
    int_err = [0; 0; 0];
    wp_idx = 1;
    hover_drop_t = 0;
    drop_done = false;
    mode_id = 4; ch5_us = 2000;

    sim_out.t   = zeros(1, N);
    sim_out.pos = zeros(3, N);
    sim_out.vel = zeros(3, N);
    sim_out.cmd = zeros(3, N);
    sim_out.wp  = zeros(1, N);

    t0 = tic;
    for k = 1:N
        now_t = (k - 1) * dt;
        if use_mav
            now_t = toc(t0);
            mHB = latestmsgs(subHB, 1);
            if ~isempty(mHB), mode_id = double(mHB.Payload.custom_mode); end
            mRC = latestmsgs(subRC, 1);
            if ~isempty(mRC), ch5_us = double(mRC.Payload.chan5_raw); end
            mPos = latestmsgs(subPos, 1);
            if ~isempty(mPos)
                pos = [double(mPos.Payload.x); double(mPos.Payload.y); double(mPos.Payload.z)];
                vel = [double(mPos.Payload.vx); double(mPos.Payload.vy); double(mPos.Payload.vz)];
            end
        end

        % Safety Gate: RC CH5 Hard Override
        if (ch5_us < ch5_min_guided) || (mode_id ~= 4)
            cmd_v = [0; 0; 0];
        else
            tgt = wps(wp_idx, :)';
            err = tgt - pos;

            % Transisi State Waypoint
            if wp_idx == 4
                if hypot(err(1), err(2)) < 0.35 && abs(err(3)) < 0.25 && hypot(vel(1), vel(2)) < 0.20
                    hover_drop_t = hover_drop_t + dt;
                end
                if hover_drop_t >= 2.0 && ~drop_done
                    drop_done = true;
                    fprintf('[t=%.1fs] DROP PAYLOAD (CH9 -> 1900 us) di [%.2f, %.2f, %.2f]\n', now_t, pos(1), pos(2), pos(3));
                    if use_mav
                        c = createmsg(dialect, 'COMMAND_LONG');
                        c.Payload.target_system = uint8(1); c.Payload.target_component = uint8(1);
                        c.Payload.command = uint16(183); c.Payload.param1 = single(9); c.Payload.param2 = single(1900);
                        sendmsg(client, c);
                    end
                    wp_idx = 5; int_err = [0;0;0];
                end
            elseif wp_idx == 6
                if (-pos(3)) <= 0.15
                    fprintf('[t=%.1fs] MISI SELESAI (LANDED).\n', now_t);
                    sim_out.n = k;
                    break;
                end
            else
                if norm(err) < 0.6
                    wp_idx = wp_idx + 1;
                    int_err = [0; 0; 0];
                end
            end

            % Outer-loop PID + Anti-windup
            int_err = int_err + err * dt;
            int_err(1:2) = max(min(int_err(1:2), I_lim/Ki_xy), -I_lim/Ki_xy);
            int_err(3)   = max(min(int_err(3),   I_lim/Ki_z),  -I_lim/Ki_z);

            vx = Kp_xy*err(1) + Ki_xy*int_err(1) - Kd_xy*vel(1);
            vy = Kp_xy*err(2) + Ki_xy*int_err(2) - Kd_xy*vel(2);
            vz = Kp_z *err(3) + Ki_z *int_err(3) - Kd_z *vel(3);
            if wp_idx == 6, vz = 0.45; end % Turun pelan saat Land

            % Saturasi kecepatan aman
            vxy = hypot(vx, vy);
            if vxy > v_max_xy
                vx = vx * (v_max_xy / vxy);
                vy = vy * (v_max_xy / vxy);
            end
            vz = max(min(vz, v_max_z), -v_max_z);
            cmd_v = [vx; vy; vz];

            if use_mav
                msg = createmsg(dialect, 'SET_POSITION_TARGET_LOCAL_NED');
                msg.Payload.target_system = uint8(1); msg.Payload.target_component = uint8(1);
                msg.Payload.coordinate_frame = uint8(1); msg.Payload.type_mask = uint16(1479);
                msg.Payload.vx = single(vx); msg.Payload.vy = single(vy); msg.Payload.vz = single(vz);
                sendmsg(client, msg);
            end
        end

        % Update Plant Offline (jika MODE = OFFLINE)
        if ~use_mav
            ax = (cmd_v(1) - vel(1)) / 0.35;
            ay = (cmd_v(2) - vel(2)) / 0.35;
            az = (cmd_v(3) - vel(3)) / 0.30;
            vel = vel + [ax; ay; az] * dt;
            pos = pos + vel * dt;
            if pos(3) > 0, pos(3) = 0; vel(3) = min(vel(3), 0); end
        else
            el = toc(t0) - now_t;
            if el < dt, pause(dt - el); end
        end

        sim_out.t(k) = now_t; sim_out.pos(:,k) = pos;
        sim_out.vel(:,k) = vel; sim_out.cmd(:,k) = cmd_v;
        sim_out.wp(k) = wp_idx; sim_out.n = k;
    end

    n = sim_out.n;
    sim_out.t = sim_out.t(1:n); sim_out.pos = sim_out.pos(:,1:n);
    sim_out.vel = sim_out.vel(:,1:n); sim_out.cmd = sim_out.cmd(:,1:n);
    sim_out.wp = sim_out.wp(1:n);
end
