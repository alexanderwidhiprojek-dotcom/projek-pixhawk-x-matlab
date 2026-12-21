function live_vip_showcase_dashboard(sim_log_mat, udp_port, team_name)
% LIVE_VIP_SHOWCASE_DASHBOARD  Layar Kanan Tenda VIP MathWorks (Hari 2).
%   Menampilkan overlay REAL-TIME antara Lintasan Simulasi Hari 1 (putus-putus)
%   dan posisi aktual Pixhawk di udara (garis solid), disertai status RC CH5
%   Override, tegangan baterai, dan error 3D instan.
%
%   Penggunaan:
%     live_vip_showcase_dashboard('log_SITL_Tim01.mat', 14552, 'Tim 01 - Univ A')
%   Tip MAVProxy untuk 3-way split (QGC + Kontrol MATLAB + Layar VIP):
%     --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552

    if nargin < 2 || isempty(udp_port),  udp_port  = 14552; end
    if nargin < 3 || isempty(team_name), team_name = 'FINALIS HARI 2'; end

    S = load(sim_log_mat, 'log_data', 'cfg');
    sim = S.log_data;
    cfg = S.cfg;

    dialect = mavlinkdialect('common.xml');
    client  = mavlinkio(dialect, 'SystemID', 254, 'ComponentID', 191, ...
                        'AutopilotType', 'MAV_AUTOPILOT_INVALID');
    connect(client, 'UDP', 'LocalPort', udp_port);
    cleanupObj = onCleanup(@() disconnect(client)); %#ok<NASGU>

    subHB  = mavlinksub(client, 'HEARTBEAT',          'BufferSize', 5);
    subPos = mavlinksub(client, 'LOCAL_POSITION_NED', 'BufferSize', 10);
    subSys = mavlinksub(client, 'SYS_STATUS',         'BufferSize', 5);
    subRC  = mavlinksub(client, 'RC_CHANNELS',        'BufferSize', 5);

    fig = figure('Name', sprintf('MATHWORKS VIP LIVE SHOWCASE — %s', team_name), ...
                 'Color', 'w', 'Position', [60 60 1280 720]);

    % Panel Kiri: Overlay XY Hari 1 vs Hari 2
    axXY = subplot(2, 2, [1 3]); hold(axXY, 'on'); grid(axXY, 'on'); axis(axXY, 'equal');
    plot(axXY, sim.pos_ned(2,:), sim.pos_ned(1,:), 'k--', 'LineWidth', 2.0, ...
         'DisplayName', 'Hari 1: Simulasi MATLAB (Code Freeze)');
    hLiveXY = plot(axXY, NaN, NaN, 'b-', 'LineWidth', 2.5, 'DisplayName', 'Hari 2: Pixhawk Live');
    hHead   = plot(axXY, NaN, NaN, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'DisplayName', 'Posisi Drone');
    dz = cfg.mission.dropzone_ned;
    plot(axXY, dz(2), dz(1), 'gs', 'MarkerSize', 12, 'LineWidth', 2.5, 'DisplayName', 'Target Dropzone');
    xlabel(axXY, 'East [m]', 'FontWeight', 'bold');
    ylabel(axXY, 'North [m]', 'FontWeight', 'bold');
    title(axXY, sprintf('1:1 Sim-to-Real Live Overlay — %s', team_name), 'FontSize', 13);
    legend(axXY, 'Location', 'best');

    % Panel Kanan Atas: Profil Ketinggian Live
    axZ = subplot(2, 2, 2); hold(axZ, 'on'); grid(axZ, 'on');
    plot(axZ, sim.t, -sim.pos_ned(3,:), 'k--', 'LineWidth', 1.6, 'DisplayName', 'Simulasi Alt');
    hLiveZ = plot(axZ, NaN, NaN, 'r-', 'LineWidth', 2.2, 'DisplayName', 'Live Pixhawk Alt');
    xlabel(axZ, 'Waktu [s]'); ylabel(axZ, 'Altitude [m]'); title(axZ, 'Profil Ketinggian (-Z NED)');
    legend(axZ, 'Location', 'best');

    % Panel Kanan Bawah: Status Safety & Telemetry Besar
    axSt = subplot(2, 2, 4); axis(axSt, 'off');
    hTxt = text(axSt, 0.05, 0.50, 'Menunggu telemetri Pixhawk...', ...
                'FontName', 'FixedWidth', 'FontSize', 12, 'FontWeight', 'bold');

    max_pts = 4000;
    t_buf   = zeros(1, max_pts);
    pos_buf = zeros(3, max_pts);
    idx     = 0;
    t0      = tic;
    batt_v  = 0;
    ch5_us  = 1500;
    mode_id = 5;

    while isvalid(fig)
        mHB = latestmsgs(subHB, 1);
        if ~isempty(mHB), mode_id = double(mHB.Payload.custom_mode); end
        mSys = latestmsgs(subSys, 1);
        if ~isempty(mSys), batt_v = double(mSys.Payload.voltage_battery) / 1000.0; end
        mRC = latestmsgs(subRC, 1);
        if ~isempty(mRC), ch5_us = double(mRC.Payload.chan5_raw); end

        mPos = latestmsgs(subPos, 1);
        if ~isempty(mPos) && idx < max_pts
            idx = idx + 1;
            p = mPos.Payload;
            t_buf(idx)      = toc(t0);
            pos_buf(:, idx) = [double(p.x); double(p.y); double(p.z)];

            % Hitung jarak terdekat instan ke kurva simulasi Hari 1
            d_all = sqrt(sum((sim.pos_ned - pos_buf(:, idx)).^2, 1));
            dev_now = min(d_all);

            set(hLiveXY, 'XData', pos_buf(2, 1:idx), 'YData', pos_buf(1, 1:idx));
            set(hHead,   'XData', pos_buf(2, idx),   'YData', pos_buf(1, idx));
            set(hLiveZ,  'XData', t_buf(1:idx),      'YData', -pos_buf(3, 1:idx));

            if ch5_us >= cfg.safety.ch5_guided_min_us && mode_id == 4
                ov_str = 'GUIDED AUTO (MATLAB ACTIVE)';
            else
                ov_str = 'PILOT SAFETY OVERRIDE ACTIVE';
            end

            status_lines = { ...
                sprintf('TIM           : %s', team_name), ...
                sprintf('STATUS KENDALI: %s', ov_str), ...
                sprintf('ARDUCOPTER    : Mode=%d | CH5=%d us', mode_id, round(ch5_us)), ...
                sprintf('BATERAI       : %.2f V', batt_v), ...
                sprintf('POSISI NED    : [%.2f, %.2f, %.2f] m', pos_buf(1,idx), pos_buf(2,idx), pos_buf(3,idx)), ...
                sprintf('DEVIASI S2R   : %.3f m (Instan)', dev_now)};
            set(hTxt, 'String', status_lines);
            drawnow limitrate;
        end
        pause(0.15); % ~6.6 Hz tampilan VIP mulus tanpa membebani CPU
    end
end
