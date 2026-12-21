function log_data = run_competition_flight(mode_str, bench_test_only)
% RUN_COMPETITION_FLIGHT  Titik masuk tunggal 1:1 Simulasi -> Hardware Pixhawk.
%   [AREA TERKUNCI PANITIA]
%
%   Penggunaan:
%     run_competition_flight('OFFLINE_6DOF')         % Uji offline di MATLAB
%     run_competition_flight('SITL')                 % Hari 1: ArduCopter SITL (UDP)
%     run_competition_flight('HARDWARE', true)       % Hari 1: Bench-Test tanpa baling-baling
%     run_competition_flight('HARDWARE', false)      % Hari 2: Terbang lapangan

    if nargin < 1 || isempty(mode_str)
        mode_str = 'OFFLINE_6DOF';
    end
    if nargin < 2 || isempty(bench_test_only)
        bench_test_only = false;
    end

    mode_str = upper(char(mode_str));
    cfg = config_competition_params();
    dt  = cfg.dt;
    max_steps = round(cfg.max_mission_sec / dt);

    fprintf('==========================================================\n');
    fprintf(' MATLAB x PIXHAWK COMPETITION RUNNER (%s)\n', cfg.template_version);
    fprintf(' Mode: %s | BenchTestOnly: %d\n', mode_str, bench_test_only);
    fprintf('==========================================================\n');

    %% Pre-alokasi struktur log untuk evaluate_sim_to_real.m
    log_data.mode         = mode_str;
    log_data.timestamp    = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    log_data.t            = zeros(1, max_steps);
    log_data.pos_ned      = zeros(3, max_steps);
    log_data.vel_ned      = zeros(3, max_steps);
    log_data.target_ned   = zeros(3, max_steps);
    log_data.cmd_vel      = zeros(3, max_steps);
    log_data.phase        = zeros(1, max_steps);
    log_data.override     = false(1, max_steps);
    log_data.drop_pos_ned = [NaN; NaN; NaN];
    log_data.drop_time_s  = NaN;
    log_data.n_steps      = 0;

    %% Inisialisasi antarmuka sesuai MODE
    mav = [];
    if strcmp(mode_str, 'OFFLINE_6DOF')
        plant.pos_ned     = cfg.mission.home_ned(:);
        plant.vel_ned     = [0; 0; 0];
        plant.yaw         = 0;
        plant.batt_volt_v = 16.6;
        telem.pos_ned     = plant.pos_ned;
        telem.vel_ned     = plant.vel_ned;
        telem.yaw         = 0;
        telem.ch5_pwm_us  = 2000;                  % Simulasi CH5 di GUIDED
        telem.custom_mode = cfg.ardu_mode_guided;
        telem.batt_volt_v = plant.batt_volt_v;
        telem.last_hb_sec = 0;
        telem.is_armed    = true;
    else
        mav = lock_mavlink_interface(mode_str, cfg);
        mav.connect();
        cleanupObj = onCleanup(@() mav.disconnect()); %#ok<NASGU>
    end

    %% Mode Khusus: Bench-Test Tanpa Baling-Baling (Hari 1)
    if strcmp(mode_str, 'HARDWARE') && bench_test_only
        run_bench_test_protocol(mav, cfg);
        return;
    end

    %% Setup Live Telemetry Figure (4 Hz decimation agar loop 20 Hz bebas lag)
    fig = figure('Name', sprintf('MATLAB Live Telemetry [%s]', mode_str), 'Color', 'w');
    ax1 = subplot(2,1,1); hold(ax1, 'on'); grid(ax1, 'on');
    xlabel(ax1, 'East [m]'); ylabel(ax1, 'North [m]'); title(ax1, 'Trajektori Horizontal (Live)');
    plot(ax1, [0 cfg.mission.wp1_ned(2) cfg.mission.wp2_ned(2) cfg.mission.dropzone_ned(2) 0], ...
              [0 cfg.mission.wp1_ned(1) cfg.mission.wp2_ned(1) cfg.mission.dropzone_ned(1) 0], ...
              'k--', 'LineWidth', 1.2, 'DisplayName', 'Rute Referensi');
    hTraj = plot(ax1, NaN, NaN, 'b-', 'LineWidth', 2, 'DisplayName', 'Posisi Aktual');
    legend(ax1, 'Location', 'best'); axis(ax1, 'equal');

    ax2 = subplot(2,1,2); hold(ax2, 'on'); grid(ax2, 'on');
    xlabel(ax2, 'Waktu [s]'); ylabel(ax2, 'Altitude [m]'); title(ax2, 'Profil Ketinggian (-Z NED)');
    hAlt = plot(ax2, NaN, NaN, 'r-', 'LineWidth', 1.8);

    ctrl_state = [];
    drop_sent  = false;
    t_start    = tic;

    %% LOOP KENDALI UTAMA (20 Hz)
    for k = 1:max_steps
        if strcmp(mode_str, 'OFFLINE_6DOF')
            now_sec = (k - 1) * dt;
            telem.pos_ned     = plant.pos_ned + cfg.plant.pos_noise_std_m * randn(3,1);
            telem.vel_ned     = plant.vel_ned;
            telem.yaw         = plant.yaw;
            telem.batt_volt_v = plant.batt_volt_v;
            telem.last_hb_sec = now_sec;
        else
            now_sec = toc(t_start);
            if mod(k, cfg.loop_rate_hz) == 1
                mav.send_gcs_heartbeat();
            end
            telem = mav.poll_telemetry(now_sec);
        end

        % 1. Panggil AREA PESERTA ("Kotak Kosong") — 100% identik di semua mode
        [raw_cmd, ctrl_state] = student_mission_controller(telem, cfg, ctrl_state, dt);

        % 2. Saring lewat AREA TERKUNCI PANITIA (Safety Envelope)
        [safe_cmd, s_stat] = lock_safety_envelope(raw_cmd, telem, cfg, now_sec);

        % 3. Eksekusi output
        if strcmp(mode_str, 'OFFLINE_6DOF')
            plant = offline_plant_6dof_sim(plant, safe_cmd, cfg, dt);
        else
            if s_stat.abort_triggered && safe_cmd.request_rtl
                fprintf('[SAFETY ABORT t=%.1fs] %s -> Mengirim RTL!\n', now_sec, s_stat.abort_reason);
                mav.request_rtl();
            elseif s_stat.allow_tx
                mav.send_velocity_ned(safe_cmd.vx, safe_cmd.vy, safe_cmd.vz, safe_cmd.yaw_rate);
            end
        end

        % 4. Eksekusi Payload Dropper CH9 (satu kali)
        if safe_cmd.drop_trigger && ~drop_sent
            drop_sent = true;
            log_data.drop_pos_ned = telem.pos_ned(:);
            log_data.drop_time_s  = now_sec;
            fprintf('[MISSION t=%.1fs] PAYLOAD RELEASED (Servo CH%d -> %d us) at [%.2f, %.2f, %.2f]\n', ...
                now_sec, cfg.dropper.servo_channel, cfg.dropper.pwm_release_us, ...
                telem.pos_ned(1), telem.pos_ned(2), telem.pos_ned(3));
            if ~strcmp(mode_str, 'OFFLINE_6DOF')
                mav.set_servo_pwm(cfg.dropper.servo_channel, cfg.dropper.pwm_release_us);
            end
        end

        % 5. Catat Log
        log_data.t(k)            = now_sec;
        log_data.pos_ned(:, k)   = telem.pos_ned(:);
        log_data.vel_ned(:, k)   = telem.vel_ned(:);
        log_data.target_ned(:,k) = ctrl_state.target_ned(:);
        log_data.cmd_vel(:, k)   = [safe_cmd.vx; safe_cmd.vy; safe_cmd.vz];
        log_data.phase(k)        = ctrl_state.phase;
        log_data.override(k)     = s_stat.override_active;
        log_data.n_steps         = k;

        % 6. Update Live Plot (4 Hz)
        if mod(k, cfg.plot_decimation) == 0 && isvalid(fig)
            set(hTraj, 'XData', log_data.pos_ned(2, 1:k), 'YData', log_data.pos_ned(1, 1:k));
            set(hAlt,  'XData', log_data.t(1:k),          'YData', -log_data.pos_ned(3, 1:k));
            drawnow limitrate;
        end

        % 7. Cek Selesai Misi
        if ctrl_state.phase == 7
            fprintf('[MISSION t=%.1fs] MISI SELESAI DENGAN AMAN (DONE).\n', now_sec);
            if ~strcmp(mode_str, 'OFFLINE_6DOF')
                mav.request_land();
            end
            break;
        end

        % Sinkronisasi real-time untuk SITL & HARDWARE
        if ~strcmp(mode_str, 'OFFLINE_6DOF')
            elapsed_step = toc(t_start) - now_sec;
            if elapsed_step < dt
                pause(dt - elapsed_step);
            end
        end
    end

    %% Potong buffer kosong & simpan log .mat
    n = log_data.n_steps;
    log_data.t          = log_data.t(1:n);
    log_data.pos_ned    = log_data.pos_ned(:, 1:n);
    log_data.vel_ned    = log_data.vel_ned(:, 1:n);
    log_data.target_ned = log_data.target_ned(:, 1:n);
    log_data.cmd_vel    = log_data.cmd_vel(:, 1:n);
    log_data.phase      = log_data.phase(1:n);
    log_data.override   = log_data.override(1:n);

    fname = sprintf('log_%s_%s.mat', mode_str, log_data.timestamp);
    save(fname, 'log_data', 'cfg');
    fprintf('[LOG] Tersimpan: %s (%d sampel)\n', fname, n);
end

function run_bench_test_protocol(mav, cfg)
% Protokol 4-Langkah Bench-Test Hari 1 (WAJIB TANPA BALING-BALING)
    fprintf('\n--- MEMULAI BENCH-TEST PROTOCOL (PASTIKAN BALING-BALING TERLEPAS!) ---\n');
    t0 = tic;

    % Tes 1: Heartbeat & Telemetry
    fprintf('[TES 1/4] Menunggu HEARTBEAT Pixhawk...\n');
    hb_ok = false;
    while toc(t0) < 8.0
        mav.send_gcs_heartbeat();
        t = mav.poll_telemetry(toc(t0));
        if t.last_hb_sec > 0
            hb_ok = true;
            fprintf('[PASS 1/4] HEARTBEAT OK | Mode=%d | CH5=%d us | Batt=%.2f V\n', ...
                double(t.custom_mode), round(t.ch5_pwm_us), t.batt_volt_v);
            break;
        end
        pause(0.2);
    end
    if ~hb_ok
        error('[FAIL 1/4] Tidak ada HEARTBEAT dalam 8 detik. Cek COM Port / MAVProxy / Radio!');
    end

    % Tes 2: Verifikasi RC CH5 Override
    fprintf('[TES 2/4] Geser saklar CH5 di RC ke LOITER (<1750 us) untuk uji Override...\n');
    raw_dummy = struct('vx', 1.0, 'vy', 0.0, 'vz', 0.0, 'yaw_rate', 0.0, ...
                       'drop_trigger', false, 'request_land', false);
    t = mav.poll_telemetry(toc(t0));
    [~, s_stat] = lock_safety_envelope(raw_dummy, t, cfg, toc(t0));
    fprintf('[INFO 2/4] Status Safety Envelope saat ini: allow_tx=%d | reason=%s\n', ...
        s_stat.allow_tx, s_stat.abort_reason);

    % Tes 3: Uji Watchdog Simulasi
    t_stale = t;
    t_stale.last_hb_sec = toc(t0) - (cfg.safety.watchdog_timeout_s + 1.0);
    [~, s_wd] = lock_safety_envelope(raw_dummy, t_stale, cfg, toc(t0));
    if s_wd.abort_triggered
        fprintf('[PASS 3/4] Watchdog Timeout terverifikasi (%s).\n', s_wd.abort_reason);
    else
        error('[FAIL 3/4] Watchdog gagal memicu abort!');
    end

    % Tes 4: Uji Aktuator Dropper Servo CH9
    fprintf('[TES 4/4] Menggerakkan Servo CH%d: RELEASE (%d us) -> tunggu 1.5s -> LOCK (%d us)...\n', ...
        cfg.dropper.servo_channel, cfg.dropper.pwm_release_us, cfg.dropper.pwm_lock_us);
    mav.set_servo_pwm(cfg.dropper.servo_channel, cfg.dropper.pwm_release_us);
    pause(1.5);
    mav.set_servo_pwm(cfg.dropper.servo_channel, cfg.dropper.pwm_lock_us);
    fprintf('[PASS 4/4] Perintah Servo CH%d terkirim. Verifikasi gerak fisik servo!\n', cfg.dropper.servo_channel);
    fprintf('--- BENCH-TEST PROTOCOL SELESAI ---\n');
end
