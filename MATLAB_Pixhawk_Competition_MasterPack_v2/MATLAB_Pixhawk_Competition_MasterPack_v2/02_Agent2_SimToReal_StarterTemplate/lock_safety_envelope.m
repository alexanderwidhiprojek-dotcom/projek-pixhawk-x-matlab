function [safe_cmd, safety_status] = lock_safety_envelope(raw_cmd, telem, cfg, now_sec)
% LOCK_SAFETY_ENVELOPE  Pelindung keselamatan keras (AREA TERKUNCI PANITIA).
%   Memverifikasi RC CH5 Override, Watchdog komunikasi, tegangan baterai,
%   geofence, saturasi kecepatan/yaw, serta interlock payload dropper.
%
%   Input:
%     raw_cmd  - struct dari student_mission_controller:
%                .vx, .vy, .vz, .yaw_rate, .drop_trigger (logical), .request_land (logical)
%     telem    - struct telemetri terkini dari Pixhawk/SITL/Plant:
%                .pos_ned (3x1), .vel_ned (3x1), .yaw (rad), .ch5_pwm_us,
%                .custom_mode, .batt_volt_v, .last_hb_sec, .is_armed
%     cfg      - struct dari config_competition_params()
%     now_sec  - waktu simulasi/jam berjalan [s]
%
%   Output:
%     safe_cmd      - perintah terfilter & aman dikirim ke Pixhawk
%     safety_status - struct diagnostic (.allow_tx, .override_active, .abort_reason)

    safety_status.allow_tx        = true;
    safety_status.override_active = false;
    safety_status.abort_triggered = false;
    safety_status.abort_reason    = 'OK';

    % Default safe command = nol (hover di tempat)
    safe_cmd.vx           = 0.0;
    safe_cmd.vy           = 0.0;
    safe_cmd.vz           = 0.0;
    safe_cmd.yaw_rate     = 0.0;
    safe_cmd.drop_trigger = false;
    safe_cmd.request_land = false;
    safe_cmd.request_rtl  = false;

    %% 1. CEK WATCHDOG HEARTBEAT
    hb_age = now_sec - telem.last_hb_sec;
    if hb_age > cfg.safety.watchdog_timeout_s
        safety_status.allow_tx        = false;
        safety_status.abort_triggered = true;
        safety_status.abort_reason    = sprintf('WATCHDOG_TIMEOUT (%.2fs)', hb_age);
        safe_cmd.request_rtl          = true;
        return;
    end

    %% 2. CEK RC CHANNEL 5 HARD SAFETY OVERRIDE
    % Jika pilot memindahkan CH5 keluar dari GUIDED (< 1750 us) atau mode != GUIDED,
    % MATLAB SEGERA menghentikan pengiriman setpoint agar pilot memegang kendali 100%.
    if (telem.ch5_pwm_us < cfg.safety.ch5_guided_min_us) || (telem.custom_mode ~= cfg.ardu_mode_guided)
        safety_status.allow_tx        = false;
        safety_status.override_active = true;
        safety_status.abort_reason    = sprintf('RC_CH5_OVERRIDE (CH5=%d us, Mode=%d)', ...
            round(telem.ch5_pwm_us), double(telem.custom_mode));
        return;
    end

    %% 3. CEK TEGANGAN BATERAI
    if (telem.batt_volt_v > 1.0) && (telem.batt_volt_v < cfg.safety.min_batt_volt_v)
        safety_status.abort_triggered = true;
        safety_status.abort_reason    = sprintf('LOW_BATTERY (%.2fV)', telem.batt_volt_v);
        safe_cmd.request_rtl          = true;
        return;
    end

    %% 4. SANITASI NaN / Inf DARI ALGORITMA PESERTA
    vx = sanitize_scalar(raw_cmd.vx);
    vy = sanitize_scalar(raw_cmd.vy);
    vz = sanitize_scalar(raw_cmd.vz);
    yr = sanitize_scalar(raw_cmd.yaw_rate);

    %% 5. SATURASI KECEPATAN HORIZONTAL, VERTIKAL & YAW RATE
    v_xy_norm = hypot(vx, vy);
    if v_xy_norm > cfg.safety.max_vel_xy_mps
        scale = cfg.safety.max_vel_xy_mps / v_xy_norm;
        vx = vx * scale;
        vy = vy * scale;
    end
    vz = max(min(vz, cfg.safety.max_vel_z_mps), -cfg.safety.max_vel_z_mps);
    yr = max(min(yr, cfg.safety.max_yaw_rate_rps), -cfg.safety.max_yaw_rate_rps);

    %% 6. GEOFENCE SOFT-BARRIER (Silinder Radius & Ketinggian NED)
    pos = telem.pos_ned(:);
    alt_m = -pos(3);  % NED: z negatif = tinggi positif
    radial_dist = hypot(pos(1), pos(2));

    % Cegah bergerak makin keluar jika mendekati batas radius geofence
    if radial_dist >= (cfg.safety.geofence_radius_m - 1.5)
        u_out = pos(1:2) / max(radial_dist, 1e-6);
        v_radial_out = vx * u_out(1) + vy * u_out(2);
        if v_radial_out > 0
            vx = vx - v_radial_out * u_out(1);
            vy = vy - v_radial_out * u_out(2);
            safety_status.abort_reason = 'GEOFENCE_RADIAL_CLAMP';
        end
    end

    % Jika benar-benar melanggar geofence keras -> paksa RTL
    if (radial_dist > cfg.safety.geofence_radius_m) || (alt_m > cfg.safety.max_alt_m)
        safety_status.abort_triggered = true;
        safety_status.abort_reason    = sprintf('GEOFENCE_BREACH (R=%.1fm, Alt=%.1fm)', radial_dist, alt_m);
        safe_cmd.request_rtl          = true;
        return;
    end

    % Cegah menabrak tanah jika tidak sedang meminta LAND
    if (~raw_cmd.request_land) && (alt_m < cfg.safety.min_alt_m) && (vz > 0)
        vz = 0.0; % NED: vz positif = turun -> tahan di 0
    end
    if (alt_m >= (cfg.safety.max_alt_m - 0.5)) && (vz < 0)
        vz = 0.0; % NED: vz negatif = naik -> tahan di 0
    end

    %% 7. SAFETY INTERLOCK PAYLOAD DROPPER (Hanya boleh lepas di dekat Dropzone)
    dist_drop_xy = hypot(pos(1) - cfg.mission.dropzone_ned(1), ...
                         pos(2) - cfg.mission.dropzone_ned(2));
    allow_drop = raw_cmd.drop_trigger && (dist_drop_xy <= cfg.dropper.safe_drop_radius);

    safe_cmd.vx           = vx;
    safe_cmd.vy           = vy;
    safe_cmd.vz           = vz;
    safe_cmd.yaw_rate     = yr;
    safe_cmd.drop_trigger = allow_drop;
    safe_cmd.request_land = logical(raw_cmd.request_land);
    safe_cmd.request_rtl  = false;
end

function val = sanitize_scalar(x)
    if isempty(x) || ~isnumeric(x) || ~isfinite(x(1))
        val = 0.0;
    else
        val = double(x(1));
    end
end
