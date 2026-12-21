%% SIM_VTOL_3D_ARENA
% Simulasi 3D Closed-Loop 6-DOF Lengkap Arena KRTI VTOL di MATLAB R2025b:
%   Fase 1: Takeoff Indoor (Optical Flow + LiDAR, Non-GPS)
%   Fase 2: Approach & Pick-Up Payload (+0.5 kg) di (2.5, -1.0)
%   Fase 3: Align & Keluar Lorong (X = 5..8 m, lebar 2.4 m, tinggi 2.6 m)
%   Fase 4: Transisi EKF Bumpless -> Outdoor GPS + Gangguan Angin Lateral 1.8 N
%   Fase 5: Visual Servoing Kamera Bawah di Dropzone (14.0, 2.0) & Drop Parabolik
%   Fase 6: Kembali ke Landing Pad (11.0, -1.5) & Mendarat Penuh ke Alt = 0 m
clear; clc; close all;

thisDir = fileparts(mfilename('fullpath'));
rootDir = fileparts(thisDir);
addpath(fullfile(rootDir, '01_Core_Physics_and_Control'));
addpath(fullfile(rootDir, '02_Sensor_Suite_and_EKF'));

P = vtol_sim_params();
ENABLE_ANIMATION = true;
USE_LPF          = true;
USE_BUMPLESS_EKF = true;

dt = P.dt_inner;
T_max = 42.0;
N = round(T_max / dt);
outerDiv = round(P.dt_outer / dt);

x = zeros(12, 1);
f_act = ones(4, 1) * (P.m0 * P.g / 4);
acc_true = zeros(3, 1);
batt = struct("used_Ah", 0.0, "volt_V", P.batt_v0, "curr_A", P.curr_base, "soc_pct", 100.0);

ekf = struct("x", zeros(6,1), "P", diag([0.2,0.2,0.05,0.2,0.2,0.1]), ...
             "Q", diag([1e-5,1e-5,1e-5,4e-3,4e-3,4e-3]), "mode", 0, ...
             "hyst_cnt", 0, "gps_offset_xy", [0;0]);

cs = struct("int_vel", zeros(3,1), "prev_vel", zeros(3,1), "vel_filt", zeros(3,1), ...
            "dvel_filt", zeros(3,1), "int_rate", zeros(3,1), "prev_omega", zeros(3,1), ...
            "omega_filt", zeros(3,1), "d_omega_filt", zeros(3,1), ...
            "T_des", P.m0*P.g, "T_smooth", P.m0*P.g, "att_des", zeros(3,1));

pay_state = 0; % 0=indoor, 1=gripped, 2=freefall, 3=landed
pay_pos = [P.arena.pickup_xy; 0.0];
pay_vel = zeros(3, 1);

phase = 1;
phaseTimer = 0.0;
gps_bias_xy = [1.8; -1.2];
rng(42);

log_t = zeros(N,1); log_pos = zeros(N,3); log_ref = zeros(N,3);
log_eul = zeros(N,3); log_pwm = zeros(N,4); log_ekf = zeros(N,1);
log_vbat = zeros(N,1); log_pay = zeros(N,3);
lastK = N;

for k = 1:N
    t = (k - 1) * dt;
    phaseTimer = phaseTimer + dt;

    % Sensor -> EKF (estimasi state yang benar-benar diketahui drone)
    meas = vtol_sensor_model(x, acc_true, gps_bias_xy, P);
    [ekf, est] = vtol_ekf_bumpless(ekf, meas, P, dt, USE_BUMPLESS_EKF);

    % --- Guidance State Machine (berbasis est.pos_ned + kamera bawah di Dropzone) ---
    switch phase
        case 1 % Takeoff Indoor
            ref_pos = [0.0; 0.0; -1.5];
            if norm(est.pos_ned - ref_pos) < 0.15 && phaseTimer > 2.2
                phase = 2; phaseTimer = 0;
            end
        case 2 % Menuju di atas objek Pick-Up
            ref_pos = [P.arena.pickup_xy; -1.5];
            if norm(est.pos_ned - ref_pos) < 0.18 && phaseTimer > 2.0
                phase = 3; phaseTimer = 0;
            end
        case 3 % Turun & Jepit Payload (+0.5 kg)
            ref_pos = [P.arena.pickup_xy; -0.45];
            if abs(est.pos_ned(3) - ref_pos(3)) < 0.10 && phaseTimer > 1.8
                pay_state = 1;
                phase = 4; phaseTimer = 0;
            end
        case 4 % Naik & Sejajarkan ke Mulut Lorong
            ref_pos = [4.2; 0.0; -1.4];
            if norm(est.pos_ned - ref_pos) < 0.25 && phaseTimer > 2.0
                phase = 5; phaseTimer = 0;
            end
        case 5 % Lewati Lorong Menuju Outdoor
            ref_pos = [9.2; 0.0; -1.4];
            if norm(est.pos_ned - ref_pos) < 0.30 && phaseTimer > 2.5
                phase = 6; phaseTimer = 0;
            end
        case 6 % Menuju Dropzone + Visual Servoing Kamera Bawah
            cam_dist = norm(P.arena.drop_xy - x(1:2));
            if cam_dist < 2.0
                % Kamera bawah mengukur error relatif langsung terhadap target dropzone (noise 2 cm)
                cam_err_xy = (P.arena.drop_xy - x(1:2)) + 0.02 * randn(2, 1);
                ref_pos = [est.pos_ned(1:2) + cam_err_xy; -2.4];
            else
                ref_pos = [P.arena.drop_xy; -2.4];
            end
            if cam_dist < 0.15 && abs(-est.pos_ned(3) - 2.4) < 0.15 && norm(est.vel_ned) < 0.25 && phaseTimer > 2.5
                pay_state = 2; % Lepas payload (jatuh bebas parabolik)
                pay_pos = x(1:3) + [0; 0; 0.15];
                pay_vel = x(4:6);
                phase = 7; phaseTimer = 0;
            end
        case 7 % Menuju Landing Pad Outdoor
            ref_pos = [P.arena.land_xy; -1.8];
            if norm(est.pos_ned - ref_pos) < 0.25 && phaseTimer > 2.2
                phase = 8; phaseTimer = 0;
            end
        case 8 % Mendarat Terkendali
            ref_pos = [P.arena.land_xy; -0.02];
            if -x(3) < 0.06 && phaseTimer > 2.5
                lastK = k;
                log_t(k) = t; log_pos(k,:) = x(1:3)'; log_ref(k,:) = ref_pos';
                log_eul(k,:) = rad2deg(x(7:9)'); log_pwm(k,:) = pwm_out';
                log_ekf(k) = ekf.mode; log_vbat(k) = batt.volt_V; log_pay(k,:) = pay_pos';
                break;
            end
    end

    m_now = P.m0 + double(pay_state == 1) * P.m_pay;
    if x(1) > P.arena.tunnel_x(2)
        wind_ned = [0.0; 1.8 * (0.7 + 0.3*sin(0.8*t)); 0.0];
    else
        wind_ned = zeros(3, 1);
    end

    runOuter = (mod(k - 1, outerDiv) == 0);
    [u_wrench, cs] = vtol_controller_lpf(ref_pos, 0.0, est, cs, P, runOuter, USE_LPF);
    [f_cmd, pwm_out, ~] = vtol_allocator_quadx(u_wrench, P);
    [x, f_act, acc_true, batt] = vtol_plant_6dof_step(x, f_act, f_cmd, m_now, wind_ned, batt, P, dt);

    if pay_state == 1
        pay_pos = x(1:3) + [0; 0; 0.15];
        pay_vel = x(4:6);
    elseif pay_state == 2
        pay_acc = [0; 0; P.g] - 0.15 * pay_vel;
        pay_vel = pay_vel + pay_acc * dt;
        pay_pos = pay_pos + pay_vel * dt;
        if pay_pos(3) >= 0
            pay_pos(3) = 0; pay_vel = zeros(3, 1); pay_state = 3;
        end
    end

    log_t(k) = t; log_pos(k,:) = x(1:3)'; log_ref(k,:) = ref_pos';
    log_eul(k,:) = rad2deg(x(7:9)'); log_pwm(k,:) = pwm_out';
    log_ekf(k) = ekf.mode; log_vbat(k) = batt.volt_V; log_pay(k,:) = pay_pos';
end

log_t = log_t(1:lastK); log_pos = log_pos(1:lastK,:); log_ref = log_ref(1:lastK,:);
log_eul = log_eul(1:lastK,:); log_pwm = log_pwm(1:lastK,:);
log_ekf = log_ekf(1:lastK); log_vbat = log_vbat(1:lastK); log_pay = log_pay(1:lastK,:);

drop_err = norm(pay_pos(1:2) - P.arena.drop_xy);
fprintf("=== MISI 3D ARENA KRTI VTOL SELESAI PENUH (t = %.2f s, Alt Akhir = %.2f m) ===\n", ...
    log_t(end), -log_pos(end, 3));
fprintf("  - Akurasi Jatuh Payload ke Pusat Dropzone : %.3f m (Target R = %.2f m)\n", drop_err, P.arena.drop_rad);
fprintf("  - Tegangan Baterai Akhir                  : %.2f V (Sisa %.1f%%)\n", batt.volt_V, batt.soc_pct);
fprintf("  - Chatter dPWM Motor 1 (std)              : %.2f us\n", std(diff(log_pwm(:,1))));

fig = figure("Name", "Simulasi 3D Arena KRTI VTOL", "Color", "w", "Position", [80, 60, 1200, 680]);
ax = axes(fig); hold(ax, "on"); grid(ax, "on"); view(ax, [-45, 25]);
xlabel(ax, "X Maju (m)"); ylabel(ax, "Y Lateral (m)"); zlabel(ax, "Ketinggian (m)");
title(ax, sprintf("Lintasan 3D KRTI VTOL | Drop Error = %.3f m | Durasi = %.1f s", drop_err, log_t(end)));

draw_wire_box(ax, P.arena.indoor_x, P.arena.indoor_y, [0, P.arena.indoor_h], [0.2 0.4 0.8], 0.10);
draw_wire_box(ax, P.arena.tunnel_x, P.arena.tunnel_y, [0, P.arena.tunnel_h], [0.85 0.45 0.1], 0.20);

th_c = linspace(0, 2*pi, 40);
plot3(ax, P.arena.pickup_xy(1) + 0.3*cos(th_c), P.arena.pickup_xy(2) + 0.3*sin(th_c), zeros(size(th_c)), 'r-', 'LineWidth', 2);
plot3(ax, P.arena.drop_xy(1)   + P.arena.drop_rad*cos(th_c), P.arena.drop_xy(2) + P.arena.drop_rad*sin(th_c), zeros(size(th_c)), 'g-', 'LineWidth', 2.5);
plot3(ax, P.arena.land_xy(1)   + 0.4*cos(th_c), P.arena.land_xy(2) + 0.4*sin(th_c), zeros(size(th_c)), 'b-', 'LineWidth', 2);

plot3(ax, log_pos(:,1), log_pos(:,2), -log_pos(:,3), 'b-', 'LineWidth', 1.6);
plot3(ax, pay_pos(1), pay_pos(2), 0.05, 'mo', 'MarkerSize', 9, 'MarkerFaceColor', 'm');

if ENABLE_ANIMATION
    hDrone = plot3(ax, log_pos(1,1), log_pos(1,2), -log_pos(1,3), 'ko', 'MarkerSize', 9, 'MarkerFaceColor', 'k');
    hLidar = plot3(ax, [0 0], [0 0], [0 0], 'c--', 'LineWidth', 1.2);
    hPay   = plot3(ax, log_pay(1,1), log_pay(1,2), -log_pay(1,3), 'ms', 'MarkerSize', 7, 'MarkerFaceColor', 'm');
    for k = 1:40:numel(log_t)
        set(hDrone, 'XData', log_pos(k,1), 'YData', log_pos(k,2), 'ZData', -log_pos(k,3));
        set(hLidar, 'XData', [log_pos(k,1) log_pos(k,1)], 'YData', [log_pos(k,2) log_pos(k,2)], 'ZData', [-log_pos(k,3) 0]);
        set(hPay,   'XData', log_pay(k,1), 'YData', log_pay(k,2), 'ZData', -log_pay(k,3));
        drawnow limitrate;
    end
end

function draw_wire_box(ax, xr, yr, zr, col, alphaVal)
    V = [xr(1) yr(1) zr(1); xr(2) yr(1) zr(1); xr(2) yr(2) zr(1); xr(1) yr(2) zr(1);
         xr(1) yr(1) zr(2); xr(2) yr(1) zr(2); xr(2) yr(2) zr(2); xr(1) yr(2) zr(2)];
    F = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'FaceAlpha', alphaVal, 'EdgeColor', col, 'LineWidth', 1.0);
end
