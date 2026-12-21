function [ekf, est] = vtol_ekf_bumpless(ekf, meas, P, dt, enableBumpless)
%VTOL_EKF_BUMPLESS EKF Indoor (Optical Flow+LiDAR) <-> Outdoor (GPS) dengan
%   Hysteresis + Bumpless Offset Alignment (nol lonjakan posisi saat keluar lorong).

    arguments
        ekf
        meas
        P
        dt (1,1) double
        enableBumpless (1,1) logical = true
    end

    phi = meas.eul_zyx(1); th = meas.eul_zyx(2); psi = meas.eul_zyx(3);
    cph = cos(phi); sph = sin(phi);
    cth = cos(th);  sth = sin(th);
    cps = cos(psi); sps = sin(psi);
    R = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
         cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
         -sth,    sph*cth,               cph*cth];

    acc_ned = R * meas.acc_body(:) + [0; 0; P.g];
    F = eye(6);
    F(1:3, 4:6) = eye(3) * dt;
    ekf.x(1:3) = ekf.x(1:3) + ekf.x(4:6) * dt + 0.5 * acc_ned * dt^2;
    ekf.x(4:6) = ekf.x(4:6) + acc_ned * dt;
    ekf.P = F * ekf.P * F' + ekf.Q;

    % Hysteresis Switching
    gps_good = (meas.gps_fix >= 3) && (meas.gps_sats >= P.gps_sats_min) && (meas.gps_hdop <= P.gps_hdop_max);
    gps_poor = (meas.gps_fix < 3)  || (meas.gps_sats <= 6);

    if ekf.mode == 0 % 0 = INDOOR_FLOW
        if gps_good
            ekf.hyst_cnt = ekf.hyst_cnt + 1;
            if ekf.hyst_cnt >= 10
                if enableBumpless
                    ekf.gps_offset_xy = meas.gps_pos_xy(:) - ekf.x(1:2);
                else
                    ekf.gps_offset_xy = [0; 0];
                end
                ekf.mode = 1; % 1 = OUTDOOR_GPS
                ekf.hyst_cnt = 0;
            end
        else
            ekf.hyst_cnt = 0;
        end
    else
        if gps_poor
            ekf.hyst_cnt = ekf.hyst_cnt + 1;
            if ekf.hyst_cnt >= 10
                ekf.mode = 0;
                ekf.hyst_cnt = 0;
            end
        else
            ekf.hyst_cnt = 0;
        end
    end

    % Update Z (LiDAR tilt-compensated)
    if meas.lidar_range >= P.lidar_min && meas.lidar_range <= P.lidar_max && abs(phi) < deg2rad(30) && abs(th) < deg2rad(30)
        z_m = -meas.lidar_range * cph * cth;
        R_z = 0.015^2;
    else
        z_m = meas.baro_z_ned;
        R_z = 0.25^2;
    end
    H_z = [0, 0, 1, 0, 0, 0];
    K_z = (ekf.P * H_z') / (H_z * ekf.P * H_z' + R_z);
    ekf.x = ekf.x + K_z * (z_m - H_z * ekf.x);
    ekf.P = (eye(6) - K_z * H_z) * ekf.P;

    % Update XY
    if ekf.mode == 0
        if meas.flow_quality >= P.flow_q_min
            v_xy = [cps, -sps; sps, cps] * meas.flow_vel_body_xy(:);
            H_v = [0,0,0,1,0,0; 0,0,0,0,1,0];
            K_v = (ekf.P * H_v') / (H_v * ekf.P * H_v' + eye(2) * 0.08^2);
            ekf.x = ekf.x + K_v * (v_xy - H_v * ekf.x);
            ekf.P = (eye(6) - K_v * H_v) * ekf.P;
        end
    else
        H_g = [1,0,0,0,0,0; 0,1,0,0,0,0; 0,0,0,1,0,0; 0,0,0,0,1,0];
        R_g = diag([0.35^2, 0.35^2, 0.12^2, 0.12^2]);
        z_g = [meas.gps_pos_xy(:) - ekf.gps_offset_xy; meas.gps_vel_xy(:)];
        K_g = (ekf.P * H_g') / (H_g * ekf.P * H_g' + R_g);
        ekf.x = ekf.x + K_g * (z_g - H_g * ekf.x);
        ekf.P = (eye(6) - K_g * H_g) * ekf.P;
    end

    est = struct("pos_ned", ekf.x(1:3), "vel_ned", ekf.x(4:6), ...
                 "eul_zyx", meas.eul_zyx(:), "omega_body", meas.omega_body(:), ...
                 "ekf_mode", ekf.mode);
end
