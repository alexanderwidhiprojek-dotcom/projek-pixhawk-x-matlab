function [u_wrench, cs] = vtol_controller_lpf(ref_pos, ref_yaw, est, cs, P, runOuter, useLPF)
%VTOL_CONTROLLER_LPF Cascaded VTOL Controller dengan Low-Pass Filter lengkap
%   (outer velocity/D-term LPF 8 Hz + inner gyro 30 Hz & D-term 18 Hz) untuk
%   menekan PWM chatter frekuensi tinggi secara signifikan.

    % --- 1. OUTER LOOP (50 Hz) ---
    if runOuter
        alpha_v = (2 * pi * P.vel_fc * P.dt_outer) / (1 + 2 * pi * P.vel_fc * P.dt_outer);
        if useLPF
            cs.vel_filt = cs.vel_filt + alpha_v * (est.vel_ned(:) - cs.vel_filt);
            vel_use = cs.vel_filt;
        else
            vel_use = est.vel_ned(:);
        end

        pos_err = ref_pos(:) - est.pos_ned(:);
        vel_sp  = max(min(P.kp_pos .* pos_err, P.v_max), -P.v_max);
        vel_err = vel_sp - vel_use;

        cs.int_vel = cs.int_vel + vel_err * P.dt_outer;
        cs.int_vel = max(min(cs.int_vel, [2.0; 2.0; 6.5]), [-2.0; -2.0; -6.5]);

        dvel_raw = (vel_use - cs.prev_vel) / P.dt_outer;
        cs.prev_vel = vel_use;
        if useLPF
            cs.dvel_filt = cs.dvel_filt + alpha_v * (dvel_raw - cs.dvel_filt);
            dvel_use = cs.dvel_filt;
        else
            dvel_use = dvel_raw;
        end

        a_cmd = P.kp_vel .* vel_err + P.ki_vel .* cs.int_vel - P.kd_vel .* dvel_use;
        a_cmd = max(min(a_cmd, P.a_max), -P.a_max);

        az_net = max(P.g - a_cmd(3), 0.25 * P.g);
        psi = est.eul_zyx(3);
        cpsi = cos(psi); spsi = sin(psi);
        ax_b =  cpsi * a_cmd(1) + spsi * a_cmd(2);
        ay_b = -spsi * a_cmd(1) + cpsi * a_cmd(2);

        pitch_des = max(min(atan2(-ax_b, az_net), P.tilt_max), -P.tilt_max);
        roll_des  = max(min(atan2(ay_b * cos(pitch_des), az_net), P.tilt_max), -P.tilt_max);

        T_des = P.m0 * az_net / max(cos(roll_des) * cos(pitch_des), 0.5);
        cs.T_des   = max(min(T_des, 4 * P.f_max), 4 * P.f_min);
        cs.att_des = [roll_des; pitch_des; ref_yaw];
    end

    % --- 2. INNER LOOP (250 Hz) ---
    alpha_g = (2 * pi * P.gyro_fc * P.dt_inner) / (1 + 2 * pi * P.gyro_fc * P.dt_inner);
    if useLPF
        cs.omega_filt = cs.omega_filt + alpha_g * (est.omega_body(:) - cs.omega_filt);
        om_use = cs.omega_filt;
        cs.T_smooth = cs.T_smooth + 0.20 * (cs.T_des - cs.T_smooth);
        T_use = cs.T_smooth;
    else
        om_use = est.omega_body(:);
        T_use  = cs.T_des;
    end

    att_err = cs.att_des - est.eul_zyx(:);
    att_err(3) = atan2(sin(att_err(3)), cos(att_err(3)));

    rate_sp  = max(min(P.kp_att .* att_err, P.rate_max), -P.rate_max);
    rate_err = rate_sp - om_use;

    cs.int_rate = cs.int_rate + rate_err * P.dt_inner;
    cs.int_rate = max(min(cs.int_rate, [0.8; 0.8; 0.5]), [-0.8; -0.8; -0.5]);

    d_omega_raw = (om_use - cs.prev_omega) / P.dt_inner;
    cs.prev_omega = om_use;

    if useLPF
        alpha_d = (2 * pi * P.d_lpf_fc * P.dt_inner) / (1 + 2 * pi * P.d_lpf_fc * P.dt_inner);
        cs.d_omega_filt = cs.d_omega_filt + alpha_d * (d_omega_raw - cs.d_omega_filt);
        d_use = cs.d_omega_filt;
    else
        d_use = d_omega_raw;
    end

    tau_cmd = P.kp_rate .* rate_err + P.ki_rate .* cs.int_rate - P.kd_rate .* d_use;
    u_wrench = [T_use; tau_cmd(:)];
end
