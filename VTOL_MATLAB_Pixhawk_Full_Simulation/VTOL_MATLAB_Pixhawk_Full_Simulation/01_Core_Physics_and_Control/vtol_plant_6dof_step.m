function [x_next, f_act_next, acc_true_ned, batt_next] = vtol_plant_6dof_step( ...
    x, f_act, f_cmd, m_now, wind_force_ned, batt, P, dt)
%VTOL_PLANT_6DOF_STEP Integrasi dinamika 6-DOF + lag motor + model baterai LiPo.

    % 1) Lag motor/ESC orde-1
    alpha = dt / (P.tau_mot + dt);
    f_act_next = f_act + alpha * (f_cmd(:) - f_act);

    % 2) Wrench dari 4 rotor Quad-X
    d = P.arm_L * sqrt(2) / 2;
    k = P.k_tau;
    B = [ 1,  1,  1,  1;
         -d,  d,  d, -d;
          d, -d,  d, -d;
          k,  k, -k, -k];
    w = B * f_act_next;
    T = w(1);
    tau_b = w(2:4);

    % 3) Rotasi Body -> NED
    phi = x(7); th = x(8); psi = x(9);
    cph = cos(phi); sph = sin(phi);
    cth = cos(th);  sth = sin(th);
    cps = cos(psi); sps = sin(psi);
    R = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
         cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
         -sth,    sph*cth,               cph*cth];

    % 4) Translasi + Angin + Gravitasi
    vel = x(4:6);
    acc_true_ned = (R * [0; 0; -T] - P.c_drag * vel + wind_force_ned(:)) / m_now + [0; 0; P.g];

    % 5) Rotasi Euler
    om = x(10:12);
    om_dot = P.J \ (tau_b - cross(om, P.J * om));

    tan_th = tan(th);
    sec_th = 1 / max(abs(cth), 0.1);
    T_eul = [1, sph*tan_th, cph*tan_th;
             0, cph,       -sph;
             0, sph*sec_th, cph*sec_th];
    eul_dot = T_eul * om;

    vel_next = vel + acc_true_ned * dt;
    pos_next = x(1:3) + vel_next * dt;
    om_next  = om + om_dot * dt;
    eul_next = x(7:9) + eul_dot * dt;
    eul_next(3) = atan2(sin(eul_next(3)), cos(eul_next(3)));

    if pos_next(3) > 0
        pos_next(3) = 0;
        if vel_next(3) > 0
            vel_next(3) = 0;
        end
    end
    x_next = [pos_next; vel_next; eul_next; om_next];

    % 6) Model Arus & Voltage Sag Baterai 4S LiPo
    curr_A = P.curr_base + P.curr_k * sum(max(f_act_next, 0) .^ 1.5);
    batt_next = batt;
    batt_next.used_Ah = batt.used_Ah + curr_A * (dt / 3600.0);
    soc = max(0.0, 1.0 - batt_next.used_Ah / P.batt_cap_Ah);
    v_oc = 14.0 + 2.4 * soc;
    batt_next.volt_V = v_oc - curr_A * P.batt_rint;
    batt_next.curr_A = curr_A;
    batt_next.soc_pct = soc * 100.0;
end
