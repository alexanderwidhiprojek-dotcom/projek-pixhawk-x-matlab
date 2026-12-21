function [f_motor, pwm_out, saturated] = vtol_allocator_quadx(u_wrench, P)
%VTOL_ALLOCATOR_QUADX Control Allocation Quad-X dengan desaturasi prioritas momen.
%   u_wrench = [T_total; tau_roll; tau_pitch; tau_yaw]

    d = P.arm_L * sqrt(2) / 2;
    k = P.k_tau;
    B = [ 1,  1,  1,  1;
         -d,  d,  d, -d;
          d, -d,  d, -d;
          k,  k, -k, -k];

    f_raw = B \ u_wrench(:);
    saturated = false;

    f_span  = max(f_raw) - min(f_raw);
    f_allow = P.f_max - P.f_min;

    if f_span > f_allow
        f_mean = mean(f_raw);
        f_adj  = f_mean + (f_raw - f_mean) * (f_allow / f_span);
        saturated = true;
    else
        f_adj = f_raw;
    end

    if max(f_adj) > P.f_max
        f_adj = f_adj - (max(f_adj) - P.f_max);
        saturated = true;
    end
    if min(f_adj) < P.f_min
        f_adj = f_adj + (P.f_min - min(f_adj));
        saturated = true;
    end

    f_motor = min(max(f_adj, P.f_min), P.f_max);
    norm_f  = (f_motor - P.f_min) / max(P.f_max - P.f_min, 1e-6);
    pwm_out = P.pwm_min + sqrt(max(norm_f, 0)) * (P.pwm_max - P.pwm_min);
end
