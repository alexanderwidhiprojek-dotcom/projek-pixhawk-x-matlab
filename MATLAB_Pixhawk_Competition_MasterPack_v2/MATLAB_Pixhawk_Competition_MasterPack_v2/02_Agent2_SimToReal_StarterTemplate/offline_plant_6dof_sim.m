function plant_next = offline_plant_6dof_sim(plant_state, safe_cmd, cfg, dt)
% OFFLINE_PLANT_6DOF_SIM  Model plant quadcopter inner-loop terstabilisasi (NED).
%   Digunakan untuk MODE = 'OFFLINE_6DOF' agar peserta bisa memverifikasi
%   algoritma secara cepat di MATLAB sebelum menjalankan ArduCopter SITL.

    pos = plant_state.pos_ned(:);
    vel = plant_state.vel_ned(:);
    yaw = plant_state.yaw;

    % Dinamika tracking kecepatan orde-1 (merepresentasikan inner-loop ArduCopter GUIDED)
    wind = cfg.plant.wind_ned_mps(:);
    ax = (safe_cmd.vx + wind(1) - vel(1)) / cfg.plant.tau_vel_xy;
    ay = (safe_cmd.vy + wind(2) - vel(2)) / cfg.plant.tau_vel_xy;
    az = (safe_cmd.vz + wind(3) - vel(3)) / cfg.plant.tau_vel_z;

    vel_next = vel + [ax; ay; az] * dt;
    pos_next = pos + vel_next * dt;

    % Kontak tanah (z_ned tidak boleh > 0)
    if pos_next(3) > 0.0
        pos_next(3) = 0.0;
        vel_next(3) = min(vel_next(3), 0.0);
    end

    yaw_next = wrapToPi_local(yaw + safe_cmd.yaw_rate * dt);

    plant_next             = plant_state;
    plant_next.pos_ned     = pos_next;
    plant_next.vel_ned     = vel_next;
    plant_next.yaw         = yaw_next;
    plant_next.batt_volt_v = max(14.0, plant_state.batt_volt_v - 0.008 * dt);
end

function ang = wrapToPi_local(ang)
    ang = mod(ang + pi, 2*pi) - pi;
end
