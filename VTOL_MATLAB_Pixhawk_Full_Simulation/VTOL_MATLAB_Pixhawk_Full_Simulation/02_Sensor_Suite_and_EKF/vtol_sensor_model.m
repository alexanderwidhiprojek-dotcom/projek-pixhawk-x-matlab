function meas = vtol_sensor_model(x, acc_true_ned, gps_bias_xy, P)
%VTOL_SENSOR_MODEL Mensimulasikan sensor suite lengkap VTOL berbasis posisi di arena:
%   - Indoor (X <= 8.0m): GPS mati/multipath, Optical Flow & LiDAR aktif.
%   - Outdoor (X > 8.0m): GPS 3D Fix (13-14 sat, HDOP 1.1) aktif dengan bias origin.

    phi = x(7); th = x(8); psi = x(9);
    cph = cos(phi); sph = sin(phi);
    cth = cos(th);  sth = sin(th);
    cps = cos(psi); sps = sin(psi);
    R = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
         cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
         -sth,    sph*cth,               cph*cth];

    meas = struct();
    meas.eul_zyx    = x(7:9)   + 0.002 * randn(3, 1);
    meas.omega_body = x(10:12) + 0.004 * randn(3, 1);
    meas.acc_body   = R' * (acc_true_ned(:) - [0; 0; P.g]) + 0.04 * randn(3, 1);

    % LiDAR downward dengan kompensasi sudut tilt
    alt_true = max(0.02, -x(3));
    meas.lidar_range = max(0.05, alt_true / max(cph * cth, 0.45) + 0.01 * randn());
    meas.baro_z_ned  = x(3) + 0.14 * randn();

    % Optical Flow body-frame velocity
    vel_b = R' * x(4:6);
    meas.flow_vel_body_xy = vel_b(1:2) + 0.025 * randn(2, 1);
    if alt_true >= 0.15 && alt_true <= 6.0
        meas.flow_quality = uint8(190);
    else
        meas.flow_quality = uint8(40);
    end

    % GPS berdasarkan zona geometri arena (Indoor + Lorong X <= 8.0m -> No GPS)
    if x(1) > P.arena.tunnel_x(2)
        meas.gps_fix  = uint8(3);
        meas.gps_sats = uint8(13);
        meas.gps_hdop = 1.1;
    else
        meas.gps_fix  = uint8(1);
        meas.gps_sats = uint8(3);
        meas.gps_hdop = 9.9;
    end
    meas.gps_pos_xy = x(1:2) + gps_bias_xy(:) + 0.12 * randn(2, 1);
    meas.gps_vel_xy = x(4:5) + 0.04 * randn(2, 1);
end
