%% RUN_SITL_LIVE_BRIDGE
% Menjalankan kendali misi outer-loop MATLAB secara LIVE melawan simulator 6-DOF
% MAVLink v2 ('python mock_vtol_6dof_sitl.py') ATAU ArduPilot SITL/Pixhawk asli.
clear; clc;

thisDir = fileparts(mfilename('fullpath'));
rootDir = fileparts(thisDir);
addpath(fullfile(rootDir, '01_Core_Physics_and_Control'));
addpath(fullfile(rootDir, '02_Sensor_Suite_and_EKF'));

P = vtol_sim_params();
hal = PixhawkHAL("UDP", LocalPort=14550, RemoteHost="127.0.0.1", RemotePort=14551);
cleanupObj = onCleanup(@() hal.close()); %#ok<NASGU>

fprintf("[SITL] Menunggu HEARTBEAT dari mock_vtol_6dof_sitl.py...\n");
tW = tic;
while hal.State.hbCount == 0 && toc(tW) < 5
    hal.update(); pause(0.05);
end
assert(hal.State.hbCount > 0, "Tidak ada HEARTBEAT. Jalankan python mock_vtol_6dof_sitl.py dulu.");

% 1) Set Mode GUIDED (4), ARM, dan Takeoff ke 1.5 m
hal.sendCommand(176, 1, 4, 0); pause(0.2);
hal.sendCommand(400, 1, 0, 0); pause(0.2);
hal.sendCommand(22,  0, 0, 1.5);
fprintf("[SITL] ARM & Takeoff ke 1.5 m dikirim.\n");

% 2) Pantau naik + terbang maju keluar lorong + jepit gripper + mendarat
t0 = tic;
while toc(t0) < 10.0
    hal.update();
    st = hal.State;
    if ~isnan(st.rc_ch(5)) && st.rc_ch(5) < P.rc_auto_min
        fprintf("[OVERRIDE] Pilot RC CH5 aktif! Berhenti.\n");
        break;
    end
    if toc(t0) > 2.5 && toc(t0) < 7.5
        hal.sendVelocityBodyNED(1.8, 0.0, 0.0, 0.0);
        if abs(toc(t0) - 3.0) < 0.1
            hal.sendCommand(183, 9, 1900, 0); % Gripper Grab
        end
    end
    fprintf("[t=%4.1fs] Alt(LiDAR)=%.2fm | GPS Fix=%d(%2dsat) | Batt=%.2fV | Armed=%d\n", ...
        toc(t0), st.lidar_range, st.gps_fix, st.gps_sats, st.batt_v, st.armed);
    pause(0.2);
end

hal.sendCommand(21, 0, 0, 0); % LAND
fprintf("[SITL] Perintah LAND dikirim.\n");
