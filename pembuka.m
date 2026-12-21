%% Tes Koneksi Pixhawk 2.4.8 ke MATLAB R2025b via MAVLink
% Prasyarat:
% 1. Pixhawk 2.4.8 sudah terisi firmware (ArduCopter / PX4).
% 2. Tutup Mission Planner / QGroundControl agar port COM tidak bentrok.
% 3. UAV Toolbox sudah terinstall di MATLAB.

clear; clc;

%% 1. Cek port serial yang tersedia
disp("Port serial yang terdeteksi:");
disp(serialportlist("available"));

% GANTI sesuai port Pixhawk di Device Manager / output di atas:
portName = "COM13";
baudRate = 115200; % Pakai 115200 untuk kabel USB, atau 57600 untuk radio telemetri

%% 2. Inisialisasi MAVLink client
dialect = mavlinkdialect("common.xml");
gcs = mavlinkio(dialect);

% Connect ke port serial Pixhawk
connect(gcs, "Serial", SerialPort=portName, BaudRate=baudRate);
disp("Terhubung ke " + portName + ". Menunggu heartbeat dari Pixhawk...");

% Tunggu sebentar lalu cek client yang terdeteksi
pause(2);
clients = listClients(gcs);
disp(clients);

if isempty(clients)
    disconnect(gcs);
    error("Belum ada heartbeat dari Pixhawk. Cek kabel USB, port COM, atau baud rate.");
end

% Ambil SystemID & ComponentID Pixhawk (umumnya SystemID=1, ComponentID=1)
uav = mavlinkclient(gcs, clients.SystemID(1), clients.ComponentID(1));

%% 3. Baca data HEARTBEAT dan ATTITUDE (roll, pitch, yaw)
hbSub  = mavlinksub(gcs, uav, "HEARTBEAT");
attSub = mavlinksub(gcs, uav, "ATTITUDE");

disp("Membaca data attitude selama 10 detik (gerakkan Pixhawk untuk tes)...");
for i = 1:20
    attMsg = latestmsgs(attSub, 1);
    if ~isempty(attMsg)
        p = attMsg(1).Payload;
        fprintf("[%02d] Roll: %6.2f deg | Pitch: %6.2f deg | Yaw: %6.2f deg\n", ...
            i, rad2deg(p.roll), rad2deg(p.pitch), rad2deg(p.yaw));
    else
        fprintf("[%02d] Menunggu pesan ATTITUDE...\n", i);
    end
    pause(0.5);
end

%% 4. Putus koneksi dengan rapi
disconnect(gcs);