%% Tes Koneksi Pixhawk 2.4.8 ke MATLAB R2025b via serialport + MAVLink
% Catatan: Di MATLAB R2025b, mavlinkio/connect hanya mendukung "UDP",
% jadi koneksi langsung ke kabel USB/COM memakai serialport() + deserializemsg().
%
% Prasyarat:
% 1. Pixhawk 2.4.8 sudah terisi firmware (ArduCopter / PX4).
% 2. Tutup Mission Planner / QGroundControl agar COM13 tidak bentrok.

clear; clc;

%% 1. Cek dan buka port serial Pixhawk
disp("Port serial yang terdeteksi:");
disp(serialportlist("available"));

portName = "COM13";   % Sesuaikan dengan port Pixhawk kamu
baudRate = 115200;    % 115200 untuk kabel USB, 57600 untuk radio telemetri

s = serialport(portName, baudRate);
cleanupObj = onCleanup(@() delete(s)); % Otomatis tutup COM13 jika berhenti/error
flush(s);
disp("Terhubung ke " + portName + " (baud " + baudRate + ").");

%% 2. Inisialisasi MAVLink dialect (ArduPilot)
dialect = mavlinkdialect("ardupilotmega.xml");

% Minta ArduPilot mengirim stream data (ATTITUDE, dll.) pada 4 Hz
try
    reqMsg = createmsg(dialect, 66); % REQUEST_DATA_STREAM
    reqMsg.Payload.target_system = uint8(1);
    reqMsg.Payload.target_component = uint8(1);
    reqMsg.Payload.req_stream_id = uint8(0); % 0 = MAV_DATA_STREAM_ALL
    reqMsg.Payload.req_message_rate = uint16(4);
    reqMsg.Payload.start_stop = uint8(1);
    write(s, serializemsg(dialect, reqMsg), "uint8");
catch
    % Abaikan jika format dialect berbeda; tetap lanjut baca data masuk
end

%% 3. Baca data MAVLink selama 10 detik
disp("Membaca data dari Pixhawk selama 10 detik (coba miringkan Pixhawk)...");
hbCount = 0;
attCount = 0;

tStart = tic;
while toc(tStart) < 10
    nBytes = s.NumBytesAvailable;
    if nBytes > 0
        raw = uint8(read(s, nBytes, "uint8"));
        try
            [msgs, ~] = deserializemsg(dialect, raw, OutputAllMessage=true);
        catch
            msgs = [];
        end

        for k = 1:numel(msgs)
            id = msgs(k).MsgID;
            if id == 0 % HEARTBEAT
                hbCount = hbCount + 1;
                if hbCount == 1
                    disp("-> HEARTBEAT diterima! Pixhawk aktif berkomunikasi.");
                end
            elseif id == 30 % ATTITUDE
                attCount = attCount + 1;
                p = msgs(k).Payload;
                fprintf("[ATT #%03d] Roll: %6.2f deg | Pitch: %6.2f deg | Yaw: %6.2f deg\n", ...
                    attCount, rad2deg(p.roll), rad2deg(p.pitch), rad2deg(p.yaw));
            end
        end
    end
    pause(0.05);
end

if hbCount == 0
    warning("Belum ada HEARTBEAT yang terbaca. Cek baudRate (115200 vs 57600) atau pastikan firmware sudah ter-flash.");
end

%% 4. Tutup port serial
clear s;
disp("Koneksi serial ditutup.");
