function test_pixhawk_connection(conn_mode, port_or_udp)
% TEST_PIXHAWK_CONNECTION  Uji koneksi dasar Pixhawk <-> MATLAB (R2025b+ UAV Toolbox).
%   Contoh pakai:
%     test_pixhawk_connection('udp', 14551)         % Untuk SITL atau MAVProxy Splitter
%     test_pixhawk_connection('serial', 'COM5')     % Koneksi langsung USB / Radio SiK
%
%   PASTIKAN BALING-BALING TERLEPAS SEBELUM MENJALANKAN DI HARDWARE FISIK!

    if nargin < 1, conn_mode = 'udp'; end
    if nargin < 2, port_or_udp = 14551; end

    dialect = mavlinkdialect('common.xml');
    client  = mavlinkio(dialect, 'SystemID', 255, 'ComponentID', 190, ...
                        'AutopilotType', 'MAV_AUTOPILOT_INVALID');

    if strcmpi(conn_mode, 'udp')
        connect(client, 'UDP', 'LocalPort', port_or_udp);
        fprintf('[CONN] Membuka UDP LocalPort %d...\n', port_or_udp);
    else
        connect(client, 'Serial', port_or_udp, 'BaudRate', 57600);
        fprintf('[CONN] Membuka Serial %s @ 57600 bps...\n', port_or_udp);
    end
    cleanupObj = onCleanup(@() disconnect(client)); %#ok<NASGU>

    subHB  = mavlinksub(client, 'HEARTBEAT',          'BufferSize', 5);
    subPos = mavlinksub(client, 'LOCAL_POSITION_NED', 'BufferSize', 10);
    subRC  = mavlinksub(client, 'RC_CHANNELS',        'BufferSize', 5);
    subSys = mavlinksub(client, 'SYS_STATUS',         'BufferSize', 5);

    fprintf('[TEST 1/3] Membaca telemetri selama 5 detik (gerakkan saklar CH5 RC)...\n');
    t0 = tic;
    hb_count = 0;
    while toc(t0) < 5.0
        % Kirim GCS Heartbeat agar Pixhawk tahu MATLAB aktif
        hb = createmsg(dialect, 'HEARTBEAT');
        hb.Payload.type          = uint8(6);
        hb.Payload.autopilot     = uint8(8);
        hb.Payload.system_status = uint8(4);
        sendmsg(client, hb);

        mHB  = latestmsgs(subHB, 1);
        mPos = latestmsgs(subPos, 1);
        mRC  = latestmsgs(subRC, 1);
        mSys = latestmsgs(subSys, 1);

        if ~isempty(mHB)
            hb_count = hb_count + 1;
            mode_id  = double(mHB.Payload.custom_mode);
            armed    = bitand(uint8(mHB.Payload.base_mode), uint8(128)) > 0;
            batt_v   = NaN; if ~isempty(mSys), batt_v = double(mSys.Payload.voltage_battery)/1000; end
            ch5_us   = NaN; if ~isempty(mRC),  ch5_us = double(mRC.Payload.chan5_raw); end
            pos_str  = 'N/A';
            if ~isempty(mPos)
                pos_str = sprintf('[%.2f, %.2f, %.2f]', mPos.Payload.x, mPos.Payload.y, mPos.Payload.z);
            end
            fprintf('  t=%.1fs | Mode=%d | Armed=%d | CH5=%4.0f us | Batt=%.2fV | PosNED=%s\n', ...
                toc(t0), mode_id, armed, ch5_us, batt_v, pos_str);
        end
        pause(0.5);
    end

    if hb_count == 0
        error('[FAIL] Tidak ada HEARTBEAT! Cek COM Port (bukan SLCAN), baudrate, atau MAVProxy.');
    end
    fprintf('[PASS 1/3] Heartbeat & Telemetri aktif (%d paket diterima).\n', hb_count);

    fprintf('[TEST 2/3] Uji Aktuator Servo AUX1 (CH9): 1900 us -> tunggu 1.5s -> 1100 us...\n');
    send_servo_cmd(dialect, client, 9, 1900);
    pause(1.5);
    send_servo_cmd(dialect, client, 9, 1100);
    fprintf('[PASS 2/3] Perintah MAV_CMD_DO_SET_SERVO (CmdID 183) terkirim. Cek gerak fisik servo!\n');

    fprintf('[TEST 3/3] Uji paket velocity aman (0,0,0 m/s) dengan type_mask=1479...\n');
    msg = createmsg(dialect, 'SET_POSITION_TARGET_LOCAL_NED');
    msg.Payload.target_system    = uint8(1);
    msg.Payload.target_component = uint8(1);
    msg.Payload.coordinate_frame = uint8(1);      % MAV_FRAME_LOCAL_NED
    msg.Payload.type_mask        = uint16(1479);  % Vel + YawRate only
    msg.Payload.vx = single(0); msg.Payload.vy = single(0); msg.Payload.vz = single(0);
    msg.Payload.yaw_rate = single(0);
    sendmsg(client, msg);
    fprintf('[PASS 3/3] Seluruh uji sistem dasar Pixhawk <-> MATLAB SELESAI.\n');
end

function send_servo_cmd(dialect, client, ch, pwm_us)
    cmd = createmsg(dialect, 'COMMAND_LONG');
    cmd.Payload.target_system    = uint8(1);
    cmd.Payload.target_component = uint8(1);
    cmd.Payload.command          = uint16(183); % MAV_CMD_DO_SET_SERVO
    cmd.Payload.param1           = single(ch);
    cmd.Payload.param2           = single(pwm_us);
    sendmsg(client, cmd);
end
