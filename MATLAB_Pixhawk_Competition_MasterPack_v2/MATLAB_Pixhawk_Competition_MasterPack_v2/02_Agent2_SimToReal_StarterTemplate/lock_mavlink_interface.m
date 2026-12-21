classdef lock_mavlink_interface < handle
% LOCK_MAVLINK_INTERFACE  Jembatan MAVLink2 1:1 (SITL UDP <-> Pixhawk Hardware).
%   [AREA TERKUNCI PANITIA] — Menggunakan UAV Toolbox (R2025b+):
%   mavlinkdialect, mavlinkio, mavlinksub, createmsg, sendmsg.

    properties (Access = public)
        Mode        char   = 'SITL'
        Cfg         struct
        Dialect
        Client
        SubHB
        SubSys
        SubLocalPos
        SubRC
        SubStatus
        Telem       struct
        IsConnected logical = false
    end

    methods
        function obj = lock_mavlink_interface(mode_str, cfg)
            obj.Mode = upper(char(mode_str));
            obj.Cfg  = cfg;
            obj.Telem = obj.init_telem_struct();
        end

        function connect(obj)
            % Memerlukan UAV Toolbox (R2025b+)
            obj.Dialect = mavlinkdialect('common.xml');
            obj.Client  = mavlinkio(obj.Dialect, ...
                'SystemID', 255, 'ComponentID', 190, 'AutopilotType', 'MAV_AUTOPILOT_INVALID');

            if strcmp(obj.Mode, 'SITL')
                connect(obj.Client, 'UDP', 'LocalPort', obj.Cfg.sitl_local_port);
                fprintf('[MAVLINK] Terhubung ke SITL via UDP LocalPort %d\n', obj.Cfg.sitl_local_port);
            elseif strcmp(obj.Mode, 'HARDWARE')
                if strcmpi(obj.Cfg.hw_connection_type, 'udp')
                    connect(obj.Client, 'UDP', 'LocalPort', obj.Cfg.hw_udp_local_port);
                    fprintf('[MAVLINK] Terhubung ke HARDWARE via MAVProxy UDP Port %d\n', obj.Cfg.hw_udp_local_port);
                else
                    connect(obj.Client, 'Serial', obj.Cfg.hw_serial_port, 'BaudRate', obj.Cfg.hw_serial_baud);
                    fprintf('[MAVLINK] Terhubung ke HARDWARE via Serial %s @ %d bps\n', ...
                        obj.Cfg.hw_serial_port, obj.Cfg.hw_serial_baud);
                end
            else
                error('Mode MAVLink tidak valid: %s (gunakan SITL atau HARDWARE)', obj.Mode);
            end

            % Subscriber pesan MAVLink resmi (Common Dialect)
            obj.SubHB       = mavlinksub(obj.Client, 'HEARTBEAT',          'BufferSize', 10);
            obj.SubSys      = mavlinksub(obj.Client, 'SYS_STATUS',         'BufferSize', 10);
            obj.SubLocalPos = mavlinksub(obj.Client, 'LOCAL_POSITION_NED', 'BufferSize', 20);
            obj.SubRC       = mavlinksub(obj.Client, 'RC_CHANNELS',        'BufferSize', 10);
            obj.SubStatus   = mavlinksub(obj.Client, 'STATUSTEXT',         'BufferSize', 10);
            obj.IsConnected = true;
        end

        function telem = poll_telemetry(obj, now_sec)
            % Membaca seluruh pesan terbaru secara non-blocking
            msgHB = latestmsgs(obj.SubHB, 1);
            if ~isempty(msgHB)
                p = msgHB.Payload;
                obj.Telem.custom_mode = uint32(p.custom_mode);
                obj.Telem.is_armed    = bitand(uint8(p.base_mode), uint8(128)) > 0;
                obj.Telem.last_hb_sec = now_sec;
            end

            msgSys = latestmsgs(obj.SubSys, 1);
            if ~isempty(msgSys)
                obj.Telem.batt_volt_v = double(msgSys.Payload.voltage_battery) / 1000.0;
            end

            msgPos = latestmsgs(obj.SubLocalPos, 1);
            if ~isempty(msgPos)
                p = msgPos.Payload;
                obj.Telem.pos_ned = [double(p.x); double(p.y); double(p.z)];
                obj.Telem.vel_ned = [double(p.vx); double(p.vy); double(p.vz)];
            end

            msgRC = latestmsgs(obj.SubRC, 1);
            if ~isempty(msgRC)
                obj.Telem.ch5_pwm_us = double(msgRC.Payload.chan5_raw);
            end

            msgTxt = latestmsgs(obj.SubStatus, 1);
            if ~isempty(msgTxt)
                txt = strtrim(char(msgTxt.Payload.text));
                if ~isempty(txt)
                    obj.Telem.last_statustext = txt;
                end
            end

            telem = obj.Telem;
        end

        function send_gcs_heartbeat(obj)
            msg = createmsg(obj.Dialect, 'HEARTBEAT');
            msg.Payload.type           = uint8(6);  % MAV_TYPE_GCS
            msg.Payload.autopilot      = uint8(8);  % MAV_AUTOPILOT_INVALID
            msg.Payload.base_mode      = uint8(0);
            msg.Payload.custom_mode    = uint32(0);
            msg.Payload.system_status  = uint8(4);  % MAV_STATE_ACTIVE
            sendmsg(obj.Client, msg);
        end

        function send_velocity_ned(obj, vx, vy, vz, yaw_rate)
            % MsgID 84: SET_POSITION_TARGET_LOCAL_NED (Frame 1 = LOCAL_NED)
            msg = createmsg(obj.Dialect, 'SET_POSITION_TARGET_LOCAL_NED');
            msg.Payload.time_boot_ms     = uint32(0);
            msg.Payload.target_system    = uint8(1);
            msg.Payload.target_component = uint8(1);
            msg.Payload.coordinate_frame = uint8(1); % MAV_FRAME_LOCAL_NED
            msg.Payload.type_mask        = obj.Cfg.type_mask_vel_yawrate; % 1479
            msg.Payload.x                = single(0);
            msg.Payload.y                = single(0);
            msg.Payload.z                = single(0);
            msg.Payload.vx               = single(vx);
            msg.Payload.vy               = single(vy);
            msg.Payload.vz               = single(vz);
            msg.Payload.afx              = single(0);
            msg.Payload.afy              = single(0);
            msg.Payload.afz              = single(0);
            msg.Payload.yaw              = single(0);
            msg.Payload.yaw_rate         = single(yaw_rate);
            sendmsg(obj.Client, msg);
        end

        function send_command_long(obj, cmd_id, p1, p2, p3, p4, p5, p6, p7)
            % MsgID 76: COMMAND_LONG
            msg = createmsg(obj.Dialect, 'COMMAND_LONG');
            msg.Payload.target_system    = uint8(1);
            msg.Payload.target_component = uint8(1);
            msg.Payload.command          = uint16(cmd_id);
            msg.Payload.confirmation     = uint8(0);
            msg.Payload.param1           = single(p1);
            msg.Payload.param2           = single(p2);
            msg.Payload.param3           = single(p3);
            msg.Payload.param4           = single(p4);
            msg.Payload.param5           = single(p5);
            msg.Payload.param6           = single(p6);
            msg.Payload.param7           = single(p7);
            sendmsg(obj.Client, msg);
        end

        function set_servo_pwm(obj, channel, pwm_us)
            % MAV_CMD_DO_SET_SERVO (CmdID 183)
            obj.send_command_long(183, channel, pwm_us, 0, 0, 0, 0, 0);
        end

        function request_takeoff(obj, alt_m)
            % MAV_CMD_NAV_TAKEOFF (CmdID 22)
            obj.send_command_long(22, 0, 0, 0, 0, 0, 0, alt_m);
        end

        function request_land(obj)
            % MAV_CMD_NAV_LAND (CmdID 21)
            obj.send_command_long(21, 0, 0, 0, 0, 0, 0, 0);
        end

        function request_rtl(obj)
            % MAV_CMD_NAV_RETURN_TO_LAUNCH (CmdID 20)
            obj.send_command_long(20, 0, 0, 0, 0, 0, 0, 0);
        end

        function disconnect(obj)
            if obj.IsConnected && ~isempty(obj.Client)
                disconnect(obj.Client);
                obj.IsConnected = false;
                fprintf('[MAVLINK] Koneksi ditutup dengan aman.\n');
            end
        end
    end

    methods (Static, Access = private)
        function t = init_telem_struct()
            t.pos_ned         = [0; 0; 0];
            t.vel_ned         = [0; 0; 0];
            t.yaw             = 0;
            t.custom_mode     = uint32(5); % Default aman: LOITER
            t.is_armed        = false;
            t.ch5_pwm_us      = 1500;      % Default aman: posisi tengah LOITER
            t.batt_volt_v     = 16.4;
            t.last_hb_sec     = 0;
            t.last_statustext = '';
        end
    end
end
