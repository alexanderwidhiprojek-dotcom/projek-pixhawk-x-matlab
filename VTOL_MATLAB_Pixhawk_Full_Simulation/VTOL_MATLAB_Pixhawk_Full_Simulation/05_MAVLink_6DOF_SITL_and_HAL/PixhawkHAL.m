classdef PixhawkHAL < handle
    %PIXHAWKHAL Antarmuka MAVLink v2 universal (SERIAL USB/Telemetri + UDP SITL/Ethernet).
    %   Kompatibel dengan Pixhawk 2.4.8, 4, 6C, 6X, Cube Orange/+, dan mock_vtol_6dof_sitl.py.

    properties (SetAccess = private)
        Transport     string
        Dialect
        IsConnected   logical = false
        TargetSysID   uint8 = 1
        TargetCompID  uint8 = 1
        State         struct
    end

    properties (Access = private)
        Ser
        Udp
        RemoteHost    string = "127.0.0.1"
        RemotePort    double = 14551
        RxBuf         uint8 = uint8([])
        T0
    end

    methods
        function obj = PixhawkHAL(transport, opts)
            arguments
                transport (1,1) string {mustBeMember(transport, ["SERIAL","UDP"])}
                opts.Port (1,1) string = "COM13"
                opts.BaudRate (1,1) double = 115200
                opts.LocalPort (1,1) double = 14550
                opts.RemoteHost (1,1) string = "127.0.0.1"
                opts.RemotePort (1,1) double = 14551
            end
            obj.Transport = transport;
            obj.T0 = tic;
            obj.State = struct("hbCount",0,"armed",false,"customMode",uint32(0), ...
                "eul_zyx",zeros(3,1),"omega_body",zeros(3,1),"acc_body",[0;0;-9.81], ...
                "gps_fix",uint8(0),"gps_sats",uint8(0),"gps_hdop",99.0, ...
                "gps_pos_xy",zeros(2,1),"gps_vel_xy",zeros(2,1),"baro_z_ned",0.0, ...
                "lidar_range",NaN,"flow_quality",uint8(0),"flow_vel_body_xy",zeros(2,1), ...
                "rc_ch",nan(1,16),"batt_v",NaN,"last_ack_cmd",uint16(0),"last_ack_res",uint8(255));
            try
                obj.Dialect = mavlinkdialect("ardupilotmega.xml");
            catch
                obj.Dialect = mavlinkdialect("common.xml");
            end
            if transport == "SERIAL"
                obj.Ser = serialport(opts.Port, opts.BaudRate, "Timeout", 1);
                flush(obj.Ser);
            else
                obj.RemoteHost = opts.RemoteHost;
                obj.RemotePort = opts.RemotePort;
                obj.Udp = udpport("datagram", "IPV4", "LocalPort", opts.LocalPort);
            end
            obj.IsConnected = true;
        end

        function delete(obj), obj.close(); end

        function close(obj)
            if ~isempty(obj.Ser) && isvalid(obj.Ser), delete(obj.Ser); end
            if ~isempty(obj.Udp) && isvalid(obj.Udp), delete(obj.Udp); end
            obj.IsConnected = false;
        end

        function sendMsg(obj, msg)
            b = uint8(serializemsg(obj.Dialect, msg));
            if obj.Transport == "SERIAL"
                write(obj.Ser, b, "uint8");
            else
                write(obj.Udp, b, "uint8", obj.RemoteHost, obj.RemotePort);
            end
        end

        function n = update(obj)
            n = 0;
            if ~obj.IsConnected, return; end
            raw = uint8([]);
            if obj.Transport == "SERIAL"
                nb = obj.Ser.NumBytesAvailable;
                if nb > 0, raw = uint8(read(obj.Ser, nb, "uint8")); end
            else
                while obj.Udp.NumDatagramsAvailable > 0
                    dg = read(obj.Udp, 1, "uint8");
                    raw = [raw, uint8(dg.Data(:)')]; %#ok<AGROW>
                end
            end
            if isempty(raw), return; end
            obj.RxBuf = [obj.RxBuf, raw(:)'];
            if numel(obj.RxBuf) > 8192, obj.RxBuf = obj.RxBuf(end-4095:end); end
            try
                [msgs, remB] = deserializemsg(obj.Dialect, obj.RxBuf, OutputAllMessage=true);
                obj.RxBuf = uint8(remB(:)');
            catch
                obj.RxBuf = uint8([]);
                return;
            end
            for k = 1:numel(msgs)
                id = double(msgs(k).MsgID); p = msgs(k).Payload; n = n + 1;
                switch id
                    case 0
                        obj.State.hbCount = obj.State.hbCount + 1;
                        obj.State.customMode = uint32(p.custom_mode);
                        obj.State.armed = bitand(uint8(p.base_mode), uint8(128)) > 0;
                    case 1
                        if double(p.voltage_battery) ~= 65535
                            obj.State.batt_v = double(p.voltage_battery)/1000.0;
                        end
                    case 24
                        obj.State.gps_fix = uint8(p.fix_type);
                        obj.State.gps_sats = uint8(p.satellites_visible);
                        if double(p.eph) ~= 65535, obj.State.gps_hdop = double(p.eph)/100.0; end
                    case 30
                        obj.State.eul_zyx = [double(p.roll); double(p.pitch); double(p.yaw)];
                        obj.State.omega_body = [double(p.rollspeed); double(p.pitchspeed); double(p.yawspeed)];
                    case 33
                        obj.State.baro_z_ned = -double(p.relative_alt)/1000.0;
                        obj.State.gps_vel_xy = [double(p.vx); double(p.vy)]/100.0;
                    case 65
                        flds = {'chan1_raw','chan2_raw','chan3_raw','chan4_raw','chan5_raw','chan6_raw','chan7_raw','chan8_raw'};
                        for c = 1:8
                            if isfield(p, flds{c}), obj.State.rc_ch(c) = double(p.(flds{c})); end
                        end
                    case 77
                        obj.State.last_ack_cmd = uint16(p.command);
                        obj.State.last_ack_res = uint8(p.result);
                    case 100
                        obj.State.flow_quality = uint8(p.quality);
                        obj.State.flow_vel_body_xy = [double(p.flow_comp_m_x); double(p.flow_comp_m_y)];
                    case 132
                        obj.State.lidar_range = double(p.current_distance)/100.0;
                end
            end
        end

        function sendCommand(obj, cmdID, p1, p2, p7)
            arguments
                obj
                cmdID (1,1) uint16
                p1 (1,1) single = 0
                p2 (1,1) single = 0
                p7 (1,1) single = 0
            end
            msg = createmsg(obj.Dialect, 76);
            msg.Payload.target_system = obj.TargetSysID;
            msg.Payload.target_component = obj.TargetCompID;
            msg.Payload.command = cmdID;
            msg.Payload.param1 = p1; msg.Payload.param2 = p2; msg.Payload.param7 = p7;
            obj.sendMsg(msg);
        end

        function sendVelocityBodyNED(obj, vx, vy, vz, yawRate)
            msg = createmsg(obj.Dialect, 84);
            msg.Payload.time_boot_ms = uint32(round(toc(obj.T0)*1000));
            msg.Payload.target_system = obj.TargetSysID;
            msg.Payload.target_component = obj.TargetCompID;
            msg.Payload.coordinate_frame = uint8(8);
            msg.Payload.type_mask = uint16(1479);
            msg.Payload.vx = single(vx); msg.Payload.vy = single(vy);
            msg.Payload.vz = single(vz); msg.Payload.yaw_rate = single(yawRate);
            obj.sendMsg(msg);
        end
    end
end
