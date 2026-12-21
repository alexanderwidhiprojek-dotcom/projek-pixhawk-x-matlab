#!/usr/bin/env python3
"""
mock_vtol_6dof_sitl.py
Simulator 6-DOF VTOL (Quad-X + Payload + Arena Indoor/Lorong/Outdoor) yang berbicara
protokol biner MAVLink v2 (UDP) sesungguhnya!

Berbeda dari mock statis, wahana virtual di sini benar-benar terbang secara 6-DOF
merespons perintah MAVLink dari MATLAB PixhawkHAL (ARM, SET_MODE GUIDED, TAKEOFF,
SET_POSITION_TARGET_LOCAL_NED velocity, DO_SET_SERVO gripper/dropper, dan LAND).

Cara pakai dengan MATLAB R2025b:
    python mock_vtol_6dof_sitl.py --listen-port 14551 --gcs-port 14550
"""

import argparse
import math
import socket
import struct
import threading
import time
import numpy as np

CRC_EXTRA = {
    0:   50,   # HEARTBEAT
    1:   124,  # SYS_STATUS
    24:  24,   # GPS_RAW_INT
    30:  39,   # ATTITUDE
    33:  104,  # GLOBAL_POSITION_INT
    65:  118,  # RC_CHANNELS
    76:  152,  # COMMAND_LONG
    77:  143,  # COMMAND_ACK
    84:  143,  # SET_POSITION_TARGET_LOCAL_NED
    100: 175,  # OPTICAL_FLOW
    132: 85,   # DISTANCE_SENSOR
}

def crc_acc(b: int, crc: int) -> int:
    tmp = b ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF

def mav_crc(data: bytes, extra: int) -> int:
    c = 0xFFFF
    for b in data:
        c = crc_acc(b, c)
    return crc_acc(extra, c)

def pack_mav2(msg_id: int, payload: bytes, seq: int, sys_id=1, comp_id=1) -> bytes:
    tr = payload.rstrip(b"\x00") or b"\x00"
    hdr = struct.pack("<BBBBBBBBB", len(tr), 0, 0, seq & 0xFF, sys_id, comp_id,
                      msg_id & 0xFF, (msg_id >> 8) & 0xFF, (msg_id >> 16) & 0xFF)
    crc = mav_crc(hdr + tr, CRC_EXTRA[msg_id])
    return b"\xFD" + hdr + tr + struct.pack("<H", crc)

def unpack_mav2(pkt: bytes):
    if len(pkt) < 12 or pkt[0] != 0xFD:
        return None
    plen = pkt[1]
    if len(pkt) < 10 + plen + 2:
        return None
    mid = pkt[7] | (pkt[8] << 8) | (pkt[9] << 16)
    pl = pkt[10:10+plen]
    rx_crc = struct.unpack("<H", pkt[10+plen:12+plen])[0]
    if mid in CRC_EXTRA and mav_crc(pkt[1:10+plen], CRC_EXTRA[mid]) != rx_crc:
        return None
    return {"msg_id": mid, "payload": pl}

class VTOL6DOFSITLServer:
    def __init__(self, host="127.0.0.1", listen_port=14551, gcs_port=14550):
        self.host = host
        self.listen_port = listen_port
        self.gcs_addr = (host, gcs_port)
        self.seq = 0
        self.running = False
        self.t0 = time.time()

        # State fisik 6-DOF ringkas (inner loop attitude + translational dynamics)
        self.pos = np.zeros(3)      # NED (m)
        self.vel = np.zeros(3)      # NED (m/s)
        self.eul = np.zeros(3)      # roll, pitch, yaw (rad)
        self.om  = np.zeros(3)      # p, q, r (rad/s)
        self.armed = False
        self.mode = 0               # 0=STABILIZE, 4=GUIDED, 9=LAND
        self.target_alt = 0.0
        self.vel_cmd = np.zeros(3)
        self.vel_cmd_ts = 0.0
        self.servo_pwm = {9: 1500, 10: 1500}
        self.rc_ch5 = 1900          # HIGH = auto allowed
        self.sock = None

    def _send(self, mid: int, pl: bytes, addr=None):
        pkt = pack_mav2(mid, pl, self.seq)
        self.seq = (self.seq + 1) & 0xFF
        self.sock.sendto(pkt, addr or self.gcs_addr)

    def _step_physics(self, dt: float):
        now = time.time()
        m = 2.5 + (0.5 if self.servo_pwm.get(9, 1500) >= 1800 else 0.0)
        if not self.armed:
            self.vel[:] = 0.0
            self.eul[:] = 0.0
            return

        # Tentukan referensi kecepatan berdasarkan flight mode
        if self.mode == 9:  # LAND
            v_des = np.array([0.0, 0.0, 0.8])
            if self.pos[2] >= -0.02:
                self.pos[2] = 0.0
                self.vel[:] = 0.0
                self.armed = False
                return
        elif self.mode == 4:  # GUIDED
            if (now - self.vel_cmd_ts) < 0.8:
                v_des = np.clip(self.vel_cmd, [-2.6, -2.6, -1.5], [2.6, 2.6, 1.5])
            else:
                vz = np.clip(1.5 * (-self.target_alt - self.pos[2]), -1.4, 1.4)
                v_des = np.array([0.0, 0.0, vz])
        else:
            v_des = np.zeros(3)

        # Dinamika outer+inner loop teredam (respons fisik realistis)
        acc = np.clip(2.8 * (v_des - self.vel), -4.5, 4.5)
        self.vel += acc * dt
        self.pos += self.vel * dt
        if self.pos[2] > 0.0:
            self.pos[2] = 0.0
            if self.vel[2] > 0.0:
                self.vel[2] = 0.0

        # Estimasi sikap pitch/roll dari akselerasi horizontal
        pitch_des = np.clip(-acc[0] / 9.81, -0.4, 0.4)
        roll_des  = np.clip( acc[1] / 9.81, -0.4, 0.4)
        self.om[0] = 6.0 * (roll_des - self.eul[0])
        self.om[1] = 6.0 * (pitch_des - self.eul[1])
        self.om[2] = 0.0
        self.eul += self.om * dt

    def _send_telemetry(self):
        bms = int((time.time() - self.t0) * 1000) & 0xFFFFFFFF
        base_mode = 0x81 if self.armed else 0x01
        self._send(0, struct.pack("<IBBBBB", self.mode, 2, 3, base_mode, 4, 3))
        self._send(30, struct.pack("<Iffffff", bms, *self.eul, *self.om))
        # Global position (origin Malang -7.9524, 112.6139)
        lat = int((-7.9524 + self.pos[0] / 111320.0) * 1e7)
        lon = int((112.6139 + self.pos[1] / 110200.0) * 1e7)
        rel_mm = int(-self.pos[2] * 1000.0)
        self._send(33, struct.pack("<IiiiihhhH", bms, lat, lon, 450000 + rel_mm, rel_mm,
                                   int(self.vel[0]*100), int(self.vel[1]*100), int(self.vel[2]*100), 0))
        # GPS tergantung zona arena (X > 8.0m = outdoor GPS 3D fix)
        if self.pos[0] > 8.0:
            fix, sats, eph = 3, 13, 110
        else:
            fix, sats, eph = 1, 3, 999
        self._send(24, struct.pack("<QiiiHHHHBB", int(time.time()*1e6), lat, lon, 450000+rel_mm,
                                   eph, 150, 0, 0, fix, sats))
        self._send(100, struct.pack("<QfffhhBB", int(time.time()*1e6), self.vel[0], self.vel[1],
                                    max(0.05, -self.pos[2]), 0, 0, 0, 190))
        self._send(132, struct.pack("<IHHHBBBB", bms, 10, 1200, int(max(5, -self.pos[2]*100)), 0, 0, 25, 255))
        ch = [1500, 1500, 1100, 1500, self.rc_ch5, 1500, 1500, 1500] + [1500]*10
        self._send(65, struct.pack("<I18HBB", bms, *ch, 16, 200))
        self._send(1, struct.pack("<IIIHHHHhHHHHHHb", 0, 0, 0, 250, 15900, 1400, 0, 0, 0, 0, 0, 0, 0, 0, 88))

    def _handle_rx(self, raw: bytes, addr):
        pkt = unpack_mav2(raw)
        if not pkt:
            return
        mid = pkt["msg_id"]
        pl = pkt["payload"] + b"\x00" * 64
        if mid == 76:  # COMMAND_LONG
            p1, p2, p3, p4, p5, p6, p7, cmd, _, _, _ = struct.unpack("<7fHBBB", pl[:33])
            if cmd == 400:    # ARM/DISARM
                self.armed = (round(p1) == 1)
            elif cmd == 176:  # DO_SET_MODE
                self.mode = int(round(p2))
            elif cmd == 22:   # NAV_TAKEOFF
                self.target_alt = max(0.5, float(p7))
            elif cmd == 21:   # NAV_LAND
                self.mode = 9
            elif cmd == 183:  # DO_SET_SERVO
                self.servo_pwm[int(round(p1))] = int(round(p2))
            self._send(77, struct.pack("<HB", cmd, 0), addr)
        elif mid == 84:  # SET_POSITION_TARGET_LOCAL_NED
            # Layout wire MAVLink (sorted by type size): I, 9xf, 2xf, H, 3xB
            _, _, _, _, vx, vy, vz = struct.unpack("<Iffffff", pl[:28])
            self.vel_cmd = np.array([vx, vy, vz], dtype=float)
            self.vel_cmd_ts = time.time()

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.host, self.listen_port))
        self.sock.settimeout(0.005)
        self.running = True
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        dt = 0.01  # 100 Hz physics loop
        last_phys = time.time()
        last_tx = 0.0
        while self.running:
            try:
                data, addr = self.sock.recvfrom(4096)
                self._handle_rx(data, addr)
            except socket.timeout:
                pass
            except OSError:
                break
            now = time.time()
            if now - last_phys >= dt:
                self._step_physics(now - last_phys)
                last_phys = now
            if now - last_tx >= 0.05:  # 20 Hz telemetry
                try:
                    self._send_telemetry()
                except OSError:
                    break
                last_tx = now

    def stop(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--listen-port", type=int, default=14551)
    ap.add_argument("--gcs-port", type=int, default=14550)
    args = ap.parse_args()
    s = VTOL6DOFSITLServer(args.host, args.listen_port, args.gcs_port)
    s.start()
    print(f"[6-DOF MAVLINK SITL] Aktif di {args.host}:{args.listen_port} -> GCS {args.host}:{args.gcs_port}")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        s.stop()
