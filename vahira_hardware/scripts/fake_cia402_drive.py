#!/usr/bin/env python3
# Copyright 2026 SS Automation
# SPDX-License-Identifier: Apache-2.0
"""Simulated dual-axis CiA 402 drive on a SocketCAN interface (for testing vahira_hardware on vcan0).

    sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
    ros2 run vahira_hardware fake_cia402_drive.py --iface vcan0 --node 1

Implements: NMT, expedited SDO download (accepts any object), RPDO slot 0/1
(controlword + target velocity), CiA 402 state machine, TPDOs (statusword+position, velocity)
sent on every SYNC, heartbeat-loss quick stop. Default mapping matches vahira_hardware defaults.
"""
import argparse
import socket
import struct
import time

FMT = '=IB3x8s'


def frame(can_id, data=b''):
    return struct.pack(FMT, can_id, len(data), data.ljust(8, b'\x00'))


class Axis:
    def __init__(self, slot):
        self.slot = slot
        self.sw = 0x0250          # switch on disabled
        self.cw = 0
        self.target = 0
        self.vel = 0.0
        self.pos = 0.0

    def state(self):
        return self.sw & 0x6F

    def apply_cw(self, cw):
        s = self.sw & 0x6F
        if (s & 0x4F) == 0x40 and (cw & 0x87) == 0x06:
            self.sw = 0x0231
        elif s == 0x21 and (cw & 0x8F) == 0x07:
            self.sw = 0x0233
        elif s in (0x23, 0x21) and (cw & 0x8F) == 0x0F:
            self.sw = 0x0237
        elif s == 0x27 and (cw & 0x87) == 0x06:
            self.sw = 0x0231
        elif (cw & 0x02) == 0:     # disable voltage
            self.sw = 0x0250
        self.cw = cw

    def quick_stop(self):
        self.sw = 0x0250
        self.target = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--iface', default='vcan0')
    ap.add_argument('--node', type=int, default=1)
    ap.add_argument('--host', type=int, default=127, help='host heartbeat node id')
    ap.add_argument('--hb-timeout', type=float, default=0.2)
    ap.add_argument('--accel', type=float, default=20000.0, help='counts/s^2')
    args = ap.parse_args()

    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((args.iface,))
    s.settimeout(0.005)
    n = args.node
    axes = [Axis(0), Axis(1)]
    operational = False
    last_hb = None
    t_last = time.monotonic()
    print(f'fake CiA402 drive node {n} on {args.iface}')

    while True:
        now = time.monotonic()
        dt, t_last = now - t_last, now
        for a in axes:  # simple accel-limited velocity loop
            tgt = a.target if a.state() == 0x27 else 0
            step = args.accel * dt
            a.vel += max(-step, min(step, tgt - a.vel))
            a.pos += a.vel * dt
        if operational and last_hb and now - last_hb > args.hb_timeout:
            if any(a.state() == 0x27 for a in axes):
                print('host heartbeat lost -> quick stop')
            for a in axes:
                a.quick_stop()
            last_hb = None
        try:
            raw = s.recv(16)
        except socket.timeout:
            continue
        can_id, dlc, data = struct.unpack(FMT, raw)
        can_id &= 0x7FF
        data = data[:dlc]

        if can_id == 0x000 and dlc >= 2 and data[1] in (0, n):
            operational = data[0] == 0x01
            print('NMT', 'start' if operational else hex(data[0]))
        elif can_id == 0x600 + n and dlc == 8:
            idx, sub = data[1] | (data[2] << 8), data[3]
            s.send(frame(0x580 + n, bytes([0x60, data[1], data[2], sub, 0, 0, 0, 0])))
        elif can_id == 0x700 + args.host:
            last_hb = now
        elif can_id == 0x080 and operational:          # SYNC -> TPDOs
            for a in axes:
                k = 2 * a.slot
                s.send(frame(0x180 + 0x100 * k + n, struct.pack('<Hi', a.sw, int(a.pos))))
                s.send(frame(0x180 + 0x100 * (k + 1) + n, struct.pack('<i', int(a.vel))))
        elif operational:
            for a in axes:
                if can_id == 0x200 + 0x100 * a.slot + n and dlc >= 6:
                    cw, tgt = struct.unpack('<Hi', data[:6])
                    a.apply_cw(cw)
                    a.target = tgt


if __name__ == '__main__':
    main()
