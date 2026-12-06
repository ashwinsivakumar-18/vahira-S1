#!/usr/bin/env python3
# Copyright 2026 SS Automation
# SPDX-License-Identifier: Apache-2.0
"""simport behaviour node: Vahira-S1 dual-axis CiA 402 drive -> Gazebo wheel joints.

CAN side (via simport, vahira_drive_canopen.yaml): NMT, SDO download, RPDO (controlword +
target velocity), SYNC -> TPDOs (statusword + position, velocity), host heartbeat watchdog.
Sim side: /sim/joint_states in, /sim/<joint>/cmd_vel (std_msgs/Float64, rad/s) out.
Unit parameters must match the vahira_hardware <param>s.
"""
import math
import sys

from rclpy.node import Node
from sensor_msgs.msg import JointState
from simport import fields_of, make_record, run_node, serve
from simport_msgs.msg import Record
from std_msgs.msg import Float64

SW_SWITCH_ON_DISABLED = 0x0250
SW_READY = 0x0231
SW_SWITCHED_ON = 0x0233
SW_ENABLED = 0x0237


class Axis:
    def __init__(self, joint, slot, sign):
        self.joint, self.slot, self.sign = joint, slot, sign
        self.sw = SW_SWITCH_ON_DISABLED
        self.target = 0
        self.pos_rad = 0.0
        self.vel_rad_s = 0.0

    def enabled(self):
        return (self.sw & 0x6F) == 0x27

    def apply_controlword(self, cw):
        s = self.sw & 0x6F
        if (s & 0x4F) == 0x40 and (cw & 0x87) == 0x06:
            self.sw = SW_READY
        elif s == 0x21 and (cw & 0x8F) == 0x07:
            self.sw = SW_SWITCHED_ON
        elif s in (0x21, 0x23) and (cw & 0x8F) == 0x0F:
            self.sw = SW_ENABLED
        elif s == 0x27 and (cw & 0x87) == 0x06:
            self.sw = SW_READY
        elif (cw & 0x02) == 0:
            self.sw = SW_SWITCH_ON_DISABLED


class VahiraDriveSim(Node):
    def __init__(self):
        super().__init__('vahira_drive_sim')
        p = self.declare_parameter
        self.node_id = p('node_id', 1).value
        self.cpr = p('encoder_counts_per_rev', 4096.0).value
        self.gear = p('gear_ratio', 1.0).value
        self.hb_timeout = p('heartbeat_timeout_ms', 200).value / 1000.0
        left = p('left_joint', 'left_wheel_joint').value
        right = p('right_joint', 'right_wheel_joint').value
        self.counts_per_rad = self.cpr * self.gear / (2.0 * math.pi)

        self.axes = [Axis(left, 0, 1.0), Axis(right, 1, -1.0)]   # right motor mirrored
        self.operational = False
        self.last_hb = None

        self.cmd_pub = {a.joint: self.create_publisher(Float64, f'/sim/{a.joint}/cmd_vel', 10)
                        for a in self.axes}
        self.create_subscription(JointState, '/sim/joint_states', self.on_joint_states, 10)
        self.create_subscription(Record, '/vahira_sim/drive/nmt', self.on_nmt, 10)
        self.create_subscription(Record, '/vahira_sim/drive/rpdo', self.on_rpdo, 50)
        self.create_subscription(Record, '/vahira_sim/drive/heartbeat', self.on_heartbeat, 10)
        serve(self, '/vahira_sim/drive/sdo', self.on_sdo)
        serve(self, '/vahira_sim/drive/sync', self.on_sync)
        self.create_timer(0.02, self.tick)
        self.get_logger().info(f'Vahira-S1 drive sim: node {self.node_id}, {self.cpr:.0f} counts/rev')

    # ---- CAN side
    def on_nmt(self, msg):
        f = fields_of(msg)
        if f['node'] in (0, self.node_id):
            self.operational = f['cmd'] == 0x01
            if not self.operational:
                for a in self.axes:
                    a.target = 0
            self.get_logger().info(f"NMT 0x{f['cmd']:02X} -> {'OPERATIONAL' if self.operational else 'stopped/pre-op'}")

    def on_sdo(self, request, response):
        f = fields_of(request.request)
        # accept every expedited download (mode, PDO mapping, heartbeat consumer, ...)
        response.replies.append(make_record(
            'sdo_reply', can_id=0x580 + self.node_id, cs=0x60,
            index=f['index'], sub=f['sub'], data=0))
        return response

    def on_rpdo(self, msg):
        if not self.operational:
            return
        f = fields_of(msg)
        slot = (f['can_id'] - 0x200 - self.node_id) // 0x100
        for a in self.axes:
            if a.slot == slot:
                a.apply_controlword(f['controlword'])
                a.target = f['target'] if a.enabled() else 0

    def on_heartbeat(self, _msg):
        self.last_hb = self.get_clock().now()

    def on_sync(self, request, response):
        if self.operational:
            n = self.node_id
            for a in self.axes:
                k = 2 * a.slot
                pos_counts = int(a.sign * a.pos_rad * self.counts_per_rad)
                vel_counts = int(a.sign * a.vel_rad_s * self.counts_per_rad)
                response.replies.append(make_record(
                    'tpdo_status', can_id=0x180 + 0x100 * k + n,
                    statusword=a.sw, position=_wrap_i32(pos_counts)))
                response.replies.append(make_record(
                    'tpdo_velocity', can_id=0x180 + 0x100 * (k + 1) + n,
                    velocity=_wrap_i32(vel_counts)))
        return response

    # ---- sim side
    def on_joint_states(self, msg):
        for a in self.axes:
            if a.joint in msg.name:
                i = msg.name.index(a.joint)
                if i < len(msg.position):
                    a.pos_rad = msg.position[i]
                if i < len(msg.velocity):
                    a.vel_rad_s = msg.velocity[i]

    def tick(self):
        if self.operational and self.last_hb is not None:
            age = (self.get_clock().now() - self.last_hb).nanoseconds * 1e-9
            if age > self.hb_timeout and any(a.enabled() for a in self.axes):
                self.get_logger().warn('host heartbeat lost -> quick stop')
                for a in self.axes:
                    a.sw, a.target = SW_SWITCH_ON_DISABLED, 0
        for a in self.axes:
            rad_s = (a.sign * a.target / self.counts_per_rad) if a.enabled() else 0.0
            self.cmd_pub[a.joint].publish(Float64(data=rad_s))


def _wrap_i32(v):
    return ((v + 2**31) % 2**32) - 2**31


def main():
    return run_node(VahiraDriveSim)


if __name__ == '__main__':
    sys.exit(main())
