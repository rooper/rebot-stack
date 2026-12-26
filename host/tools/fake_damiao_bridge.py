#!/usr/bin/env python3
"""Fake Damiao USB-CAN serial bridge (dm-serial) with simulated motors.

Speaks the adapter's framing (30-byte host->adapter frames, 16-byte adapter->host
frames) on a pseudo-terminal, so motorbridge and anything built on it (the
damiao_hardware ros2_control plugin) run unmodified against simulated motors.

Simulated per motor: enable/disable, MIT command (pos, vel, kp, kd, tau),
register read/write (CTRL_MODE 10, TIMEOUT 9, ...), feedback replies, CAN
command timeout (motor drops to disabled), and simple joint dynamics. With
--urdf, gravity from the URDF (Pinocchio) acts on the joints, so a controller
that loses torque visibly lets the arm fall, and gravity compensation can be
verified.

    fake_bridge.py --link /tmp/ttyDM --urdf robot.urdf \
        --motor 1:0x11:4340P:joint1 ... --motor 7:0x17:4310:-

Protocol details follow motorbridge (dm_serial.rs, dm_protocol.rs).
"""

import argparse
import math
import os
import pty
import select
import struct
import sys
import termios
import threading
import time
import tty

MODELS = {  # pmax, vmax, tmax (motorbridge model table)
    "4310": (12.5, 30.0, 10.0),
    "4310P": (12.5, 50.0, 10.0),
    "4340": (12.5, 10.0, 28.0),
    "4340P": (12.5, 10.0, 28.0),
}
KP_MAX, KD_MAX = 500.0, 5.0
TX_LEN, RX_LEN = 30, 16


def f2u(x, lo, hi, bits):
    x = min(max(x, lo), hi)
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))


def u2f(x, lo, hi, bits):
    return x * (hi - lo) / ((1 << bits) - 1) + lo


class Motor:
    def __init__(self, motor_id, feedback_id, model, joint):
        self.id, self.fid, self.model, self.joint = motor_id, feedback_id, model, joint
        self.pmax, self.vmax, self.tmax = MODELS[model]
        self.pos = 0.0
        self.vel = 0.0
        self.torque = 0.0
        self.enabled = False
        self.regs = {10: 2, 9: 4000, 7: feedback_id, 8: motor_id, 21: self.pmax, 22: self.vmax,
                     23: self.tmax, 35: 4, 4: 2.0, 5: -2.0}
        self.cmd = (0.0, 0.0, 0.0, 0.0, 0.0)  # pos, vel, kp, kd, tau
        self.last_cmd = time.monotonic()
        self.inertia = 0.02 if model.startswith("4340") else 0.004
        self.friction = 0.05
        self.t_mos = 30.0
        self.stop = None   # (lo, hi) mechanical end stops, motor rad

    def feedback(self):
        p = f2u(self.pos, -self.pmax, self.pmax, 16)
        v = f2u(self.vel, -self.vmax, self.vmax, 12)
        t = f2u(self.torque, -self.tmax, self.tmax, 12)
        status = 1 if self.enabled else 0
        return bytes([(status << 4) | (self.id & 0x0F), p >> 8, p & 0xFF, v >> 4,
                      ((v & 0xF) << 4) | (t >> 8), t & 0xFF, int(self.t_mos), int(self.t_mos) - 2])


class Bridge:
    def __init__(self, motors, urdf=None, gravity=True):
        self.motors = {m.id: m for m in motors}
        self.lock = threading.Lock()
        self.stats = {"rx_frames": 0, "tx_frames": 0, "mit": 0, "timeouts": 0}
        self.model = None
        if urdf and gravity:
            import numpy as np
            import pinocchio as pin
            self.np, self.pin = np, pin
            self.model = pin.buildModelFromUrdf(urdf)
            self.data = self.model.createData()
            self.qidx = {}
            for m in motors:
                if m.joint and m.joint != "-" and self.model.existJointName(m.joint):
                    jm = self.model.joints[self.model.getJointId(m.joint)]
                    self.qidx[m.id] = jm.idx_q
                    if m.stop is None:
                        m.stop = (float(self.model.lowerPositionLimit[jm.idx_q]) - 0.005,
                                  float(self.model.upperPositionLimit[jm.idx_q]) + 0.005)
        self.master, self.slave = pty.openpty()
        tty.setraw(self.master)
        attrs = termios.tcgetattr(self.slave)
        tty.setraw(self.slave)
        termios.tcsetattr(self.slave, termios.TCSANOW, termios.tcgetattr(self.slave))
        self.slave_name = os.ttyname(self.slave)
        self.buf = bytearray()
        self.running = True

    # --- protocol -------------------------------------------------------------
    def send_can(self, arb_id, data):
        frame = bytearray(RX_LEN)
        frame[0] = 0xAA
        frame[1] = 0x11
        frame[2] = len(data) & 0x3F
        frame[3:7] = struct.pack("<I", arb_id)
        frame[7:15] = bytes(data).ljust(8, b"\0")
        frame[15] = 0x55
        os.write(self.master, bytes(frame))
        self.stats["tx_frames"] += 1

    def handle_tx(self, raw):
        if raw[0] != 0x55 or raw[1] != 0xAA:
            return
        arb = struct.unpack("<I", raw[13:17])[0]
        data = bytes(raw[21:29])
        self.stats["rx_frames"] += 1
        with self.lock:
            if arb == 0x7FF:
                mid = data[0] | (data[1] << 8)
                m = self.motors.get(mid)
                if not m:
                    return
                op, rid = data[2], data[3]
                if op == 0x33:  # register read
                    val = m.regs.get(rid, 0)
                    raw4 = struct.pack("<f", val) if isinstance(val, float) else struct.pack("<I", int(val))
                    self.send_can(m.fid, bytes([data[0], data[1], 0x33, rid]) + raw4)
                elif op == 0x55:  # register write
                    if rid in (21, 22, 23, 4, 5):
                        m.regs[rid] = struct.unpack("<f", data[4:8])[0]
                    else:
                        m.regs[rid] = struct.unpack("<I", data[4:8])[0]
                    self.send_can(m.fid, data)
                elif op == 0xCC:  # feedback request
                    self.send_can(m.fid, m.feedback())
                elif op == 0xAA:  # store parameters
                    self.send_can(m.fid, data)
                return
            m = self.motors.get(arb)
            if m:
                if data == b"\xff" * 7 + b"\xfc":
                    m.enabled = True
                    m.cmd = (m.pos, 0.0, 0.0, 0.0, 0.0)
                elif data == b"\xff" * 7 + b"\xfd":
                    m.enabled = False
                elif data == b"\xff" * 7 + b"\xfe":
                    if not m.enabled:
                        m.pos = 0.0
                elif data == b"\xff" * 7 + b"\xfb":
                    pass
                elif m.regs.get(10) == 1:  # MIT command
                    p = (data[0] << 8) | data[1]
                    v = (data[2] << 4) | (data[3] >> 4)
                    kp = ((data[3] & 0xF) << 8) | data[4]
                    kd = (data[5] << 4) | (data[6] >> 4)
                    t = ((data[6] & 0xF) << 8) | data[7]
                    m.cmd = (u2f(p, -m.pmax, m.pmax, 16), u2f(v, -m.vmax, m.vmax, 12),
                             u2f(kp, 0, KP_MAX, 12), u2f(kd, 0, KD_MAX, 12),
                             u2f(t, -m.tmax, m.tmax, 12))
                    self.stats["mit"] += 1
                m.last_cmd = time.monotonic()
                self.send_can(m.fid, m.feedback())
                return
            # POS_VEL (0x100+id) / VEL (0x200+id): accepted, reply feedback, not simulated.
            m = self.motors.get(arb & 0xFF)
            if m and (arb & 0xF00) in (0x100, 0x200, 0x300):
                m.last_cmd = time.monotonic()
                self.send_can(m.fid, m.feedback())

    def gravity(self):
        if not self.model:
            return {}
        q = self.pin.neutral(self.model)
        for mid, i in self.qidx.items():
            q[i] = self.motors[mid].pos
        g = self.pin.computeGeneralizedGravity(self.model, self.data, q)
        out = {}
        for mid, i in self.qidx.items():
            jid = self.model.getJointId(self.motors[mid].joint)
            out[mid] = float(g[self.model.joints[jid].idx_v])
        return out

    # --- loops ----------------------------------------------------------------
    def io_loop(self):
        while self.running:
            r, _, _ = select.select([self.master], [], [], 0.05)
            if not r:
                continue
            try:
                self.buf += os.read(self.master, 4096)
            except OSError:
                time.sleep(0.01)
                continue
            while len(self.buf) >= TX_LEN:
                i = self.buf.find(b"\x55\xaa")
                if i < 0:
                    self.buf.clear()
                    break
                if i:
                    del self.buf[:i]
                if len(self.buf) < TX_LEN:
                    break
                self.handle_tx(bytes(self.buf[:TX_LEN]))
                del self.buf[:TX_LEN]

    def physics_loop(self, dt=0.001):
        t_next = time.monotonic()
        while self.running:
            t_next += dt
            now = time.monotonic()
            with self.lock:
                g = self.gravity()
                for mid, m in self.motors.items():
                    timeout_s = m.regs.get(9, 0) * 50e-6
                    if m.enabled and timeout_s > 0 and now - m.last_cmd > timeout_s:
                        m.enabled = False
                        self.stats["timeouts"] += 1
                    tau = 0.0
                    if m.enabled and m.regs.get(10) == 1:
                        p, v, kp, kd, tff = m.cmd
                        tau = kp * (p - m.pos) + kd * (v - m.vel) + tff
                        tau = max(-m.tmax, min(m.tmax, tau))
                    m.torque = tau
                    acc = (tau - g.get(mid, 0.0) - m.friction * m.vel * 10) / m.inertia
                    m.vel += acc * dt
                    m.vel = max(-m.vmax, min(m.vmax, m.vel))
                    m.pos += m.vel * dt
                    if m.stop and not (m.stop[0] <= m.pos <= m.stop[1]):
                        m.pos = min(max(m.pos, m.stop[0]), m.stop[1])
                        m.vel = 0.0
            time.sleep(max(0.0, t_next - time.monotonic()))

    def start(self):
        threading.Thread(target=self.io_loop, daemon=True).start()
        threading.Thread(target=self.physics_loop, daemon=True).start()


def parse_motor(s):
    mid, fid, model, joint = s.split(":")
    return Motor(int(mid, 0), int(fid, 0), model, joint)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--link", default="/tmp/ttyDM", help="symlink to the pty slave")
    ap.add_argument("--urdf", help="URDF for gravity (Pinocchio)")
    ap.add_argument("--no-gravity", action="store_true")
    ap.add_argument("--motor", action="append", required=True, help="id:feedback_id:model:joint")
    ap.add_argument("--init", action="append", default=[], help="joint=pos initial position")
    ap.add_argument("--stop", action="append", default=[], help="id=lo:hi end stops in motor rad "
                    "(default from URDF limits for mapped joints)")
    ap.add_argument("--status-file", help="write JSON state here every 50 ms (for tests)")
    a = ap.parse_args()
    motors = [parse_motor(s) for s in a.motor]
    for kv in a.init:
        j, v = kv.split("=")
        for m in motors:
            if m.joint == j:
                m.pos = float(v)
    for kv in a.stop:
        k, v = kv.split("=")
        lo, hi = v.split(":")
        for m in motors:
            if m.id == int(k, 0):
                m.stop = (float(lo), float(hi))
    b = Bridge(motors, a.urdf, not a.no_gravity)
    if os.path.lexists(a.link):
        os.unlink(a.link)
    os.symlink(b.slave_name, a.link)
    b.start()
    print(f"fake dm-serial bridge on {a.link} -> {b.slave_name}", flush=True)
    import json
    try:
        while True:
            time.sleep(0.05)
            if a.status_file:
                with b.lock:
                    st = {"stats": dict(b.stats), "motors": {
                        str(m.id): {"joint": m.joint, "pos": m.pos, "vel": m.vel, "torque": m.torque,
                                    "enabled": m.enabled, "mode": m.regs.get(10),
                                    "kp": m.cmd[2], "kd": m.cmd[3], "tau_ff": m.cmd[4]}
                        for m in motors}}
                tmp = a.status_file + ".tmp"
                with open(tmp, "w") as f:
                    json.dump(st, f)
                os.replace(tmp, a.status_file)
    except KeyboardInterrupt:
        pass
    finally:
        b.running = False
        if os.path.lexists(a.link):
            os.unlink(a.link)


if __name__ == "__main__":
    sys.exit(main())
