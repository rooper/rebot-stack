"""Motor backends: real Damiao motors via motorbridge, or an in-process simulator.

Both work in *motor* units (rad, rad/s, Nm); the driver maps to joint units.
"""

import math
import threading
import time
from dataclasses import dataclass


@dataclass
class MotorReading:
    pos: float = 0.0
    vel: float = 0.0
    torque: float = 0.0
    status: int = -1          # 0 disabled, 1 enabled, 8..14 Damiao faults, -1 never heard
    fault: int = 0
    t_mos: float = 0.0
    t_rotor: float = 0.0
    age_s: float = math.inf
    seq: int = 0


DAMIAO_STATUS = {0: "disabled", 1: "enabled", 8: "over-voltage", 9: "under-voltage",
                 10: "over-current", 11: "MOS over-temperature", 12: "rotor over-temperature",
                 13: "lost communication", 14: "overload"}


class MotorbridgeBackend:
    """Damiao motors through motorbridge (dm-serial or SocketCAN)."""

    TIMEOUT_RID = 9          # Damiao register: CAN command timeout, in 50 us units (factory 4000 = 200 ms)

    def __init__(self, joints, port, transport="dm_serial", can_timeout_s=None):
        from motorbridge import Controller, Mode
        self._Mode = Mode
        if transport == "dm_serial":
            self.ctrl = Controller.from_dm_serial(port, 921600)
        elif transport == "socketcan":
            self.ctrl = Controller(port)
        else:
            raise ValueError(f"unknown transport {transport}")
        self.motors = [self.ctrl.add_damiao_motor(j.motor_id, j.feedback_id, j.model) for j in joints]
        self.names = [j.name for j in joints]
        if can_timeout_s:
            self.set_can_timeout(can_timeout_s)

    def set_can_timeout(self, seconds):
        """How long a motor keeps executing its last command when commands stop, before it disables
        itself (goes limp). Written to RAM on every connect (the motors power up at 200 ms) and read
        back; a motor that can't be set is an error, never a silent 200 ms."""
        want = int(round(seconds / 50e-6))
        bad = []
        for name, m in zip(self.names, self.motors):
            try:
                m.write_register_u32(self.TIMEOUT_RID, want)
                got = m.get_register_u32(self.TIMEOUT_RID, 500)
            except Exception as e:
                bad.append(f"{name}: {e}")
                continue
            if got != want:
                bad.append(f"{name}: wrote {want}, reads {got}")
        if bad:
            raise RuntimeError(f"could not set the motors' CAN timeout to {seconds} s: " + "; ".join(bad)
                               + ". Is 24 V power on and every motor replying?")

    def request_feedback(self):
        for m in self.motors:
            m.request_feedback()

    def read(self):
        out = []
        for m in self.motors:
            s = m.get_state_snapshot()
            if s is None:
                out.append(MotorReading())
                continue
            st = s.state
            out.append(MotorReading(st.pos, st.vel, st.torq, st.status_code, st.fault_code,
                                    st.t_mos, st.t_rotor, s.feedback_age_s, s.feedback_sequence))
        return out

    def ensure_mit(self, i):
        self.motors[i].ensure_mode(self._Mode.MIT, 1000)

    def enable(self, i):
        self.motors[i].enable()

    def disable(self, i):
        self.motors[i].disable()

    def clear_error(self, i):
        self.motors[i].clear_error()

    def send_mit(self, i, pos, vel, kp, kd, tau):
        self.motors[i].send_mit(pos, vel, kp, kd, tau)

    def close(self):
        for m in self.motors:
            try:
                m.close()
            except Exception:
                pass
        try:
            self.ctrl.close_bus()
            self.ctrl.close()
        except Exception:
            pass


class SimBackend:
    """Rigid single-axis motor models with optional URDF gravity (Pinocchio), 1 kHz physics.

    Disabled or timed-out motors go limp and gravity pulls the joints, like the real arm.
    """

    def __init__(self, joints, gravity_fn=None, init=None, motor_timeout_s=1.0, contacts=()):
        self.joints = joints
        self.gravity_fn = gravity_fn   # joint-space gravity, motor units, from motor positions
        self.n = len(joints)
        self.pos = [0.0] * self.n
        self.vel = [0.0] * self.n
        self.tau = [0.0] * self.n
        self.enabled = [False] * self.n
        self.mit = [False] * self.n
        self.cmd = [(0.0, 0.0, 0.0, 0.0, 0.0)] * self.n
        self.last_cmd = [0.0] * self.n
        self.seq = [0] * self.n
        self.stamp = [time.monotonic()] * self.n
        self.inertia = [0.02 if j.model.startswith("4340") else 0.004 for j in joints]
        self.tmax = [28.0 if j.model.startswith("4340") else 10.0 for j in joints]
        self.timeout = motor_timeout_s
        # mechanical end stops just past the soft limits (motor units)
        self.stops = []
        for j in joints:
            a, b = j.to_motor(j.min), j.to_motor(j.max)
            lo, hi = min(a, b), max(a, b)
            self.stops.append((lo - 0.005, hi + 0.005))
        self.lock = threading.Lock()
        self.timeouts = 0
        if init:
            for i, x in enumerate(init):
                self.pos[i] = x
        # self-contact stops: (i, lo, hi, [(k, lo_k, hi_k), ...]) in motor units, active when all conditions hold
        names = [j.name for j in joints]
        self.contacts = []
        for c in contacts:
            i, j = names.index(c["joint"]), joints[names.index(c["joint"])]
            lo = j.to_motor(c["min"]) if "min" in c else -math.inf
            hi = j.to_motor(c["max"]) if "max" in c else math.inf
            if j.scale < 0:
                lo, hi = -hi if hi != math.inf else -math.inf, -lo if lo != -math.inf else math.inf
            cond = [(names.index(k), *sorted((joints[names.index(k)].to_motor(a), joints[names.index(k)].to_motor(b))))
                    for k, (a, b) in c.get("when", {}).items()]
            self.contacts.append((i, lo, hi, cond))
        self.block = {}      # test hook: i -> position the joint is jammed at
        self.mute = set()    # test hook: motors that stop replying (and stop receiving)
        self.drop_enable = {}  # test hook: motor index -> number of enable frames to lose
        self.extra_load = {}   # test hook: motor index -> torque (Nm) the gravity model does not know about
        self.drop_disable = {}  # test hook: motor index -> number of disable frames to lose
        self.latched = set()    # motors reporting 13 (lost communication) until clear_error
        self.max_abs_vel = [0.0] * self.n
        self.running = True
        self.thread = threading.Thread(target=self._physics, daemon=True)
        self.thread.start()

    def _physics(self, dt=0.001):
        t_next = time.monotonic()
        while self.running:
            t_next += dt
            now = time.monotonic()
            with self.lock:
                g = self.gravity_fn(self.pos) if self.gravity_fn else [0.0] * self.n
                for i in range(self.n):
                    if self.enabled[i] and now - self.last_cmd[i] > self.timeout:
                        self.enabled[i] = False
                        self.timeouts += 1
                    t = 0.0
                    if self.enabled[i] and self.mit[i]:
                        p, v, kp, kd, tff = self.cmd[i]
                        t = kp * (p - self.pos[i]) + kd * (v - self.vel[i]) + tff
                        t = max(-self.tmax[i], min(self.tmax[i], t))
                    self.tau[i] = t
                    acc = (t - g[i] - self.extra_load.get(i, 0.0) - 0.5 * self.vel[i]) / self.inertia[i]
                    self.vel[i] = max(-30.0, min(30.0, self.vel[i] + acc * dt))
                    self.pos[i] += self.vel[i] * dt
                    if i in self.block:
                        self.pos[i], self.vel[i] = self.block[i], 0.0
                    self.max_abs_vel[i] = max(self.max_abs_vel[i], abs(self.vel[i]))
                    lo, hi = self.stops[i]
                    for ci, clo, chi, cond in self.contacts:
                        if ci == i and all(a <= self.pos[k] <= b for k, a, b in cond):
                            lo, hi = max(lo, clo), min(hi, chi)
                    if self.pos[i] < lo or self.pos[i] > hi:
                        self.pos[i] = min(max(self.pos[i], lo), hi)
                        self.vel[i] = 0.0
            time.sleep(max(0.0, t_next - time.monotonic()))

    def _reply(self, i):
        if i in self.mute:
            return
        self.seq[i] += 1
        self.stamp[i] = time.monotonic()

    def request_feedback(self):
        with self.lock:
            for i in range(self.n):
                self._reply(i)

    def read(self):
        now = time.monotonic()
        with self.lock:
            return [MotorReading(self.pos[i], self.vel[i], self.tau[i],
                                 13 if i in self.latched else (1 if self.enabled[i] else 0), 0,
                                 30.0, 28.0, now - self.stamp[i], self.seq[i]) for i in range(self.n)]

    def ensure_mit(self, i):
        with self.lock:
            self.mit[i] = True

    def enable(self, i):
        with self.lock:
            if self.drop_enable.get(i, 0) > 0:
                self.drop_enable[i] -= 1
                return
            self.enabled[i] = True
            self.cmd[i] = (self.pos[i], 0.0, 0.0, 0.0, 0.0)
            self.last_cmd[i] = time.monotonic()
            self._reply(i)

    def disable(self, i):
        with self.lock:
            if self.drop_disable.get(i, 0) > 0:
                self.drop_disable[i] -= 1
                return
            self.enabled[i] = False
            self._reply(i)

    def clear_error(self, i):
        with self.lock:
            self.latched.discard(i)
            self._reply(i)

    def send_mit(self, i, pos, vel, kp, kd, tau):
        with self.lock:
            if i in self.mute:
                return
            self.cmd[i] = (pos, vel, min(kp, 500.0), min(kd, 5.0), tau)
            self.last_cmd[i] = time.monotonic()
            self._reply(i)

    def close(self):
        self.running = False
