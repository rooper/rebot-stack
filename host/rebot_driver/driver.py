"""Real-time arm driver: MIT impedance control with gravity feedforward and a safety state machine.

Modes
  IDLE      motors disabled (limp), feedback polled every cycle
  ENABLING  motors enabled, stiffness ramps 0 -> full while holding the measured pose
  ACTIVE    tracking setpoints (stream or direct goal); no fresh setpoint -> decelerate and HOLD
  HOMING    moving to the home pose (park = home then disable)
  FAULT     holding the pose measured at the fault; needs clear()

Safety invariants
  * Nothing ever disables torque except disable() (at home, or forced) and park().
  * Setpoint loss, faults, following errors and bad setpoints all HOLD, never go limp.
  * Targets are always clamped to joint limits and rate/acceleration limited.
  * A setpoint stream is only accepted if it starts at the arm's current target.
  * Motor-side comm loss (motor's own CAN timeout, safety.motor_can_timeout_s) is the one case the
    driver cannot prevent; it is detected and reported loudly.
"""

import enum
import json
import math
import os
import threading
import time
from collections import deque

from .backends import DAMIAO_STATUS


class Mode(enum.IntEnum):
    IDLE = 0
    ENABLING = 1
    ACTIVE = 2
    HOMING = 3
    FAULT = 4


class DriverError(Exception):
    """Refused command; message is meant for the operator/agent."""


class Driver:
    def __init__(self, cfg, backend, gravity=None, log_dir=None, clock=time.monotonic):
        self.cfg = cfg
        self.backend = backend
        self.gravity = gravity
        self.clock = clock
        self.n = len(cfg.joints)
        self.dt = 1.0 / cfg.rate_hz
        self.grav_idx = [i for i, j in enumerate(cfg.joints) if j.gravity]
        self.lock = threading.RLock()
        self.mode = Mode.IDLE
        self.message = "idle (torque off)"
        self.fault = ""
        self.meas = [0.0] * self.n      # joint units
        self.meas_report = [0.0] * self.n  # meas clamped onto limits when within tolerance (for planners)
        self.meas_vel = [0.0] * self.n
        self.effort = [0.0] * self.n
        self.readings = []
        self.target = [0.0] * self.n    # rate-limited command (joint units)
        self.tvel = [0.0] * self.n
        self.hold = [0.0] * self.n      # goal when no setpoint
        self.gain = 0.0                 # stiffness scale (ramp)
        self.enable_t0 = 0.0
        self.enabled = False
        self.have_feedback = False
        self.last_seq = [None] * self.n
        self.miss = [0] * self.n
        self.seen_enabled = [False] * self.n   # motor has acked enable since the last enable()
        self.sp_rx_t = 0.0                      # arrival time of the last streamed setpoint
        self.sp_gap_max = 0.0                   # longest gap between setpoints while captured (s)
        self.integ = [0.0] * self.n             # integral torque (Nm, joint units), see _integrate
        self.idle_fix_t = [0.0] * self.n        # last disable / clear_error resend while idle
        self.latched_since = [0.0] * self.n     # when a motor first reported 13 while idle
        self.enable_retry_t = [0.0] * self.n
        self.comm_ok = False
        self.comm_msg = "waiting for motors"
        # setpoints
        self.sp = None                  # (pos list, vel list or None, time)
        self.sp_buf = deque(maxlen=200)  # (source time, pos, vel) of the stream, for timed playback
        self.sp_off = None              # host clock - source clock, from the fastest packets
        self.sp_play_off = None         # the offset playback uses: follows sp_off at a bounded rate
        self.sp_off_t = 0.0
        self.sp_late_ms = deque(maxlen=2500)  # how late each setpoint arrived vs the fastest one
        self.captured = False
        self.stream_error = ""
        self.direct_goal = None         # (pos list, speed scale) from move_joints()
        self.park_after_home = False
        self.park_stage = 0
        self.home_stage = 0
        self.home_speed = cfg.safety.home_speed_rad_s
        self.max_acc = [getattr(j, "max_acc", 0) or 4.0 * j.max_vel for j in cfg.joints]
        # stats
        self.cycles = 0
        self.overruns = 0
        self.cycle_ms = deque(maxlen=500)
        self.gap_ms = deque(maxlen=2500)     # time between cycle starts
        self.gaps_over_20ms = 0
        self.gap_max_ms = 0.0
        self.gap_max_torque_ms = 0.0   # only gaps while motors are enabled can trip their CAN timeout
        self.events = deque(maxlen=200)
        self.log_path = None
        if log_dir:
            import queue
            os.makedirs(log_dir, exist_ok=True)
            self.log_path = os.path.join(log_dir, time.strftime("driver-%Y%m%d-%H%M%S.jsonl"))
            self._log_q = queue.SimpleQueue()
            threading.Thread(target=self._log_writer, name="rebot-log", daemon=True).start()
        self.running = False
        self.thread = None
        self.state_listeners = []
        self.event("start", robot=cfg.robot, backend=type(backend).__name__)

    # ------------------------------------------------------------------ logging
    def event(self, kind, **kw):
        """Record an event. Never blocks: file I/O happens on a writer thread, because a disk
        stall inside the control loop would trip the motors' CAN timeout."""
        e = {"t": time.time(), "event": kind, **kw}
        self.events.append(e)
        if self.log_path:
            self._log_q.put(e)

    def _log_writer(self):
        with open(self.log_path, "a") as f:
            while True:
                e = self._log_q.get()
                if e is None:
                    return
                f.write(json.dumps(e) + "\n")
                if self._log_q.empty():
                    f.flush()

    # ------------------------------------------------------------------ loop
    def start(self):
        self.running = True
        self._beat = self.clock()
        self.thread = threading.Thread(target=self._run, name="rebot-driver", daemon=True)
        self.thread.start()
        threading.Thread(target=self._stall_watch, name="rebot-stall-watch", daemon=True).start()

    def _stall_watch(self, limit_s=0.06):
        """Diagnostics: if the control loop stops beating, record where every thread is."""
        import sys, traceback
        dumped = False
        while self.running:
            time.sleep(0.01)
            late = self.clock() - self._beat
            if late > limit_s and not dumped:
                stacks = {t.name: "".join(traceback.format_stack(sys._current_frames().get(t.ident)))[-1500:]
                          for t in threading.enumerate() if t.ident in sys._current_frames()}
                self.event("loop_stall", late_ms=round(late * 1000, 1), stacks=stacks)
                dumped = True
            elif late < limit_s:
                dumped = False

    def stop_loop(self):
        self.running = False
        if self.thread:
            self.thread.join(2.0)

    def _run(self):
        from .rt import harden_thread
        self.event("thread", timing=harden_thread())
        t_next = self.clock()
        t_prev = None
        while self.running:
            t0 = self.clock()
            if t_prev is not None:
                g = (t0 - t_prev) * 1000
                self.gap_ms.append(g)
                self.gap_max_ms = max(self.gap_max_ms, g)
                if self.enabled and self.mode != Mode.ENABLING:
                    self.gap_max_torque_ms = max(self.gap_max_torque_ms, g)
                if g > 20:
                    self.gaps_over_20ms += 1
            t_prev = t0
            self._beat = t0
            try:
                self.step()
            except Exception as e:  # never die silently with torque on
                with self.lock:
                    self._to_fault(f"driver exception: {type(e).__name__}: {e}")
            el = self.clock() - t0
            self.cycle_ms.append(el * 1000)
            t_next += self.dt
            slack = t_next - self.clock()
            if slack < -0.5 * self.dt:
                # late: resync instead of running the missed cycles back to back. A burst advances the
                # target several cycles within ~1 ms, a step the stiff gains turn into a torque spike;
                # after a resync the tracker catches up on the goal smoothly within its accel limit.
                self.overruns += 1
                t_next = self.clock()
            elif slack > 0:
                if self.enabled and slack > 0.0015:   # sleep, then spin the last ~1.2 ms (macOS wake jitter)
                    time.sleep(slack - 0.0012)
                    while self.clock() < t_next:
                        pass
                elif self.enabled:
                    while self.clock() < t_next:
                        pass
                else:
                    time.sleep(slack)

    def wait_cycles(self, k=2):
        c = self.cycles
        t0 = time.monotonic()
        while self.cycles < c + k and time.monotonic() - t0 < 2.0:
            time.sleep(self.dt / 2)

    def step(self):
        with self.lock:
            self._read()
            self._update()
            self._send()
            self.cycles += 1
        for cb in list(self.state_listeners):
            try:
                cb()
            except Exception:
                pass

    # ------------------------------------------------------------------ read / health
    def _read(self):
        rd = self.backend.read()
        self.readings = rd
        s = self.cfg.safety
        problems = []
        for i, (j, r) in enumerate(zip(self.cfg.joints, rd)):
            fresh = r.seq != self.last_seq[i] and r.age_s < s.feedback_timeout_s
            self.last_seq[i] = r.seq
            if r.status < 0:
                self.miss[i] = s.feedback_miss_limit + 1
            elif fresh:
                self.miss[i] = 0
            else:
                self.miss[i] += 1
            if r.status >= 0:
                if j.wrap and not self.enabled:   # re-pick the turn only with torque off, so commands never jump
                    # whole encoder turns that put the reading nearest the middle of the joint's range
                    raw, period, mid = r.pos * j.scale + j.offset, 2 * math.pi * abs(j.scale), (j.min + j.max) / 2
                    j.turns = period * round((raw - mid) / period)
                self.meas[i] = j.to_joint(r.pos)
                self.meas_vel[i] = r.vel * j.scale
                self.effort[i] = r.torque / j.scale
            if not self.enabled and r.status in (1, 13) and fresh:
                # torque is meant to be off. A motor still enabled missed its disable frame; one
                # reporting 13 timed out after commands stopped (not a hardware fault). Fix both.
                now = self.clock()
                if now - self.idle_fix_t[i] > 0.05:
                    self.idle_fix_t[i] = now
                    (self.backend.disable if r.status == 1 else self.backend.clear_error)(i)
                if r.status == 13:
                    self.latched_since[i] = self.latched_since[i] or now
                    if now - self.latched_since[i] < 1.0:
                        continue          # give the clear a moment before calling it a fault
            else:
                self.latched_since[i] = 0.0
            if self.miss[i] > s.feedback_miss_limit:
                problems.append(f"{j.name} (motor {j.motor_id}) not replying")
            elif r.status >= 8:
                problems.append(f"{j.name} motor fault: {DAMIAO_STATUS.get(r.status, r.status)}")
            elif max(r.t_mos, r.t_rotor) > s.temperature_limit_c:
                problems.append(f"{j.name} temperature {max(r.t_mos, r.t_rotor):.0f} C > {s.temperature_limit_c:.0f} C")
            elif self.enabled and self.mode != Mode.IDLE and r.status == 1:
                self.seen_enabled[i] = True
            elif self.enabled and self.mode != Mode.IDLE and r.status == 0 and self.cycles > 0:
                now = self.clock()
                if self.seen_enabled[i]:
                    problems.append(f"{j.name} motor disabled itself (CAN timeout or fault)")
                elif now - self.enable_t0 < s.enable_ack_timeout_s:
                    # an enable frame can be lost on the bus: resend until the motor acks it
                    if now - self.enable_retry_t[i] > 0.02:
                        self.enable_retry_t[i] = now
                        self.backend.enable(i)
                else:
                    problems.append(f"{j.name} motor did not acknowledge enable within "
                                    f"{s.enable_ack_timeout_s:.1f} s")
        tol = s.limit_tolerance_rad
        for i, j in enumerate(self.cfg.joints):
            m = self.meas[i]
            self.meas_report[i] = min(max(m, j.min), j.max) if j.min - tol <= m <= j.max + tol else m
        was_ok = self.comm_ok
        self.comm_ok = not problems
        self.comm_msg = "; ".join(problems) if problems else "all motors replying"
        if all(r.status >= 0 for r in rd):
            self.have_feedback = True
        if problems and self.mode not in (Mode.IDLE, Mode.FAULT):
            self._to_fault(self.comm_msg)
        if problems and was_ok:
            self.event("comm", message=self.comm_msg)

    # ------------------------------------------------------------------ state machine
    def _update(self):
        now = self.clock()
        s = self.cfg.safety
        if self.mode == Mode.IDLE:
            self.target = list(self.meas)
            self.tvel = [0.0] * self.n
            self.hold = list(self.meas)
            return
        if self.mode == Mode.ENABLING:
            self.gain = min(1.0, (now - self.enable_t0) / max(s.enable_ramp_s, 1e-6))
            for i, j in enumerate(self.cfg.joints):
                if j.gravity and abs(self.meas[i] - self.target[i]) > s.enable_drift_rad:
                    self._to_fault(f"{j.name} drifted {self.meas[i] - self.target[i]:+.3f} rad while enabling "
                                   "(gravity model, payload or gains wrong?)")
                    return
            if self.gain >= 1.0:
                self.mode = Mode.ACTIVE
                self.message = "active: holding"
                self.event("active")
            return
        self.gain = 1.0
        goal, vff, vmax_scale = list(self.hold), [0.0] * self.n, 1.0
        if self.mode == Mode.ACTIVE:
            sp = self.sp
            fresh = sp is not None and now - sp[2] < s.setpoint_timeout_s
            if fresh and self.captured:
                # A loaded host delivers the stream in bursts. Ride through short gaps by carrying the
                # last setpoint forward at its velocity (bounded), so a move doesn't brake at every late
                # packet and surge when it lands. Past stream_extrapolate_s the goal stops and the arm
                # decelerates onto it; past setpoint_timeout_s it holds.
                played = self._playback(now) if s.stream_delay_s > 0 and self.sp_off is not None else None
                if played is not None:
                    goal, vff = played
                else:
                    age = now - sp[2]
                    if sp[1] and age < s.stream_extrapolate_s:
                        goal = [p + v * age for p, v in zip(sp[0], sp[1])]
                        vff = list(sp[1])
                    else:
                        goal, vff = list(sp[0]), [0.0] * self.n
                    if sp[1] and age >= s.stream_extrapolate_s:
                        goal = [p + v * s.stream_extrapolate_s for p, v in zip(sp[0], sp[1])]
                self.hold = list(self.target)
            elif self.captured and not fresh:
                self.captured = False
                self.hold = list(self.target)
                goal = list(self.hold)
                self.message = "active: holding (setpoint stream stopped)"
                self.event("stream_lost")
            elif self.direct_goal is not None:
                goal, vmax_scale = list(self.direct_goal[0]), self.direct_goal[1]
                if self._reached(goal):
                    self.hold = list(goal)
                    self.direct_goal = None
                    self.message = "active: holding (move complete)"
        elif self.mode == Mode.HOMING:
            pose = dict(self.cfg.home)
            order = self.cfg.home_order
            if self.home_stage < len(order):    # joints of later stages hold where they are
                later = {n for g in order[self.home_stage + 1:] for n in g}
                for i, j in enumerate(self.cfg.joints):
                    if j.name in later:
                        pose[j.name] = self.hold[i]
            if self.park_stage == 1:
                pose.update(self.cfg.park_rest)
            goal = [pose.get(j.name, self.meas[i]) if j.gravity else self.target[i]
                    for i, j in enumerate(self.cfg.joints)]
            vmax_scale = None if self.park_stage == 0 else 0.3
            if self._reached(goal, tol=0.01 if self.park_stage == 0 else 0.004):
                self.hold = list(goal)
                if self.home_stage < len(order) - 1:
                    self.home_stage += 1             # next stage starts on the next cycle
                elif self.park_after_home and self.park_stage == 0 and self.cfg.park_rest:
                    self.park_stage = 1          # lower onto the rest contact, then torque off
                    self.message = "parking: lowering onto rest"
                elif self.park_after_home:
                    self._disable("parked at home")
                    return
                else:
                    self.mode = Mode.ACTIVE
                    self.message = "active: holding at home"
                    self.event("homed")
        elif self.mode == Mode.FAULT:
            goal = list(self.hold)
        self._track(goal, vff, vmax_scale)
        # following error (jam / collision): hold where we are, loudly
        if self.mode in (Mode.ACTIVE, Mode.HOMING):
            for i, j in enumerate(self.cfg.joints):
                if j.following_check and abs(self.target[i] - self.meas[i]) > s.following_error_rad:
                    self._to_fault(f"{j.name} following error {abs(self.target[i] - self.meas[i]):.3f} rad "
                                   f"(limit {s.following_error_rad}); collision or jam?")
                    break

    def _playback(self, now):
        """The stream's reference at (now - stream_delay_s) on the source clock: cubic Hermite between
        the two setpoints around it (they carry velocity), so the motors see the controller's own
        smooth timing instead of packet arrival times. Past the newest setpoint it carries on at its
        velocity for stream_extrapolate_s, then stops there (the tracker decelerates onto it)."""
        s = self.cfg.safety
        buf = self.sp_buf
        if not buf:
            return None
        # Play on a smoothed offset: when a faster packet lowers the estimate, the playback clock
        # speeds up by at most 5% until it catches up, instead of jumping ahead (a jolt) in one cycle.
        if self.sp_play_off is None:
            self.sp_play_off = self.sp_off
        else:
            step = 0.05 * self.dt
            self.sp_play_off += min(max(self.sp_off - self.sp_play_off, -step), step)
        tp = now - self.sp_play_off - s.stream_delay_s
        while len(buf) > 2 and buf[1][0] <= tp:
            buf.popleft()
        t0, p0, v0 = buf[0]
        if tp <= t0:
            return list(p0), [0.0] * self.n
        if len(buf) >= 2 and tp <= buf[1][0]:
            t1, p1, v1 = buf[1]
            h = t1 - t0
            if h <= 1e-6:
                return list(p1), list(v1) if v1 else [0.0] * self.n
            u = (tp - t0) / h
            if v0 is None or v1 is None:
                return [a + (b - a) * u for a, b in zip(p0, p1)], [(b - a) / h for a, b in zip(p0, p1)]
            h00, h10, h01, h11 = 2*u**3 - 3*u**2 + 1, u**3 - 2*u**2 + u, -2*u**3 + 3*u**2, u**3 - u**2
            d00, d10, d01, d11 = 6*u**2 - 6*u, 3*u**2 - 4*u + 1, -6*u**2 + 6*u, 3*u**2 - 2*u
            pos = [h00*a + h10*h*va + h01*b + h11*h*vb for a, va, b, vb in zip(p0, v0, p1, v1)]
            vel = [(d00*a + d10*h*va + d01*b + d11*h*vb) / h for a, va, b, vb in zip(p0, v0, p1, v1)]
            return pos, vel
        tl, pl, vl = buf[-1]
        if vl is None:
            return list(pl), [0.0] * self.n
        age = tp - tl
        if age < s.stream_extrapolate_s:
            return [p + v * age for p, v in zip(pl, vl)], list(vl)
        return [p + v * s.stream_extrapolate_s for p, v in zip(pl, vl)], [0.0] * self.n

    def _reached(self, goal, tol=0.005):
        return all(abs(g - t) < tol for g, t in zip(goal, self.target)) and all(abs(v) < 0.02 for v in self.tvel)

    def _track(self, goal, vff, vmax_scale):
        """Per-joint velocity/acceleration-limited tracker with stopping-distance guarantee."""
        dt = self.dt
        for i, j in enumerate(self.cfg.joints):
            vmax = j.max_vel
            if vmax_scale is None:  # homing speed (rad/s), gripper keeps its own
                vmax = min(vmax, self.home_speed) if j.gravity else vmax
            elif vmax_scale:
                vmax = vmax * min(1.0, max(0.05, vmax_scale))
            amax = self.max_acc[i]
            g = min(max(goal[i], j.min), j.max)
            err = g - self.target[i]
            k = 12.0
            vdes = vff[i] + math.copysign(min(k * abs(err), math.sqrt(2 * amax * abs(err))), err)
            vdes = min(max(vdes, -vmax), vmax)
            dv = min(max(vdes - self.tvel[i], -amax * dt), amax * dt)
            self.tvel[i] += dv
            nt = self.target[i] + self.tvel[i] * dt
            if j.max_lead > 0:  # force limit: never lead the measured position by more than max_lead
                lim = min(max(nt, self.meas[i] - j.max_lead), self.meas[i] + j.max_lead)
                if lim != nt:
                    nt, self.tvel[i] = lim, 0.0   # blocked: no velocity push either
            clamped = min(max(nt, j.min), j.max)
            if clamped != nt:
                self.tvel[i] = 0.0
            self.target[i] = clamped

    def _integrate(self):
        """Slow, bounded integral torque that removes the steady-state error the gravity model leaves
        (J3 settled 18-30 mrad short on the real arm, ~6 mm at the fingertips). Integrates only while
        the target is nearly still and the error is small, so it cannot wind up against a jam or push
        through a collision; the following-error fault is unchanged."""
        s = self.cfg.safety
        if not (self.enabled and self.mode in (Mode.ACTIVE, Mode.HOMING) and self.gain >= 1.0):
            return
        for i, j in enumerate(self.cfg.joints):
            if not j.gravity or s.integral_time_s <= 0:
                continue
            err = self.target[i] - self.meas[i]
            if abs(err) > 0.1 or abs(err) < s.integral_deadband_rad:
                continue      # jammed, or close enough (static friction would make it hunt)
            rate = 1.0 if abs(self.tvel[i]) <= 0.05 else s.integral_moving_scale
            if rate <= 0:
                continue      # moving: inertia lag is not a gravity error; don't wind up on it
            imax = s.integral_max_nm_4310 if j.model.startswith("4310") else s.integral_max_nm_4340
            self.integ[i] = min(max(self.integ[i] + rate * j.kp / s.integral_time_s * err * self.dt, -imax), imax)

    def _to_fault(self, why):
        if self.mode == Mode.FAULT and self.fault:
            return
        prev = self.mode
        self.fault = why
        self.captured = False
        self.direct_goal = None
        self.park_after_home = False
        self.sp = None
        if self.enabled:
            self.mode = Mode.FAULT
            self.hold = list(self.meas)
            self.target = list(self.meas)
            self.tvel = [0.0] * self.n
            self.message = f"FAULT (holding): {why}"
        else:
            self.mode = Mode.IDLE
            self.message = f"FAULT: {why}"
        self.event("fault", reason=why, prev=prev.name)

    # ------------------------------------------------------------------ send
    def _send(self):
        if not self.enabled:
            self.backend.request_feedback()
            return
        tau_g = [0.0] * self.n
        if self.gravity is not None and self.grav_idx:
            g = self.gravity([self.meas[i] for i in self.grav_idx])
            for k, i in enumerate(self.grav_idx):
                tau_g[i] = g[k]
        self._integrate()
        for i, j in enumerate(self.cfg.joints):
            tau_m = (tau_g[i] + self.integ[i]) * j.scale
            lim = 9.0 if j.model.startswith("4310") else 25.0
            tau_m = min(max(tau_m, -lim), lim)
            self.backend.send_mit(i, j.to_motor(self.target[i]), self.tvel[i] / j.scale,
                                  j.kp * self.gain, j.kd, tau_m)

    # ------------------------------------------------------------------ commands
    def enable(self, confirm=""):
        s = self.cfg.safety
        with self.lock:
            if confirm != s.enable_confirm:
                raise DriverError(f"enable needs confirm='{s.enable_confirm}'")
            if self.mode != Mode.IDLE:
                raise DriverError(f"already enabled (mode {self.mode.name})")
            if not self.have_feedback or not self.comm_ok:
                raise DriverError(f"motors not ready: {self.comm_msg}. Is 24 V power on?")
            for i, j in enumerate(self.cfg.joints):
                tol = s.limit_tolerance_rad if j.gravity else 0.01
                if not (j.min - tol <= self.meas[i] <= j.max + tol):
                    raise DriverError(f"{j.name} at {self.meas[i]:.3f} is outside its limits "
                                      f"[{j.min}, {j.max}]; move it by hand first")
        # register I/O can take ~100 ms per motor: do it without stalling the control loop
        for i, j in enumerate(self.cfg.joints):
            try:
                self.backend.ensure_mit(i)
            except Exception as e:
                raise DriverError(f"{j.name}: could not switch to MIT mode: {e}") from e
        with self.lock:
            if self.mode != Mode.IDLE:
                raise DriverError(f"mode changed during enable ({self.mode.name})")
            self.target = [min(max(m, j.min), j.max) for m, j in zip(self.meas, self.cfg.joints)]
            self.hold = list(self.target)
            self.tvel = [0.0] * self.n
            self.gain = 0.0
            self.fault = ""
            self.captured = False
            self.sp = None
            self.stream_error = ""
            self.direct_goal = None
            self.enable_t0 = self.clock()
            self.seen_enabled = [False] * self.n
            self.enable_retry_t = [self.enable_t0] * self.n
            self.integ = [0.0] * self.n
            for i in range(self.n):
                self.backend.enable(i)
            self.enabled = True
            self.mode = Mode.ENABLING
            self.message = "enabling: stiffness ramping"
            self.event("enable")

    def _disable(self, why):
        for i in range(self.n):
            try:
                self.backend.disable(i)
            except Exception:
                pass
        self.enabled = False
        self.mode = Mode.IDLE
        self.gain = 0.0
        self.integ = [0.0] * self.n
        self.captured = False
        self.park_after_home = False
        self.direct_goal = None
        self.message = f"idle (torque off): {why}"
        self.event("disable", reason=why)

    def at_home(self):
        tol = self.cfg.safety.home_tolerance_rad
        return all(abs(self.meas[i] - self.cfg.home.get(j.name, 0.0)) <= tol
                   for i, j in enumerate(self.cfg.joints) if j.gravity)

    def disable(self, force=False):
        with self.lock:
            if self.mode == Mode.IDLE:
                return "already idle"
            if not force and not self.at_home():
                far = [f"{j.name} {self.meas[i]:+.2f}" for i, j in enumerate(self.cfg.joints)
                       if j.gravity and abs(self.meas[i] - self.cfg.home.get(j.name, 0)) > self.cfg.safety.home_tolerance_rad]
                raise DriverError("arm is not at home, it would fall if torque is cut ("
                                  + ", ".join(far) + "). Use park (home, then disable) or force=true "
                                  "while supporting the arm.")
            self._disable("forced" if force else "at home")
            return "disabled"

    def home(self, park=False):
        with self.lock:
            if self.mode == Mode.IDLE:
                if park:
                    return "already idle"
                raise DriverError("not enabled")
            if self.mode == Mode.FAULT:
                raise DriverError(f"in fault: {self.fault}. clear() first")
            if self.mode == Mode.ENABLING:
                raise DriverError("still enabling; try again in a second")
            self.captured = False
            self.direct_goal = None
            self.mode = Mode.HOMING
            self.park_after_home = park
            self.park_stage = 0
            self.home_stage = 0
            self.hold = list(self.target)
            self.message = "parking: moving home, then torque off" if park else "homing"
            self.event("park" if park else "home")
            return self.message

    def hold_here(self):
        with self.lock:
            if self.mode in (Mode.ACTIVE, Mode.HOMING):
                self.captured = False
                self.direct_goal = None
                self.park_after_home = False
                self.mode = Mode.ACTIVE
                self.hold = list(self.target)  # tracker decelerates to a stop near here
                self.message = "active: holding (stop requested)"
                self.event("hold")
            return self.message

    def clear(self):
        with self.lock:
            if self.mode != Mode.FAULT and not self.fault:
                return "no fault"
            if not self.comm_ok:
                raise DriverError(f"cannot clear: {self.comm_msg}")
            self.fault = ""
            if self.enabled:
                self.mode = Mode.ACTIVE
                self.hold = list(self.meas)
                self.target = list(self.meas)
                self.tvel = [0.0] * self.n
                self.message = "active: holding (fault cleared)"
            else:
                self.message = "idle (torque off)"
            self.event("clear")
            return self.message

    def move_joints(self, positions, speed=0.5):
        """Direct goal (dict name->pos, or list). Smooth, limited; for simple clients without ROS."""
        with self.lock:
            if self.mode != Mode.ACTIVE:
                raise DriverError(f"not active (mode {self.mode.name}): {self.message}")
            if self.captured:
                raise DriverError("a setpoint stream (ROS controller) is in control; stop it first")
            goal = list(self.hold)
            if isinstance(positions, dict):
                unknown = set(positions) - set(self.cfg.names)
                if unknown:
                    raise DriverError(f"unknown joints {sorted(unknown)}")
                for i, nm in enumerate(self.cfg.names):
                    if nm in positions:
                        goal[i] = float(positions[nm])
            else:
                if len(positions) != self.n:
                    raise DriverError(f"need {self.n} positions")
                goal = [float(x) for x in positions]
            for i, j in enumerate(self.cfg.joints):
                if not (j.min <= goal[i] <= j.max):
                    raise DriverError(f"{j.name} goal {goal[i]:.3f} outside limits [{j.min}, {j.max}]")
            self.direct_goal = (goal, float(speed))
            self.message = "active: moving (direct goal)"
            self.event("move_joints", goal=goal, speed=speed)
            return "moving"

    GAIN_LIMITS = {"kp": (0.0, 500.0), "kd": (0.0, 5.0)}    # Damiao MIT ranges
    TUNABLE_SAFETY = {"integral_time_s": (0.02, 5.0), "integral_moving_scale": (0.0, 1.0),
                      "integral_deadband_rad": (0.0, 0.02)}

    def set_gains(self, joints=None, **safety):
        """Change motor gains and integral settings live (not saved to the config file). For tuning:
        joints = {name: {"kp": .., "kd": ..}}. Returns the current values of everything tunable."""
        with self.lock:
            for name, g in (joints or {}).items():
                if name not in self.cfg.names:
                    raise DriverError(f"unknown joint {name}")
                j = self.cfg.joints[self.cfg.names.index(name)]
                for k, v in g.items():
                    if k not in self.GAIN_LIMITS:
                        raise DriverError(f"unknown gain {k} (kp, kd)")
                    lo, hi = self.GAIN_LIMITS[k]
                    if not lo <= float(v) <= hi:
                        raise DriverError(f"{name} {k}={v} outside [{lo}, {hi}]")
                    setattr(j, k, float(v))
            for k, v in safety.items():
                if k not in self.TUNABLE_SAFETY:
                    raise DriverError(f"not tunable: {k} ({', '.join(self.TUNABLE_SAFETY)})")
                lo, hi = self.TUNABLE_SAFETY[k]
                if not lo <= float(v) <= hi:
                    raise DriverError(f"{k}={v} outside [{lo}, {hi}]")
                setattr(self.cfg.safety, k, float(v))
            self.event("gains", joints=joints or {}, **safety)
            return self.gains()

    def gains(self):
        return {"joints": {j.name: {"kp": j.kp, "kd": j.kd} for j in self.cfg.joints},
                **{k: getattr(self.cfg.safety, k) for k in self.TUNABLE_SAFETY}}

    def set_payload(self, mass, com=(0, 0, 0)):
        if self.gravity is None:
            raise DriverError("no gravity model")
        with self.lock:
            self.gravity.set_payload(float(mass), com)
            self.event("payload", mass=mass, com=list(com))

    def setpoint(self, pos, vel=None, t_src=None):
        """Streamed setpoint (joint units). Called by the UDP server at the client's rate. t_src is
        the client's clock when it computed the setpoint (any epoch, seconds), for timed playback."""
        now = self.clock()
        gap = now - self.sp_rx_t
        self.sp_rx_t = now
        if self.captured and gap > 0.1:
            self.sp_gap_max = max(self.sp_gap_max, gap)
            self.event("setpoint_gap", ms=round(gap * 1000, 1))
        with self.lock:
            if len(pos) != self.n or (vel is not None and len(vel) != self.n):
                self.stream_error = f"setpoint has {len(pos)} joints, expected {self.n}"
                return
            if any(not math.isfinite(x) for x in pos) or (vel and any(not math.isfinite(x) for x in vel)):
                self._to_fault("non-finite setpoint received")
                return
            if self.mode != Mode.ACTIVE:
                self.sp = None
                return
            if not self.captured:
                ref = self.target
                worst = max(range(self.n), key=lambda i: abs(pos[i] - ref[i]))
                d = abs(pos[worst] - ref[worst])
                if d > self.cfg.safety.capture_tolerance_rad:
                    msg = (f"setpoint stream starts {d:.3f} from the arm at {self.cfg.joints[worst].name}; "
                           f"refusing it (restart the controller so it starts from the current pose)")
                    if msg.split(";")[0][:40] != self.stream_error[:40]:
                        self.event("stream_refused", joint=self.cfg.joints[worst].name, dist=d)
                    self.stream_error = msg
                    self.sp = (list(pos), list(vel) if vel else None, now)
                    return
                self.captured = True
                self.direct_goal = None
                self.stream_error = ""
                self.message = "active: following setpoint stream"
                self.event("stream_captured")
                self.sp_buf.clear()
                self.sp_off = self.sp_play_off = None
            self.sp = (list(pos), list(vel) if vel else None, now)
            if t_src is not None and math.isfinite(t_src):
                self._buffer_setpoint(now, t_src, pos, vel)

    def _buffer_setpoint(self, now, t_src, pos, vel):
        buf = self.sp_buf
        if buf and not (0.0 < t_src - buf[-1][0] < 1.0):
            buf.clear()               # source clock jumped, went backwards, or the stream restarted
            self.sp_off = self.sp_play_off = None
        off = now - t_src
        if self.sp_off is None:
            self.sp_off, self.sp_off_t = off, now
        else:
            # The fastest packets give the clock offset. Let the estimate rise slowly (2 ms/s) so clock
            # drift and one unusually fast packet can't leave it wrong for long.
            self.sp_off = min(off, self.sp_off + 0.002 * (now - self.sp_off_t))
            self.sp_off_t = now
            self.sp_late_ms.append((off - self.sp_off) * 1000)
        buf.append((t_src, list(pos), list(vel) if vel else None))

    # ------------------------------------------------------------------ status
    def status(self):
        with self.lock:
            cm = sorted(self.cycle_ms)
            lm = sorted(self.sp_late_ms)
            joints = []
            for i, j in enumerate(self.cfg.joints):
                r = self.readings[i] if i < len(self.readings) else None
                joints.append({
                    "name": j.name, "pos": round(self.meas_report[i], 5), "pos_raw": round(self.meas[i], 5), "vel": round(self.meas_vel[i], 4),
                    "effort": round(self.effort[i], 3), "target": round(self.target[i], 5),
                    "i_torque": round(self.integ[i], 3),
                    "min": j.min, "max": j.max,
                    "status": DAMIAO_STATUS.get(r.status, r.status) if r and r.status >= 0 else "no reply",
                    "temp_c": max(r.t_mos, r.t_rotor) if r and r.status >= 0 else None,
                    "missed": self.miss[i]})
            return {
                "robot": self.cfg.robot, "mode": self.mode.name, "message": self.message,
                "fault": self.fault, "enabled": self.enabled, "comm_ok": self.comm_ok,
                "comm": self.comm_msg, "stream_captured": self.captured, "stream_error": self.stream_error,
                "at_home": self.at_home(), "joints": joints,
                "loop": {"rate_hz": self.cfg.rate_hz, "cycles": self.cycles, "overruns": self.overruns,
                         "cycle_ms_p50": round(cm[len(cm) // 2], 3) if cm else None,
                         "cycle_ms_p99": round(cm[int(len(cm) * 0.99)], 3) if cm else None,
                         "gap_ms_p99": round(sorted(self.gap_ms)[int(len(self.gap_ms) * 0.99)], 2) if self.gap_ms else None,
                         "gap_ms_max": round(self.gap_max_ms, 1),
                         "gap_ms_max_torque_on": round(self.gap_max_torque_ms, 1), "gaps_over_20ms": self.gaps_over_20ms,
                         "setpoint_gap_ms_max": round(self.sp_gap_max * 1000, 1),
                         # setpoint lateness vs the fastest packet; playback absorbs up to stream_delay_s
                         **({"setpoint_late_ms_p50": round(lm[len(lm) // 2], 2),
                             "setpoint_late_ms_p99": round(lm[int(len(lm) * 0.99)], 2),
                             "setpoint_late_ms_max": round(lm[-1], 2)} if lm else {})},
            }

    def info(self):
        return {"robot": self.cfg.robot, "joints": [
            {"name": j.name, "min": j.min, "max": j.max, "max_vel": j.max_vel} for j in self.cfg.joints],
            "home": self.cfg.home, "rate_hz": self.cfg.rate_hz,
            "enable_confirm": self.cfg.safety.enable_confirm}
