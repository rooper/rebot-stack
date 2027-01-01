"""Driver behaviour against the simulated arm (gravity, end stops, motor timeouts)."""

import json
import math
import os
import socket
import time
import urllib.request

import pytest

from rebot_driver import config, protocol
from rebot_driver.__main__ import build
from rebot_driver.driver import Driver, DriverError, Mode
from rebot_driver.server import UdpServer, make_http

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, "..", "config", "b601_dm.yaml")
CONFIRM = "B601-DM"


def wait(pred, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def rig():
    cfg = config.load(CFG)
    backend, gravity = build(cfg, sim=True)
    d = Driver(cfg, backend, gravity)
    d.start()
    assert wait(lambda: d.comm_ok and d.have_feedback, 2)
    yield d, backend
    d.stop_loop()
    backend.close()


def latest(sock):
    sock.setblocking(False)
    pkt = None
    try:
        while True:
            pkt = sock.recv(4096)
    except BlockingIOError:
        pass
    sock.settimeout(0.5)
    return protocol.unpack_state(pkt if pkt else sock.recv(4096))


def idx(d, name):
    return d.cfg.names.index(name)


def active(d):
    d.enable(CONFIRM)
    assert wait(lambda: d.mode == Mode.ACTIVE, 3)


def pose(d, **kw):
    d.move_joints(kw, 1.0)
    assert wait(lambda: d.direct_goal is None and d.mode == Mode.ACTIVE, 10), d.message


# ---------------------------------------------------------------- enabling
def test_enable_needs_confirmation(rig):
    d, _ = rig
    with pytest.raises(DriverError, match="confirm"):
        d.enable("yes")
    assert d.mode == Mode.IDLE and not d.enabled


def test_enable_refused_when_motor_silent(rig):
    d, sim = rig
    sim.mute.add(2)
    assert wait(lambda: not d.comm_ok, 2)
    with pytest.raises(DriverError, match="not replying"):
        d.enable(CONFIRM)
    assert not d.enabled


def test_enable_survives_lost_enable_frames(rig):
    """2026-12-26: 5 of 7 motors missed the single enable frame and the driver faulted."""
    d, sim = rig
    for i in (0, 1, 2, 5, 6):
        sim.drop_enable[i] = 3
    active(d)
    assert all(sim.enabled)


def test_enable_faults_if_motor_never_acks(rig):
    d, sim = rig
    sim.drop_enable[idx(d, "joint3")] = 10**6
    d.enable(CONFIRM)
    assert wait(lambda: d.mode == Mode.FAULT, 2)
    assert "joint3 motor did not acknowledge enable" in d.fault, d.fault


def test_enable_ramps_stiffness_and_holds_against_gravity(rig):
    d, sim = rig
    d.enable(CONFIRM)
    assert d.mode == Mode.ENABLING
    time.sleep(0.3)
    assert 0.05 < d.gain < 0.6
    assert wait(lambda: d.mode == Mode.ACTIVE, 3)
    pose(d, joint2=-1.2, joint3=-1.4)     # unfold first: folded, J4 > 0 hits the forearm
    pose(d, joint4=0.6)
    time.sleep(1.0)
    for n, want in (("joint2", -1.2), ("joint3", -1.4), ("joint4", 0.6)):
        assert abs(d.meas[idx(d, n)] - want) < 0.03, (n, d.meas[idx(d, n)])


def test_enable_drift_faults(rig):
    """If the arm sags during the stiffness ramp (wrong gravity model), the driver faults and holds."""
    d, _ = rig
    active(d)
    pose(d, joint2=-1.0, joint3=-1.6)
    d.home(park=False)
    d.disable(force=True)
    time.sleep(0.05)
    real = d.gravity
    d.gravity = lambda q: [-x for x in real(q)]    # sign error: pushes the arm down
    d.enable(CONFIRM)
    assert wait(lambda: d.mode == Mode.FAULT, 3)
    assert "drifted" in d.fault and d.enabled
    d.gravity = real


def test_gravity_feedforward_carries_the_arm(rig):
    """With gravity compensation the hold error is tiny; without it the arm sags visibly."""
    d, sim = rig
    active(d)
    pose(d, joint2=-1.0, joint3=-1.6)
    time.sleep(0.8)
    err_with = abs(d.meas[idx(d, "joint3")] + 1.6)
    g = d.gravity
    d.gravity = None
    time.sleep(1.0)
    err_without = abs(d.meas[idx(d, "joint3")] + 1.6)
    d.gravity = g
    assert err_with < 0.01 and err_without > 3 * err_with, (err_with, err_without)


# ---------------------------------------------------------------- motion limits
def test_motion_respects_velocity_limit(rig):
    d, sim = rig
    active(d)
    sim.max_abs_vel = [0.0] * sim.n
    d.move_joints({"joint1": 2.0}, 1.0)
    assert wait(lambda: d.direct_goal is None, 10)
    j = d.cfg.joints[idx(d, "joint1")]
    assert sim.max_abs_vel[idx(d, "joint1")] < j.max_vel * 1.15
    assert abs(d.meas[idx(d, "joint1")] - 2.0) < 0.02


def test_wrist_blocked_by_forearm_when_folded_faults_and_holds(rig):
    """Real-arm behaviour the simulator models: folded, J4 > 0.01 is blocked by the forearm."""
    d, _ = rig
    active(d)
    d.move_joints({"joint4": 0.6}, 1.0)
    assert wait(lambda: d.mode == Mode.FAULT, 5)
    assert "joint4 following error" in d.fault and d.enabled


def test_goal_outside_limits_refused(rig):
    d, _ = rig
    active(d)
    with pytest.raises(DriverError, match="outside limits"):
        d.move_joints({"joint2": 0.3})
    with pytest.raises(DriverError, match="unknown"):
        d.move_joints({"elbow": 0.3})


def test_streamed_setpoints_clamped_to_limits(rig):
    d, _ = rig
    active(d)
    pos = list(d.target)
    for k in range(150):
        pos[idx(d, "joint2")] = min(0.0, d.target[idx(d, "joint2")]) + 0.004  # creeping past 0
        d.setpoint(pos)
        time.sleep(0.004)
    assert d.target[idx(d, "joint2")] <= d.cfg.joints[idx(d, "joint2")].max + 1e-9


# ---------------------------------------------------------------- setpoint streams
def stream(d, fn, secs, rate=250):
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        p = fn(time.monotonic() - t0)
        d.setpoint(p[0], p[1])
        time.sleep(1.0 / rate)


def test_stream_far_from_arm_is_refused(rig):
    d, _ = rig
    active(d)
    far = list(d.target)
    far[idx(d, "joint1")] += 0.5
    stream(d, lambda t: (far, None), 0.2)
    assert not d.captured and "refusing" in d.stream_error
    assert abs(d.meas[idx(d, "joint1")]) < 0.01  # did not move


def test_stream_followed_then_hold_on_loss(rig):
    d, _ = rig
    active(d)
    start = list(d.target)
    i1 = idx(d, "joint1")

    def sine(t):
        p = list(start)
        v = [0.0] * d.n
        p[i1] = start[i1] + 0.4 * math.sin(2 * t)
        v[i1] = 0.8 * math.cos(2 * t)
        return p, v

    stream(d, sine, 1.0)
    assert d.captured
    expect = start[i1] + 0.4 * math.sin(2 * 1.0)
    assert abs(d.meas[i1] - expect) < 0.05
    # client dies mid-motion: driver decelerates and holds, torque stays on
    assert wait(lambda: not d.captured, 1)
    time.sleep(1.0)
    assert d.enabled and d.mode == Mode.ACTIVE
    p1 = d.meas[i1]
    time.sleep(0.5)
    assert abs(d.meas[i1] - p1) < 0.002  # stationary
    assert abs(p1 - expect) < 0.3        # stopped near where the stream ended
    assert "stream stopped" in d.message


def test_non_finite_setpoint_faults_and_holds(rig):
    d, _ = rig
    active(d)
    p = list(d.target)
    p[0] = float("nan")
    d.setpoint(p)
    assert d.mode == Mode.FAULT and d.enabled and "non-finite" in d.fault


# ---------------------------------------------------------------- faults
def test_jam_causes_fault_hold_not_limp(rig):
    d, sim = rig
    active(d)
    i1 = idx(d, "joint1")
    sim.block[i1] = d.cfg.joints[i1].to_motor(0.0)   # sim hooks are in motor units
    d.move_joints({"joint1": 1.5}, 1.0)
    assert wait(lambda: d.mode == Mode.FAULT, 3)
    assert "following error" in d.fault and d.enabled
    del sim.block[i1]
    time.sleep(0.5)
    assert abs(d.meas[i1]) < 0.05  # holds where the fault happened
    with pytest.raises(DriverError, match="fault"):
        d.home()
    d.clear()
    assert d.mode == Mode.ACTIVE


def test_motor_comm_loss_faults_quickly_others_hold(rig):
    d, sim = rig
    active(d)
    pose(d, joint2=-1.0, joint3=-1.0)
    sim.mute.add(idx(d, "joint6"))
    t0 = time.monotonic()
    assert wait(lambda: d.mode == Mode.FAULT, 1)
    assert time.monotonic() - t0 < 0.3
    assert "joint6" in d.fault
    time.sleep(0.5)
    assert abs(d.meas[idx(d, "joint2")] + 1.0) < 0.03  # big joints still held
    with pytest.raises(DriverError, match="cannot clear"):
        d.clear()


def test_gripper_squeeze_is_force_limited_without_fault(rig):
    d, sim = rig
    active(d)
    ig = idx(d, "finger_left")
    pose(d, finger_left=0.03)
    sim.block[ig] = d.cfg.joints[ig].to_motor(0.02)   # object between the fingers
    d.move_joints({"finger_left": 0.0}, 1.0)
    time.sleep(1.5)
    assert d.mode == Mode.ACTIVE
    j = d.cfg.joints[ig]
    tau_cmd = abs(sim.tau[ig])
    assert tau_cmd <= j.kp * j.max_lead / abs(j.scale) * 1.3 + 0.2, tau_cmd


# ---------------------------------------------------------------- disable / park
def test_disable_away_from_home_refused_then_park(rig):
    d, sim = rig
    active(d)
    pose(d, joint2=-1.0, joint3=-1.2)
    with pytest.raises(DriverError, match="would fall"):
        d.disable()
    assert d.enabled
    d.home(park=True)
    assert wait(lambda: d.mode == Mode.IDLE, 15), d.message
    assert d.at_home() and not d.enabled


def test_forced_disable(rig):
    d, _ = rig
    active(d)
    pose(d, joint2=-0.5)
    assert d.disable(force=True) == "disabled" and d.mode == Mode.IDLE


def test_host_stall_holds_then_motors_time_out(rig):
    """A host stall shorter than the motors' CAN timeout (400 ms seen on a loaded Mac) must not drop
    the arm; only commands stopping for longer than it does (the one unavoidable limp case)."""
    d, sim = rig
    active(d)
    pose(d, joint2=-0.8)
    j2 = idx(d, "joint2")
    before = d.meas[j2]
    d.stop_loop()
    time.sleep(0.45)
    assert all(sim.enabled) and sim.timeouts == 0
    assert abs(sim.pos[j2] - before) < 0.03   # holds on its last command (small sag: no integral update)
    time.sleep(d.cfg.safety.motor_can_timeout_s)
    assert sim.timeouts >= 1 and not any(sim.enabled)


# ---------------------------------------------------------------- network API
def test_http_and_udp_end_to_end(rig):
    d, _ = rig
    udp = UdpServer(d, "127.0.0.1", 0)
    http = make_http(d, "127.0.0.1", 0)
    base = f"http://127.0.0.1:{http.server_address[1]}"

    def post(path, body):
        req = urllib.request.Request(base + path, json.dumps(body).encode(), {"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=3) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    try:
        info = json.loads(urllib.request.urlopen(base + "/info").read())
        assert [j["name"] for j in info["joints"]] == d.cfg.names
        code, r = post("/enable", {"confirm": "nope"})
        assert code == 409 and "confirm" in r["error"]
        code, r = post("/enable", {"confirm": CONFIRM})
        assert code == 200
        assert wait(lambda: d.mode == Mode.ACTIVE, 3)

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        addr = ("127.0.0.1", udp.port)
        s.sendto(protocol.SUB_MAGIC, addr)
        st = protocol.unpack_state(s.recv(4096))
        assert st["mode"] == int(Mode.ACTIVE) and len(st["pos"]) == d.n and st["flags"] & 8
        target = list(st["pos"])
        i1 = idx(d, "joint1")
        for k in range(250):
            target[i1] = min(0.3, target[i1] + 0.002)
            s.sendto(protocol.pack_setpoint(k, time.time(), target), addr)
            time.sleep(0.004)
        assert latest(s)["flags"] & 1   # captured while streaming
        time.sleep(0.5)
        st = latest(s)
        assert not st["flags"] & 1      # released (holding) once the stream stops
        assert abs(st["pos"][i1] - 0.3) < 0.05
        code, r = post("/disable", {})
        assert code == 409 and "park" in r["error"]
        code, r = post("/park", {})
        assert code == 200
        assert wait(lambda: d.mode == Mode.IDLE, 10)
    finally:
        udp.close()
        http.shutdown()


def test_park_lowers_wrist_onto_rest_before_torque_off(rig):
    """Home holds J4 0.06 rad above the forearm; cutting torque there dropped it ~3 mm."""
    d, sim = rig
    active(d)
    d.home(park=True)
    assert wait(lambda: d.mode == Mode.IDLE, 20), d.message
    j4 = idx(d, "joint4")
    assert abs(d.meas[j4] - d.cfg.park_rest["joint4"]) < 0.006, d.meas[j4]


def test_home_moves_wrist_before_folding_the_arm(rig):
    """From the hover pose (J4 +1.2) folding the elbow first drove the wrist into the forearm."""
    d, sim = rig
    active(d)
    pose(d, joint2=-1.521, joint3=-1.152)
    pose(d, joint4=1.202)
    j3, j4 = idx(d, "joint3"), idx(d, "joint4")
    d.home(park=True)
    worst = -10.0
    t0 = time.monotonic()
    while d.mode != Mode.IDLE and time.monotonic() - t0 < 30:
        if d.meas[j3] > -0.3:                 # elbow in the fold zone: wrist must already be down
            worst = max(worst, d.meas[j4])
        time.sleep(0.005)
    assert d.mode == Mode.IDLE, d.message
    assert worst < d.cfg.park_rest["joint4"] + 0.007, worst   # never above the forearm-contact pose


def test_integral_removes_steady_state_error(rig):
    """Unmodelled load (J3 settled 18-30 mrad short on the real arm) is trimmed out while holding."""
    d, sim = rig
    active(d)
    pose(d, joint2=-1.2, joint3=-1.4)
    j3 = idx(d, "joint3")
    sim.extra_load[j3] = 3.0                  # 3 Nm the model does not know: 25 mrad at kp 120
    time.sleep(3.0)
    err = abs(d.target[j3] - d.meas[j3])
    assert err < 0.004, (err, d.integ[j3])
    assert abs(d.integ[j3]) < d.cfg.safety.integral_max_nm_4340


def test_integral_does_not_wind_up_against_a_jam(rig):
    d, sim = rig
    active(d)
    pose(d, joint2=-1.2, joint3=-1.4)
    j3 = idx(d, "joint3")
    sim.block[j3] = d.meas[j3]                 # jammed
    d.move_joints({"joint3": -1.6}, 0.3)
    time.sleep(2.0)
    assert abs(d.integ[j3]) < 1.0, d.integ[j3]  # large error: no integration


def test_lost_disable_frame_is_resent(rig):
    d, sim = rig
    active(d)
    for i in (0, 3):
        sim.drop_disable[i] = 3
    d.home(park=True)
    assert wait(lambda: d.mode == Mode.IDLE, 20), d.message
    assert wait(lambda: not any(sim.enabled), 1.0), sim.enabled


def test_lost_communication_latch_cleared_while_idle(rig):
    """2026-12-26: after a park every motor reported 13 (lost communication) and enable was refused."""
    d, sim = rig
    sim.latched.update(range(d.n))
    time.sleep(0.3)
    assert wait(lambda: not sim.latched, 1.0)
    assert d.comm_ok, d.comm_msg
    active(d)


def test_stream_stalls_do_not_stutter_the_motion(rig):
    """A loaded host delivers the 250 Hz controller stream in bursts (gaps up to ~160 ms measured).
    A constant-velocity move must stay smooth through 40 ms gaps instead of braking and catching up."""
    d, _ = rig
    active(d)
    j = idx(d, "joint1")
    p0, v = list(d.target), 0.3
    samples, stop = [], [False]

    def sampler():
        while not stop[0]:
            samples.append(d.tvel[j])
            time.sleep(0.002)
    import threading
    th = threading.Thread(target=sampler)
    t0 = time.monotonic()
    k = 0
    while time.monotonic() - t0 < 2.0:
        t = time.monotonic() - t0
        if t > 0.5 and not th.is_alive():
            th.start()
        p = list(p0)
        p[j] += v * t
        vel = [0.0] * d.n
        vel[j] = v
        d.setpoint(p, vel)
        k += 1
        time.sleep(0.040 if k % 10 == 0 else 0.004)   # every 10th packet: a 40 ms stall
    stop[0] = True
    th.join()
    assert min(samples) > 0.6 * v and max(samples) < 1.4 * v, (min(samples), max(samples))


def _jittered_sine(d, use_clock, secs=2.5, seed=1):
    """Stream a 0.5 Hz sine on joint1 computed on a regular 4 ms source clock, but delivered the way a
    loaded Mac delivers it: 0-25 ms random lateness, in order, and a 35 ms stall every 25th packet.
    Returns the per-cycle (time, target) of joint1 recorded inside the control loop."""
    import random
    import threading
    rnd = random.Random(seed)
    j = idx(d, "joint1")
    p0 = list(d.target)
    rec = []
    d.state_listeners.append(lambda: rec.append((time.monotonic(), d.target[j])))
    amp, w = 0.25, 2 * math.pi * 0.5
    t0 = time.monotonic() + 0.05
    deliver = t0
    k = 0
    while True:
        ts = k * 0.004
        if ts > secs:
            break
        late = rnd.uniform(0.0, 0.025) + (0.035 if k % 25 == 24 else 0.0)
        deliver = max(deliver, t0 + ts + late)
        while time.monotonic() < deliver:
            time.sleep(0.0005)
        p, v = list(p0), [0.0] * d.n
        p[j] += amp * math.sin(w * ts)
        v[j] = amp * w * math.cos(w * ts)
        d.setpoint(p, v, (1000.0 + ts) if use_clock else None)
        k += 1
    time.sleep(0.2)
    d.state_listeners.pop()
    return rec, t0, p0[j], amp, w


def _roughness(rec, t_from, t_to):
    """RMS of the target's acceleration change per cycle (jerk proxy), rad/s^2."""
    # per control cycle (the motors get one command per cycle); wall-clock stamps of a loaded test
    # machine would turn every late or back-to-back cycle into a fake jolt
    xs = [x for t, x in rec if t_from <= t <= t_to]
    dt = 0.004
    acc = [(c - 2 * b + a) / dt ** 2 for a, b, c in zip(xs, xs[1:], xs[2:])]
    jerk = [abs(y - x) for x, y in zip(acc, acc[1:])]
    return math.sqrt(sum(x * x for x in jerk) / len(jerk))


def test_timed_playback_removes_delivery_jitter(rig):
    """With the controller's clock in each setpoint the driver plays the stream back on that clock,
    so bursty delivery no longer shows up as acceleration noise at the motors."""
    d, _ = rig
    active(d)
    rec_old, t0, _, _, _ = _jittered_sine(d, use_clock=False)
    rough_old = _roughness(rec_old, t0 + 0.5, t0 + 2.4)
    wait(lambda: not d.captured, 1.0)
    rec_new, t0, base, amp, w = _jittered_sine(d, use_clock=True)
    rough_new = _roughness(rec_new, t0 + 0.5, t0 + 2.4)
    # it follows the sine (within the playback delay) ...
    lag = d.cfg.safety.stream_delay_s
    errs = [abs(x - (base + amp * math.sin(w * (t - t0 - lag)))) for t, x in rec_new if t0 + 0.5 <= t <= t0 + 2.4]
    assert max(errs) < 0.04, max(errs)   # playback delay, plus up to ~25 ms while the clock estimate settles
    # ... and is several times smoother than playing each setpoint on arrival
    assert rough_new < 0.6 * rough_old, (rough_new, rough_old)


def test_phone_tool_no_gripper_motor_and_holds():
    """The phone holder replaces the gripper and its motor: the driver must not expect motor 7, and
    the gravity model (gripper removed, phone added) must hold the arm out in the air."""
    cfg = config.load(CFG, tool="phone")
    assert "finger_left" not in cfg.names and cfg.park_rest == {}
    backend, gravity = build(cfg, sim=True)
    d = Driver(cfg, backend, gravity)
    d.start()
    try:
        assert wait(lambda: d.comm_ok and d.have_feedback, 2)
        active(d)
        pose(d, joint2=-1.2, joint3=-1.0)      # unfold first: folded, the forearm blocks J4
        pose(d, joint4=1.0)
        time.sleep(1.0)
        assert d.mode == Mode.ACTIVE
        assert all(abs(d.target[i] - d.meas[i]) < 0.01 for i in range(d.n)), (d.target, d.meas)
        with pytest.raises(ValueError):
            config.load(CFG, tool="spatula")
    finally:
        d.stop_loop()
        backend.close()
