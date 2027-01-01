"""Gamepad teleop maths with no ROS imports (unit-tested on the host)."""

import math

GRIP_OPEN = 0.035     # finger travel (m) for "open": ~70 mm between the jaws
TIP_BELOW_TCP = 0.015  # pointing down, the fingertips reach this far below the tool point (finger meshes)
TILT_DEADBAND = 0.05   # rad (~3 deg): smaller tilt is left alone, so the loop never chases gravity sag
TILT_GAIN = 1.0        # 1/s
TILT_MAX = 0.3         # rad/s
TABLE_STOP = 0.004     # fingertips stop this far above the table (z = 0)
TABLE_GAIN = 2.0       # 1/s: allowed downward speed = gain x distance left (0.06 m/s at 3 cm)
TABLE_MIN_SPEED = 0.004  # m/s: so the last millimetres still close in


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def reach_beyond_tcp(tcp_pose, box_size, box_pose):
    """How far a box (size, pose: x y z roll pitch yaw, both in the same parent frame) reaches past
    the tool point along its +Z (the approach / view direction). Pointing down, that is how far the
    tool's lowest point sits below tool_tcp; 0 if the box ends behind it."""
    rt, rb = _rpy(*tcp_pose[3:]), _rpy(*box_pose[3:])
    best = 0.0
    for sx in (-0.5, 0.5):
        for sy in (-0.5, 0.5):
            for sz in (-0.5, 0.5):
                local = (sx * box_size[0], sy * box_size[1], sz * box_size[2])
                c = [box_pose[i] + sum(rb[i][j] * local[j] for j in range(3)) - tcp_pose[i] for i in range(3)]
                best = max(best, sum(rt[i][2] * c[i] for i in range(3)))   # z in the tcp frame
    return best


def quat_to_zaxis(q):
    """Third column of the rotation matrix of quaternion q (x, y, z, w): the tool's approach axis."""
    x, y, z, w = q
    return (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))


# Top-down envelope (base_link, m). Inside it every joint is > 0.1 rad from its
# limits with the gripper pointing down, and the gripper cannot reach the base or the arm, so jogs
# never end in Servo's one-way halts (joint bound, self-collision) that no stick input can undo.
# The envelope is a wrist (joint-limit) rule, so it is checked at a point fixed to the J6 flange:
# where the stock gripper's tool point is, ENVELOPE_POINT m out along the J6 axis. Any tool then
# gets the same envelope; its own tool point only sets the table stop.
ENVELOPE_POINT = 0.185         # link6 z of the stock gripper's tool_tcp (end_joint 0.155 + 0.03)
R_MIN, R_MAX = 0.15, 0.40      # horizontal distance from the base axis
Z_MAX_MID, Z_MAX_EDGE = 0.14, 0.10   # highest tool point for 0.16 <= r <= 0.34, and elsewhere


def z_max(r):
    return Z_MAX_MID if 0.16 <= r <= 0.34 else Z_MAX_EDGE


def limit_toward(v, margin):
    """Velocity component toward a boundary `margin` metres away: slows in proportion, 0 at it.
    Same law as the table stop, so Servo's smoothing and latency cannot carry past it."""
    if v <= 0:
        return v
    return 0.0 if margin <= 0 else min(v, max(TABLE_MIN_SPEED, TABLE_GAIN * margin))


def envelope_point(flange_xyz, flange_zaxis):
    """The point the top-down envelope is checked at, from the J6 flange (link6) pose."""
    return tuple(p + ENVELOPE_POINT * a for p, a in zip(flange_xyz, flange_zaxis))


def top_down_twist(zaxis, tip_z, lx, ly, rx, ry, lin, ang, slow, tcp=None, table_stop=TABLE_STOP):
    """Linear + angular velocity (base frame) for top-down mode. Pure function (unit-tested).
    Keeps the tool axis pointing down, yaws with rx, stops the tool's lowest point above the table
    and keeps `tcp` (the envelope point, see envelope_point) inside the top-down envelope. Moving
    away from any boundary is always allowed."""
    k = 0.3 if slow else 1.0
    vx, vy, vz = ly * lin * k, -lx * lin * k, ry * lin * k
    # table: only blocks moving down; allowed speed shrinks with the distance left
    vz = -limit_toward(-vz, tip_z - table_stop)
    if tcp is not None:
        x, y, z = tcp
        r = math.hypot(x, y)
        if r > 1e-6:
            ux, uy = x / r, y / r
            vr = vx * ux + vy * uy                       # radial part; the tangential part is free
            vt = (vx - vr * ux, vy - vr * uy)
            vr = limit_toward(vr, R_MAX - r) if vr > 0 else -limit_toward(-vr, r - R_MIN)
            vx, vy = vt[0] + vr * ux, vt[1] + vr * uy
        vz = limit_toward(vz, z_max(r) - z)
    wz = -rx * ang * k
    if vx == 0 and vy == 0 and vz == 0 and wz == 0:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)   # sticks centred: a pure stop, nothing closes a loop
    # while jogging, rotate the tool axis back toward straight down if it has drifted past the
    # deadband: w = gain * (z_tool x down). The measured pose includes gravity sag and lags Servo's
    # command, so this must stay slow and deadbanded or it oscillates on the real arm.
    zx, zy, zz = zaxis
    cx, cy = -zy, zx                          # (zx, zy, zz) x (0, 0, -1)
    s = math.hypot(cx, cy)                    # sin(tilt)
    tilt = math.atan2(s, -zz)
    if tilt <= TILT_DEADBAND:
        return (vx, vy, vz), (0.0, 0.0, wz)
    ux, uy = (cx / s, cy / s) if s > 1e-9 else (1.0, 0.0)
    rate = min(TILT_MAX, TILT_GAIN * (tilt - TILT_DEADBAND))
    return (vx, vy, vz), (rate * ux, rate * uy, wz)


STICK_EXPO = 0.5      # 0 = linear; 0.5 = half-deflection gives 31% speed, for fine positioning
STICK_TAU = 0.035     # s per stage: three-stage input smoothing, ~0.2 s to full speed


def expo(v, e=STICK_EXPO):
    """Stick response curve: fine control near centre, full speed at full deflection."""
    return e * v * v * v + (1 - e) * v


class StickFilter:
    """Three cascaded first-order lags per channel, stepped at a fixed rate. Velocity and
    acceleration of the command are continuous, so Servo and the arm never see a step in speed or
    in acceleration when a stick moves, RB changes speed, or LB is let go. reset() stops it dead."""

    def __init__(self, n, tau=STICK_TAU):
        self.tau = tau
        self.s = [[0.0] * n for _ in range(3)]

    @property
    def x(self):
        return list(self.s[2])

    def reset(self):
        self.s = [[0.0] * len(self.s[0]) for _ in range(3)]

    def step(self, u, dt, tau=None):
        a = 1.0 - math.exp(-min(max(dt, 0.0), 0.1) / (tau or self.tau))   # exact for any tick length
        prev = list(u)
        for st in self.s:
            for i, p in enumerate(prev):
                st[i] += a * (p - st[i])
            prev = st
        if not any(u) and all(abs(x) < 0.005 for st in self.s for x in st):
            self.reset()                    # settled at rest: a clean zero, so the stream stops
        return self.x

    def idle(self):
        return not any(x for st in self.s for x in st)
