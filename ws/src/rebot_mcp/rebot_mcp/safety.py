"""Agent safety policy: pure functions, no ROS. Every motion an agent requests passes through here."""

import math
from dataclasses import dataclass, field


@dataclass
class Policy:
    # TCP workspace box in base_link (metres). Targets outside are refused.
    x: tuple = (-0.15, 0.65)
    y: tuple = (-0.55, 0.55)
    z: tuple = (0.02, 0.75)          # tool point; pointing down, the fingertips sit 15 mm below it (>= 5 mm off the table)
    max_speed: float = 0.5           # cap on velocity/acceleration scaling an agent may request (0..1]
    default_speed: float = 0.25
    max_step_m: float = 0.40         # largest single relative translation
    max_step_rad: float = 1.6        # largest single relative rotation
    gripper_max_width: float = 0.08  # jaw opening (2 x finger travel); full open not yet measured
    allow_enable: bool = True        # may agents arm the robot themselves?
    named_poses: dict = field(default_factory=lambda: {"home", "ready", "hover"})


class Refused(Exception):
    """A request the policy refuses. The message tells the agent what to do instead."""


def clamp_speed(p: Policy, speed):
    if speed is None:
        return p.default_speed
    if not (isinstance(speed, (int, float)) and math.isfinite(speed)) or speed <= 0:
        raise Refused("speed must be a positive number (fraction of max, e.g. 0.25)")
    return min(float(speed), p.max_speed)


def check_finite(**vals):
    for k, v in vals.items():
        if v is not None and not (isinstance(v, (int, float)) and math.isfinite(v)):
            raise Refused(f"{k} must be a finite number, got {v!r}")


def check_position(p: Policy, x, y, z):
    check_finite(x=x, y=y, z=z)
    bad = []
    for name, v, (lo, hi) in (("x", x, p.x), ("y", y, p.y), ("z", z, p.z)):
        if not lo <= v <= hi:
            bad.append(f"{name}={v:.3f} not in [{lo}, {hi}]")
    if bad:
        raise Refused("target outside the allowed workspace (base_link frame, metres): " + "; ".join(bad))


def check_step(p: Policy, dx, dy, dz, droll, dpitch, dyaw):
    check_finite(dx=dx, dy=dy, dz=dz, droll=droll, dpitch=dpitch, dyaw=dyaw)
    d = math.sqrt(dx * dx + dy * dy + dz * dz)
    r = math.sqrt(droll * droll + dpitch * dpitch + dyaw * dyaw)
    if d > p.max_step_m:
        raise Refused(f"relative move of {d:.3f} m exceeds the {p.max_step_m} m limit per call; split it up")
    if r > p.max_step_rad:
        raise Refused(f"relative rotation of {r:.2f} rad exceeds the {p.max_step_rad} rad limit per call")


def check_gripper(p: Policy, width):
    check_finite(width=width)
    if not 0.0 <= width <= p.gripper_max_width:
        raise Refused(f"gripper width must be within [0, {p.gripper_max_width}] m, got {width}")


# --------------------------------------------------------------------------- rotations
def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)  # x, y, z, w


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    # v' = q v q*
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


def relative_target(pos, quat, dx, dy, dz, droll, dpitch, dyaw, frame="base"):
    """New (pos, quat) after a relative move expressed in the base or the tool frame."""
    dq = rpy_to_quat(droll, dpitch, dyaw)
    if frame == "tool":
        t = quat_rotate(quat, (dx, dy, dz))
        q = quat_mul(quat, dq)
    elif frame == "base":
        t = (dx, dy, dz)
        q = quat_mul(dq, quat)
    else:
        raise Refused("frame must be 'base' or 'tool'")
    n = math.sqrt(sum(c * c for c in q))
    return (pos[0] + t[0], pos[1] + t[1], pos[2] + t[2]), tuple(c / n for c in q)
