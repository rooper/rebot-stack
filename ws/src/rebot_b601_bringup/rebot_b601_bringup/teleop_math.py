"""Gamepad teleop maths with no ROS imports (unit-tested on the host)."""

import math

GRIP_OPEN = 0.035     # finger travel (m) for "open": ~70 mm between the jaws
TIP_BELOW_TCP = 0.006  # pointing down, the fingertips reach this far below the tool point
TABLE_STOP = 0.004     # fingertips stop this far above the table (z = 0)
TABLE_GAIN = 2.0       # 1/s: allowed downward speed = gain x distance left (0.06 m/s at 3 cm)
TABLE_MIN_SPEED = 0.004  # m/s: so the last millimetres still close in


def quat_to_zaxis(q):
    """Third column of the rotation matrix of quaternion q (x, y, z, w): the tool's approach axis."""
    x, y, z, w = q
    return (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))


def top_down_twist(zaxis, tip_z, lx, ly, rx, ry, lin, ang, slow):
    """Linear + angular velocity (base frame) for top-down mode. Pure function (unit-tested).
    Keeps the tool axis pointing down, yaws with rx, and stops the fingertips above the table."""
    k = 0.3 if slow else 1.0
    vx, vy, vz = ly * lin * k, -lx * lin * k, ry * lin * k
    if vz < 0:                                # table guard: only blocks moving down
        # allowed speed shrinks with the distance left (time constant 1/TABLE_GAIN), so Servo's
        # smoothing and latency cannot carry the fingertips past the stop
        margin = tip_z - TABLE_STOP
        vz = 0.0 if margin <= 0 else max(vz, -max(TABLE_MIN_SPEED, TABLE_GAIN * margin))
    # rotate the tool axis toward straight down: w = gain * (z_tool x down)
    zx, zy, zz = zaxis
    cx, cy = -zy, zx                          # (zx, zy, zz) x (0, 0, -1)
    if zz > 0:                                # pointing up or sideways past 90 deg: turn at full rate
        n = math.hypot(cx, cy) or 1.0
        cx, cy = cx / n, cy / n
    gain = 2.0
    wx, wy = max(-0.6, min(0.6, gain * cx)), max(-0.6, min(0.6, gain * cy))
    wz = -rx * ang * k
    return (vx, vy, vz), (wx, wy, wz)
