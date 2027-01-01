"""Top-down gamepad maths (ws/src/rebot_b601_bringup/rebot_b601_bringup/teleop_math.py)."""

import importlib.util
import math
import os

P = os.path.join(os.path.dirname(__file__), "..", "..", "ws", "src", "rebot_b601_bringup",
                 "rebot_b601_bringup", "teleop_math.py")
spec = importlib.util.spec_from_file_location("teleop_math", P)
tm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tm)

DOWN = (0.0, 0.0, -1.0)


def tw(zaxis=DOWN, tip=0.1, lx=0.0, ly=0.0, rx=0.0, ry=0.0, slow=False):
    return tm.top_down_twist(zaxis, tip, lx, ly, rx, ry, 0.1, 0.8, slow)


def test_pointing_down_needs_no_correction():
    (v, w) = tw(ly=1.0)
    assert v == (0.1, -0.0, 0.0) and w[0] == 0 and w[1] == 0


def test_sticks_centred_is_a_pure_stop():
    z = (math.sin(0.3), 0.0, -math.cos(0.3))   # even when tilted: no correction loop at rest
    assert tw(zaxis=z) == ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


def test_small_tilt_left_alone():
    z = (math.sin(0.03), 0.0, -math.cos(0.03))
    _, (wx, wy, _) = tw(zaxis=z, ly=1.0)
    assert wx == 0 and wy == 0


def test_tilted_tool_is_turned_back_down():
    a = 0.3                                     # tilted toward +x
    z = (math.sin(a), 0.0, -math.cos(a))
    _, (wx, wy, _) = tw(zaxis=z, ly=1.0)
    # d z/dt = w x z must point back toward -x
    dzx = wy * z[2] - 0.0 * z[1]
    assert dzx < 0 and abs(wx) < 1e-9


def test_table_guard_blocks_only_downward():
    assert tw(tip=0.003, ry=-1.0)[0][2] == 0.0      # at the stop: no further down
    assert tw(tip=0.003, ry=1.0)[0][2] > 0.09       # up always works
    assert tw(tip=0.003, lx=1.0)[0][1] < -0.09      # sideways always works
    slow = tw(tip=0.015, ry=-1.0)[0][2]
    assert abs(slow + 2.0 * 0.011) < 1e-9            # 2/s x 11 mm left
    assert tw(tip=0.2, ry=-1.0)[0][2] == -0.1        # full speed far above


def test_slow_mode_and_yaw():
    assert tw(ly=1.0, slow=True)[0][0] == 0.1 * 0.3
    assert tw(rx=1.0)[1][2] == -0.8


def test_quat_to_zaxis():
    # rotation pi about y: tool z points down
    z = tm.quat_to_zaxis((0.0, 1.0, 0.0, 0.0))
    assert all(abs(a - b) < 1e-9 for a, b in zip(z, DOWN))


def env(tcp, **kw):
    return tm.top_down_twist(DOWN, 0.1, kw.get("lx", 0.0), kw.get("ly", 0.0), 0.0, kw.get("ry", 0.0),
                             0.1, 0.8, False, tcp=tcp)


def test_envelope_stops_toward_base_and_far_edge_but_never_away():
    assert env((0.15, 0.0, 0.06), ly=-1.0)[0][0] == 0.0          # at R_MIN: no closer to the base
    assert env((0.15, 0.0, 0.06), ly=1.0)[0][0] > 0.09           # outward always works
    assert env((0.40, 0.0, 0.06), ly=1.0)[0][0] == 0.0           # at R_MAX: no further
    assert env((0.40, 0.0, 0.06), ly=-1.0)[0][0] < -0.09         # inward always works
    v = env((0.15, 0.0, 0.06), lx=-1.0)[0]                       # sideways at R_MIN: tangential is free
    assert abs(v[1]) > 0.09


def test_envelope_height():
    assert env((0.25, 0.0, 0.14), ry=1.0)[0][2] == 0.0            # top of reach mid-range
    assert env((0.38, 0.0, 0.10), ry=1.0)[0][2] == 0.0            # lower ceiling near the edges
    assert env((0.25, 0.0, 0.14), ry=-1.0)[0][2] < -0.09          # down always works


def test_stick_filter_is_smooth_and_stops_clean():
    StickFilter, expo = tm.StickFilter, tm.expo
    f = StickFilter(1)
    xs = [f.step([1.0], 0.01)[0] for _ in range(40)]       # full stick for 0.4 s
    assert xs[0] < 0.02 and xs[-1] > 0.95                  # no step at the start, full speed after
    acc = [(c - 2 * b + a) / 1e-4 for a, b, c in zip(xs, xs[1:], xs[2:])]
    assert max(abs(y - x) for x, y in zip(acc, acc[1:])) < 50   # speed and its rate change smoothly
    assert all(b >= a - 1e-9 for a, b in zip(xs, xs[1:]))       # no overshoot / ringing
    for _ in range(60):
        f.step([0.0], 0.01)
    assert f.idle() and f.x == [0.0]                        # settles to an exact stop
    assert expo(1.0) == 1.0 and expo(-1.0) == -1.0 and abs(expo(0.5) - 0.3125) < 1e-9


def test_envelope_point_is_the_gripper_tool_point():
    """With the stock gripper the envelope point is its tool point (unchanged behaviour); for any
    other tool it stays at the same place on the flange, so the envelope does not depend on the tool."""
    flange, down = (0.25, 0.0, 0.305), (0.0, 0.0, -1.0)
    ex, ey, ez = tm.envelope_point(flange, down)
    assert (ex, ey) == (0.25, 0.0) and abs(ez - (0.305 - tm.ENVELOPE_POINT)) < 1e-12


def test_reach_beyond_tcp():
    # box spanning z 0.09..0.12 in link6, tool point at z 0.12 looking along +z: ends at the tool point
    assert abs(tm.reach_beyond_tcp((0, 0, 0.12, 0, 0, 0), (0.08, 0.16, 0.03), (0, 0, 0.105, 0, 0, 0))) < 1e-9
    # camera 1 cm behind the phone's far face: that face is 1 cm past it
    assert abs(tm.reach_beyond_tcp((0, 0, 0.11, 0, 0, 0), (0.08, 0.16, 0.03), (0, 0, 0.105, 0, 0, 0)) - 0.01) < 1e-9
    # camera looking sideways (+x in link6, pitch 90 deg): the box's half width in x, 4 cm
    r = tm.reach_beyond_tcp((0, 0, 0.105, 0, math.pi / 2, 0), (0.08, 0.16, 0.03), (0, 0, 0.105, 0, 0, 0))
    assert abs(r - 0.04) < 1e-9


def test_table_stop_is_per_tool():
    assert tw(tip=0.02, ry=-1.0)[0][2] < 0                                  # gripper stop: 4 mm
    assert tm.top_down_twist(DOWN, 0.02, 0, 0, 0, -1.0, 0.1, 0.5, False, table_stop=0.035)[0][2] == 0
