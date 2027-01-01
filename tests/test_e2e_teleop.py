"""End-to-end gamepad teleop: /joy over rosbridge (as host/gamepad_bridge.py sends it) -> joy_teleop -> Servo."""

import os
import sys
import time

import roslibpy

sys.path.insert(0, os.path.dirname(__file__))
from mcp_client import Session  # noqa: E402

S = Session()
TOOL = os.environ.get("REBOT_TOOL", "gripper")    # the stack under test must run the same tool
LB, START, BACK, B = 4, 7, 6, 1



_ROS = {}


def joy_pub():
    """One rosbridge connection per test session (roslibpy's reactor cannot be restarted)."""
    if "pub" not in _ROS:
        ros = roslibpy.Ros(host="127.0.0.1", port=int(os.environ.get("REBOT_ROSBRIDGE_PORT", "9090")))
        ros.run(timeout=10)
        _ROS["pub"] = roslibpy.Topic(ros, "/joy", "sensor_msgs/msg/Joy")
        _ROS["pub"].advertise()
    return _ROS["pub"]

def joy_stream(pub, secs, axes=None, buttons=()):
    ax = [0.0] * 6
    for k, v in (axes or {}).items():
        ax[k] = v
    bt = [0] * 15
    for b in buttons:
        bt[b] = 1
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        pub.publish(roslibpy.Message({"header": {"frame_id": "gamepad"}, "axes": ax, "buttons": bt}))
        time.sleep(0.02)


def tcp():
    st = S.call("get_state")
    assert "tcp" in st, st
    return st["tcp"]["xyz"]


def test_gamepad_enable_jog_release_park():
    pub = joy_pub()
    time.sleep(1.0)
    try:
        if S.call("get_state")["mode"] != "IDLE":
            S.call("park")
        joy_stream(pub, 1.6, buttons=[START])           # hold Start 1 s -> enable
        t0 = time.monotonic()
        while S.call("get_state")["mode"] != "ACTIVE" and time.monotonic() - t0 < 8:
            joy_stream(pub, 0.3)
        joy_stream(pub, 1.5)                            # enable finishes (ramp, resync, wrist lift)
        assert S.call("get_state")["mode"] == "ACTIVE"
        # from folded home every jog hits J2/J3 limits; LB+A plans a move to the hover pose
        joy_stream(pub, 0.3, buttons=[LB, 0])                  # A = button 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30:
            j = S.call("get_state")["joints"]
            if at_hover(j):
                break
            joy_stream(pub, 0.3)
        assert at_hover(j), j
        joy_stream(pub, 1.0)                                   # move finishes settling
        p0 = tcp()
        joy_stream(pub, 1.5, axes={1: 1.0}, buttons=[LB])      # LB + left stick up -> +X
        joy_stream(pub, 0.6)                                   # release: stop
        p1 = tcp()
        time.sleep(1.0)
        p2 = tcp()
        print("jog", p0, p1, p2)
        assert p1[0] - p0[0] > 0.08, (p0, p1)                  # moved forward
        assert abs(p1[1] - p0[1]) < 0.02 and abs(p1[2] - p0[2]) < 0.02
        assert max(abs(a - b) for a, b in zip(p1, p2)) < 0.005   # holds after release (settles < 5 mm)
        p0 = tcp()
        joy_stream(pub, 1.0, axes={3: -1.0}, buttons=[])       # no dead-man: nothing moves
        assert max(abs(a - b) for a, b in zip(p0, tcp())) < 0.003
        joy_stream(pub, 1.6, buttons=[BACK])                   # hold Back 1 s -> park
        t0 = time.monotonic()
        while S.call("get_state")["mode"] != "IDLE" and time.monotonic() - t0 < 30:
            joy_stream(pub, 0.5)
        assert S.call("get_state")["mode"] == "IDLE"
    finally:
        pub.unadvertise()


def test_operator_overrides_agent():
    """Human override: LB during an agent move stops it; agent commands wait until the pad is released."""
    import threading
    pub = joy_pub()
    time.sleep(3.5)                                       # the previous test used the pad: agent holdoff
    S = Session()
    try:
        if S.call("get_state")["mode"] != "ACTIVE":
            assert S.call("enable")["ok"]
        assert S.call("go_to_named_pose", name="ready", speed=0.3)["ok"]
        out = {}
        t = threading.Thread(target=lambda: out.update(r=Session().call("go_to_named_pose", name="home",
                                                                           speed=0.1)))
        t.start()
        time.sleep(1.5)                                   # agent move under way
        joy_stream(pub, 0.5, buttons=[LB])                # operator grabs the dead-man
        t.join(30)
        assert out["r"]["ok"] is False and "operator" in out["r"]["error"], out
        r = S.call("move_relative", dz=0.02)
        assert r["ok"] is False and "gamepad" in r["error"], r   # refused while the pad was just used
        time.sleep(3.5)
        assert S.call("move_relative", dz=0.02)["ok"]           # released long enough: agent may move
    finally:
        S.call("park")


def at_ready(j):
    return abs(j["joint2"] + 1.0) < 0.03 and abs(j["joint3"] + 1.2) < 0.03


def at_hover(j):
    return abs(j["joint2"] + 1.521) < 0.03 and abs(j["joint4"] - 1.202) < 0.03


def wait_ready(pub, secs=30, pose=None):
    pose = pose or at_hover               # LB+A target in the default (top-down) mode
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        j = S.call("get_state")["joints"]
        if j and pose(j):
            return j
        joy_stream(pub, 0.3, buttons=[LB])
    raise AssertionError(f"not at ready after {secs} s: {S.call('get_state')['joints']}")


def test_ready_spam_while_jogging():
    """Mashing LB+A mid-jog must reach ready once, leave MoveIt alive, and jogging must work after."""
    pub = joy_pub()
    time.sleep(1.0)
    try:
        if S.call("get_state")["mode"] != "ACTIVE":
            assert S.call("enable")["ok"]
        joy_stream(pub, 1.0, axes={1: 1.0, 3: 1.0}, buttons=[LB])   # jog away from wherever it is
        for _ in range(10):                                         # mash A while holding LB
            joy_stream(pub, 0.08, axes={1: 1.0}, buttons=[LB, 0])
            joy_stream(pub, 0.08, axes={1: 1.0}, buttons=[LB])
        wait_ready(pub)
        joy_stream(pub, 1.0)
        joy_stream(pub, 1.2, axes={0: -1.0}, buttons=[LB])          # move away from ready (+Y)
        joy_stream(pub, 0.6)
        assert not at_hover(S.call("get_state")["joints"])
        joy_stream(pub, 0.2, buttons=[LB, 0])                       # one clean press: MoveIt still alive
        wait_ready(pub, 20)
        joy_stream(pub, 1.0)
        p0 = tcp()
        joy_stream(pub, 1.0, axes={3: 1.0}, buttons=[LB])           # jogging still works (+Z)
        joy_stream(pub, 0.6)
        assert tcp()[2] - p0[2] > 0.05, (p0, tcp())
    finally:
        time.sleep(3.5)                                             # agent tools wait out the pad holdoff
        S.call("park")


def tool_down_dot():
    """cos(angle) between the tool's approach axis and straight down (1.0 = pointing down)."""
    x, y, z, w = S.call("get_state")["tcp"]["quat_xyzw"]
    return -(1 - 2 * (x * x + y * y))


def test_top_down_pick_flow():
    """Top-down mode (default): LB+A hover, lower to the table stop, escape up, move level, A toggles grip."""
    pub = joy_pub()
    time.sleep(1.0)
    try:
        if S.call("get_state")["mode"] != "ACTIVE":
            assert S.call("enable")["ok"]
        joy_stream(pub, 0.2, buttons=[LB, 0])                  # LB+A: hover pose
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30:
            j = S.call("get_state")["joints"]
            if abs(j["joint2"] + 1.521) < 0.03 and abs(j["joint4"] - 1.202) < 0.03:
                break
            joy_stream(pub, 0.3, buttons=[LB])
        assert abs(j["joint2"] + 1.521) < 0.03 and abs(j["joint4"] - 1.202) < 0.03, j
        joy_stream(pub, 0.8)
        assert tool_down_dot() > 0.999
        joy_stream(pub, 5.0, axes={3: -1.0}, buttons=[LB])     # all the way down: stops above the table
        joy_stream(pub, 0.5)
        z = tcp()[2]
        print("lowest tool point z", z)
        if TOOL == "gripper":
            assert 0.015 < z < 0.026, z     # teleop table stop: fingertips (15 mm below) ~4 mm over the table
        else:
            assert 0.033 < z < 0.045, z     # others stop 35 mm up, outside Servo's 3 cm floor zone
                                            # (test geometry: the holder ends at the tool point)
        assert S.call("get_state")["mode"] == "ACTIVE"
        joy_stream(pub, 1.0, axes={3: 1.0}, buttons=[LB])      # up always works from there
        joy_stream(pub, 0.5)
        assert tcp()[2] > z + 0.05, (z, tcp())
        p0 = tcp()
        joy_stream(pub, 1.5, axes={1: 1.0}, buttons=[LB])      # forward, gripper stays down
        joy_stream(pub, 0.5)
        p1 = tcp()
        assert p1[0] - p0[0] > 0.08 and abs(p1[2] - p0[2]) < 0.01, (p0, p1)
        assert tool_down_dot() > 0.995
        if TOOL == "gripper":
            w0 = S.call("get_state")["gripper_width_m"]
            joy_stream(pub, 0.1, buttons=[0])                  # A alone: toggle the gripper
            joy_stream(pub, 1.5)
            w1 = S.call("get_state")["gripper_width_m"]
            assert abs(w1 - w0) > 0.05, (w0, w1)
        else:                                                  # A alone: no gripper, nothing moves
            p2 = tcp()
            joy_stream(pub, 0.1, buttons=[0])
            joy_stream(pub, 1.0)
            assert max(abs(a - b) for a, b in zip(p2, tcp())) < 0.002
    finally:
        time.sleep(3.5)
        S.call("park")


def test_free_mode_ready():
    """Y switches to free 6-DOF mode, where LB+A goes to the ready pose; Y switches back."""
    Y = 3
    pub = joy_pub()
    time.sleep(1.0)
    try:
        if S.call("get_state")["mode"] != "ACTIVE":
            assert S.call("enable")["ok"]
        joy_stream(pub, 0.1, buttons=[Y])
        joy_stream(pub, 0.3)
        joy_stream(pub, 0.2, buttons=[LB, 0])
        wait_ready(pub, pose=at_ready)
    finally:
        joy_stream(pub, 0.1, buttons=[Y])                  # back to top-down for the other tests
        joy_stream(pub, 0.3)
        time.sleep(3.5)
        S.call("park")
