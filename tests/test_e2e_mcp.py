"""End-to-end: an agent drives the arm over MCP through MoveIt, ros2_control and (driver mode) rebot-driver.

Needs the stack running:  ./stack up mock   or   rebot-driver --sim + ./stack up driver
Run:  host/.venv/bin/python -m pytest -q tests/test_e2e_mcp.py
"""

import json
import math
import os
import sys
import time
import urllib.request

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from mcp_client import Session  # noqa: E402

S = Session()
TOOL = os.environ.get("REBOT_TOOL", "gripper")    # the stack under test must run the same tool
gripper_only = pytest.mark.skipif(TOOL != "gripper", reason=f"tool {TOOL} has no gripper")


def call(tool, **a):
    r = S.call(tool, **a)
    print(tool, a, "->", json.dumps(r)[:200])
    return r


def driver_state():
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{os.environ.get('REBOT_DRIVER_HTTP_PORT', '7700')}/state", timeout=1) as r:
            return json.loads(r.read())
    except OSError:
        return None


@pytest.fixture(scope="module", autouse=True)
def session():
    st = call("get_state")
    assert "mode" in st, st
    assert st.get("tool") == TOOL, f"stack runs tool {st.get('tool')!r}, tests expect REBOT_TOOL={TOOL!r}"
    if st["mode"] not in ("IDLE",):
        call("park")
    yield
    call("park")


def test_tools_listed():
    names = set(S.tools())
    assert {"get_state", "enable", "park", "stop", "move_to_pose", "move_relative", "move_joints",
            "go_to_named_pose", "plan", "add_box", "remove_object", "list_objects",
            "clear_fault"} <= names
    grip = {"gripper", "pick", "place"}
    assert grip <= names if TOOL == "gripper" else not grip & names, names
    assert ("gripper_width_m" in call("get_state")) == (TOOL == "gripper")


def test_motion_refused_until_enabled():
    r = call("move_relative", dz=-0.02)
    assert r["ok"] is False and "enable" in r["error"]


def test_enable_and_ready():
    r = call("enable")
    assert r["ok"], r
    r = call("go_to_named_pose", name="ready", speed=0.5)
    assert r["ok"], r
    st = call("get_state")
    assert st["mode"] == "ACTIVE"
    assert abs(st["joints"]["joint2"] + 1.0) < 0.03 and abs(st["joints"]["joint3"] + 1.2) < 0.03


def test_linear_relative_move_is_straight():
    p0 = call("get_state")["tcp"]["xyz"]
    r = call("move_relative", dz=-0.06)
    assert r["ok"], r
    p1 = r["tcp"]["xyz"]
    assert abs(p1[2] - (p0[2] - 0.06)) < 0.01
    assert abs(p1[0] - p0[0]) < 0.01 and abs(p1[1] - p0[1]) < 0.01


def test_pose_goal_and_plan():
    r = call("plan", x=0.30, y=0.12, z=0.15)
    assert r["ok"] and r["reachable"], r
    r = call("move_to_pose", x=0.30, y=0.12, z=0.15, motion="linear")
    assert r["ok"], r
    assert math.dist(r["tcp"]["xyz"], [0.30, 0.12, 0.15]) < 0.01


def test_workspace_refusals():
    assert "workspace" in call("move_to_pose", x=0.3, y=0.0, z=-0.05)["error"]
    assert "workspace" in call("move_to_pose", x=0.9, y=0.0, z=0.3)["error"]
    assert "split it up" in call("move_relative", dx=0.5)["error"]
    assert "speed" in call("move_relative", dz=0.01, speed=-1)["error"]


def test_obstacle_goal_explained():
    if call("get_state")["mode"] != "ACTIVE":
        assert call("enable")["ok"]
    if TOOL == "gripper":
        assert call("gripper", action="close")["ok"]  # open jaws (70 mm) would fit around the 6 cm box
    call("add_box", name="block", size_x=0.06, size_y=0.06, size_z=0.3, x=0.30, y=-0.10, z=0.15)
    try:
        r = call("move_to_pose", x=0.30, y=-0.10, z=0.15)
        assert r["ok"] is False and "collision" in r["error"], r
        r = call("move_to_pose", x=0.30, y=-0.22, z=0.15)   # beside the box: fine
        assert r["ok"], r
    finally:
        call("remove_object", name="block")
    assert all(o["name"] != "block" for o in call("list_objects")["objects"])


@gripper_only
def test_gripper():
    r = call("gripper", action="open")
    assert r["ok"] and r["width_m"] > 0.065, r
    r = call("gripper", width_m=0.03)
    assert r["ok"] and abs(r["width_m"] - 0.03) < 0.005, r
    r = call("gripper", action="close")
    assert r["ok"] and r["width_m"] < 0.005, r
    assert call("gripper", width_m=0.2)["ok"] is False


@gripper_only
def test_pick_and_place_top_down():
    """Simulated fingers close on nothing, so pick must fail loudly and leave the arm lifted; place works."""
    if call("get_state")["mode"] != "ACTIVE":
        assert call("enable")["ok"]
    r = call("pick", x=0.28, y=0.05, z=0.025)
    assert r["ok"] is False and "closed on nothing" in r["error"], r
    st = call("get_state")
    assert abs(st["tcp"]["xyz"][2] - 0.105) < 0.01, st["tcp"]          # retreated 8 cm up
    x, y, z, w = st["tcp"]["quat_xyzw"]
    assert 1 - 2 * (x * x + y * y) < -0.995                             # gripper pointing down
    r = call("place", x=0.22, y=-0.08, z=0.025, yaw=0.5)
    assert r["ok"] and r["holding"] is False, r
    assert call("pick", x=0.28, y=0.05, z=0.012)["ok"] is False         # below the workspace floor
    assert call("go_to_named_pose", name="hover")["ok"]


def test_stop_during_motion():
    import threading
    out = {}
    t = threading.Thread(target=lambda: out.update(r=call("go_to_named_pose", name="home", speed=0.15)))
    t.start()
    time.sleep(1.5)
    r = call("stop")
    t.join(30)
    assert r["ok"], r
    assert out["r"]["ok"] is False and "stop" in out["r"]["error"], out
    st = call("get_state")
    assert st["mode"] == "ACTIVE"


def test_park_turns_torque_off():
    r = call("park")
    assert r["ok"], r
    st = call("get_state")
    assert st["mode"] == "IDLE", st
    ds = driver_state()
    if st["hardware"] == "driver":
        assert ds and not ds["enabled"] and ds["at_home"]
