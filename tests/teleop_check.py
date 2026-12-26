"""Real-arm teleop check (stack up, person present, gamepad bridge stopped): hold stability with LB
held and sticks centred, and full-speed jogs in every direction from several top-down start poses,
logging every Servo halt with the joint positions. Prints a report; exits 1 on any failure.

  host/.venv/bin/python tests/teleop_check.py
"""

import json
import math
import os
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.dirname(__file__))
import roslibpy  # noqa: E402
from mcp_client import Session  # noqa: E402
from test_e2e_teleop import LB, joy_pub, joy_stream  # noqa: E402

S = Session()
LIMITS = {"joint1": (-2.75, 2.75), "joint2": (-3.09, 0.0), "joint3": (-3.09, 0.0), "joint4": (-1.82, 1.52),
          "joint5": (-1.52, 1.52), "joint6": (-3.09, 3.09)}
STARTS = [("hover", 0.25, 0.0, 0.12), ("near", 0.16, 0.0, 0.06), ("far", 0.38, 0.0, 0.06),
          ("left", 0.22, 0.20, 0.06), ("right", 0.22, -0.20, 0.06)]
DIRS = [("+x", {1: 1.0}), ("-x", {1: -1.0}), ("+y", {0: -1.0}), ("-y", {0: 1.0}),
        ("+z", {3: 1.0}), ("-z", {3: -1.0}), ("yaw", {2: 1.0})]
fails = []


def tcp():
    return S.call("get_state")["tcp"]["xyz"]


def joints():
    d = json.load(urllib.request.urlopen("http://127.0.0.1:7700/state"))
    return {j["name"]: j["pos"] for j in d["joints"][:6]}


def go(x, y, z):
    r = S.call("move_to_pose", x=x, y=y, z=z, roll=0.0, pitch=math.pi, yaw=0.0)
    if not r["ok"]:
        fails.append(f"could not reach start ({x}, {y}, {z}): {r['error']}")
    return r["ok"]


def hold_test(pub, name):
    samples = []
    stop = [False]

    def poll():
        while not stop[0]:
            samples.append(tcp())
            time.sleep(0.05)
    t = threading.Thread(target=poll)
    t.start()
    joy_stream(pub, 3.0, buttons=[LB])
    stop[0] = True
    t.join()
    dev = max(math.dist(p, samples[0]) for p in samples) * 1000
    print(f"  hold {name}: max drift {dev:.2f} mm over 3 s")
    if dev > 1.5:
        fails.append(f"hold at {name}: drifted {dev:.1f} mm with LB held, sticks centred")


def main():
    ros = roslibpy.Ros(host="127.0.0.1", port=9090)
    ros.run(timeout=10)
    halts = []
    status = {"code": 0}

    def on_status(m):
        status["code"] = m["code"]
        if m["code"] in (2, 5, 6):
            halts.append((m["code"], m["message"], joints()))
    roslibpy.Topic(ros, "/servo_node/status", "moveit_msgs/msg/ServoStatus").subscribe(on_status)
    pub = joy_pub()
    if S.call("get_state")["mode"] != "ACTIVE":
        assert S.call("enable")["ok"]
    for name, x, y, z in STARTS:
        time.sleep(3.2)                                  # agent tools wait out the pad holdoff
        if not go(x, y, z):
            continue
        time.sleep(1.0)                                  # let the planned move settle before measuring
        hold_test(pub, name)
        for dname, axes in DIRS:
            time.sleep(3.2)
            if not go(x, y, z):
                break
            halts.clear()
            p0, j0 = tcp(), joints()
            joy_stream(pub, 0.8, axes=axes, buttons=[LB])
            joy_stream(pub, 0.4)
            p1, j1 = tcp(), joints()
            # yaw turns the gripper in place: count joint6 rotation (rad x 100 mm) as its motion
            moved = abs(j1["joint6"] - j0["joint6"]) * 100 if dname == "yaw" else math.dist(p0, p1) * 1000
            false_halts = []
            for code, msg, jv in halts:
                near = [n for n, v in jv.items() if min(v - LIMITS[n][0], LIMITS[n][1] - v) < 0.15]
                if code == 6 and not near:
                    false_halts.append(jv)
            line = f"  {name:5s} {dname:4s} moved {moved:5.1f} mm, halts {len(halts)}"
            if halts:
                line += f" ({halts[0][1]})"
            print(line)
            if false_halts:
                fails.append(f"{name} {dname}: joint-limit halt with every joint > 0.15 rad inside its limits: "
                             + json.dumps({k: round(v, 3) for k, v in false_halts[0].items()}))
            if moved < 5 and not halts:
                fails.append(f"{name} {dname}: moved only {moved:.1f} mm with no halt reported")
    time.sleep(3.2)
    S.call("park")
    print("\nFAILURES:\n  " + "\n  ".join(fails) if fails else "\nALL CHECKS PASSED")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
