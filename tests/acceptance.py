#!/usr/bin/env python3
"""Hardware acceptance test. Run with the stack up (./rebot up real) and a person at the arm.

    host/.venv/bin/python tests/acceptance.py [--yes]     (--yes: no pauses; for the simulator)

Each step prints PASS/FAIL with numbers. Ctrl-C at any point parks the arm.
"""
import json
import sys
import time
import urllib.request

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from mcp_client import Session  # noqa: E402

API = "http://127.0.0.1:7700"
AUTO = "--yes" in sys.argv
S = Session()
results = []


def drv(path="/state"):
    with urllib.request.urlopen(API + path, timeout=3) as r:
        return json.loads(r.read())


def call(tool, **kw):
    r = S.call(tool, **kw)
    if isinstance(r, dict) and r.get("ok") is False:
        raise RuntimeError(f"{tool}: {r.get('error')}")
    return r


def pause(msg):
    if not AUTO:
        input(f"\n>>> {msg} [Enter to go, Ctrl-C parks] ")


def step(name, fn):
    t0 = time.monotonic()
    try:
        detail = fn() or ""
        ok = True
    except Exception as e:  # report and stop: later steps depend on earlier ones
        detail, ok = f"{type(e).__name__}: {e}", False
    results.append((name, ok, detail))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  ({time.monotonic() - t0:.1f} s)  {detail}", flush=True)
    if not ok:
        raise SystemExit(1)


def joints():
    return {j["name"]: j for j in drv()["joints"]}


def preflight():
    st = drv()
    assert st["comm_ok"], st["comm"]
    assert st["mode"] == "IDLE", st["mode"]
    hot = {n: j.get("temp_c") for n, j in joints().items() if (j.get("temp_c") or 0) > 55}
    assert not hot, f"hot motors {hot}"
    assert st["loop"]["gap_ms_max"] < 150, st["loop"]
    return f"all motors replying; loop p99 gap {st['loop']['gap_ms_p99']} ms"


def enable_and_hold():
    q0 = {n: j["pos"] for n, j in joints().items()}
    call("enable")
    time.sleep(3.0)
    st = drv()
    assert st["mode"] == "ACTIVE", st["message"]
    q1 = {n: j["pos"] for n, j in joints().items()}
    drift = {n: abs(q1[n] - q0[n]) for n in q0 if n not in ("joint4", "finger_left")}  # J4 is unparked
    worst = max(drift, key=drift.get)
    assert drift[worst] < 0.05, f"{worst} moved {drift[worst]:.3f} rad while holding"
    return f"holding; worst drift {worst} {drift[worst]:.4f} rad"


def per_joint():
    out = []
    call("go_to_named_pose", name="ready", speed=0.3)     # joints moved under gravity load, clear of the arm
    base = {n: j["pos"] for n, j in joints().items()}
    for n, d in [("joint1", 0.3), ("joint2", -0.3), ("joint3", -0.3), ("joint4", -0.3), ("joint5", 0.3),
                 ("joint6", 0.5)]:
        tgt = dict(base)
        tgt[n] = base[n] + d
        call("move_joints", **{k: v for k, v in tgt.items() if k != "finger_left"}, speed=0.3)
        err = abs(joints()[n]["pos"] - tgt[n])
        assert err < 0.03, f"{n} ended {err:.3f} rad from target"
        call("move_joints", **{k: v for k, v in base.items() if k != "finger_left"}, speed=0.3)
        out.append(f"{n} {err * 1000:.0f} mrad")
    return ", ".join(out)


def ready_and_linear():
    call("go_to_named_pose", name="ready", speed=0.3)
    p0 = call("get_state")["tcp"]["xyz"]
    call("move_relative", dz=0.05, speed=0.2)
    p1 = call("get_state")["tcp"]["xyz"]
    call("move_relative", dx=0.05, speed=0.2)
    p2 = call("get_state")["tcp"]["xyz"]
    dz, dx = p1[2] - p0[2], p2[0] - p1[0]
    assert abs(dz - 0.05) < 0.01 and abs(dx - 0.05) < 0.01, f"moved dz {dz:.3f} dx {dx:.3f} (wanted 0.05)"
    return f"+Z {dz * 1000:.0f} mm, +X {dx * 1000:.0f} mm"


def gripper():
    o = call("gripper", action="open")
    c = call("gripper", action="close")
    assert o["width_m"] > 0.03 and c["width_m"] < 0.005, (o, c)
    return f"open {o['width_m'] * 1000:.0f} mm (blocked={o['blocked_by_object']}), closed {c['width_m'] * 1000:.0f} mm"


def stop_holds():
    call("go_to_named_pose", name="ready", speed=0.3)
    st = drv()
    assert st["mode"] == "ACTIVE" and not st["fault"], st["message"]
    g = st["loop"]["gap_ms_max_torque_on"]
    assert g < 150, f"control loop stalled {g} ms with torque on (motor CAN timeout is 200 ms)"
    return f"no faults; worst loop gap with torque on {g} ms"


def park():
    call("park")
    st = drv()
    assert st["mode"] == "IDLE" and st["at_home"], st["message"]
    return "home, torque off"


try:
    step("preflight (power, comms, temperatures, timing)", preflight)
    pause("Clear the area around the arm. Next: enable torque; it should hold still")
    step("enable and hold against gravity", enable_and_hold)
    pause("Next: ready pose, then each joint moves 0.3 rad (J6 0.5) and back, slowly")
    step("per-joint moves", per_joint)
    pause("Next: ready pose, then 5 cm straight up and 5 cm forward")
    step("ready pose and straight-line moves", ready_and_linear)
    pause("Next: gripper opens fully, then closes")
    step("gripper", gripper)
    step("still healthy", stop_holds)
    pause("Next: park (home, then torque off)")
    step("park", park)
    print(f"\nACCEPTED: {len(results)} steps passed")
except KeyboardInterrupt:
    print("\ninterrupted: parking")
    S.call("park")
    sys.exit(1)
except SystemExit:
    if drv()["mode"] in ("ACTIVE", "ENABLING"):
        print("failed step: the arm is holding. Parking.")
        S.call("park")
    raise
