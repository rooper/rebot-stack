"""Real MotorbridgeBackend + driver against the fake Damiao serial bridge (Linux only: needs a pty at 921600)."""

import json
import os
import subprocess
import sys
import time

import pytest

from rebot_driver import config
from rebot_driver.backends import MotorbridgeBackend
from rebot_driver.driver import Driver, Mode

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="needs Linux pty baud support")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
FAKE = os.path.join(HERE, "..", "tools", "fake_damiao_bridge.py")
CFG = os.path.join(HERE, "..", "config", "b601_dm.yaml")


def wait(pred, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def rig(tmp_path):
    cfg = config.load(CFG)
    link = str(tmp_path / "ttyDM")
    status = str(tmp_path / "fake.json")
    args = [sys.executable, FAKE, "--link", link, "--urdf", cfg.urdf, "--status-file", status,
            "--stop", "7=-4.6:0.005",                        # gripper fully closed / open
            "--stop", "4=-1.83:0.0101", "--init", "joint4=0.0101"]  # folded wrist rests on the forearm
    for j in cfg.joints:
        args += ["--motor", f"{j.motor_id}:{j.feedback_id}:{j.model}:{j.name if j.gravity else '-'}"]
    p = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    assert wait(lambda: os.path.exists(link), 5), p.stdout.read() if p.poll() is not None else "no link"
    from rebot_driver.gravity import GravityModel
    g = GravityModel(cfg.urdf, [j.name for j in cfg.joints if j.gravity])
    be = MotorbridgeBackend(cfg.joints, link)
    d = Driver(cfg, be, g)
    d.start()
    yield d, status
    d.stop_loop()
    be.close()
    p.terminate()
    p.wait(3)


def fake(status):
    with open(status) as f:
        return json.load(f)


def test_enable_hold_move_park_over_motorbridge(rig):
    d, status = rig
    assert wait(lambda: d.comm_ok and d.have_feedback, 5), d.comm_msg
    d.enable("B601-DM")
    assert wait(lambda: d.mode == Mode.ACTIVE, 5), d.message
    st = fake(status)
    assert all(m["mode"] == 1 and m["enabled"] for m in st["motors"].values()), st  # switched to MIT, enabled
    d.move_joints({"joint2": -0.8, "joint3": -1.0, "finger_left": 0.02}, 1.0)
    assert wait(lambda: d.direct_goal is None, 15), d.message
    time.sleep(0.5)
    st = fake(status)
    assert abs(st["motors"]["2"]["pos"] + 0.8) < 0.03
    assert abs(st["motors"]["3"]["pos"] + 1.0) < 0.03
    assert abs(st["motors"]["7"]["pos"] - (-2.0)) < 0.1            # 0.02 m -> -2 rad
    assert abs(st["motors"]["3"]["tau_ff"]) > 0.5                  # gravity feedforward on the wire
    assert d.mode == Mode.ACTIVE and d.comm_ok, d.status()
    d.home(park=True)
    assert wait(lambda: d.mode == Mode.IDLE, 20), d.message
    assert wait(lambda: not any(m["enabled"] for m in fake(status)["motors"].values()), 1), fake(status)
    st = fake(status)
    print("loop", d.status()["loop"], "misses", d.miss, "fake stats", st["stats"])
    for e in d.events:
        if e["event"] == "loop_stall":
            print("loop stall", e["late_ms"], "ms (expected only during enable's mode switch, torque off)")
