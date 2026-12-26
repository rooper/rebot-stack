"""Move the gripper, pointing down, slowly to a calibration spot with the model fingertips 6 cm over the
table (z = 0), and print the joints. Measure the real gap from fingertips to table there.

  host/.venv/bin/python host/tools/calib_spot.py N      N = 0..3
  host/tools/calib_spot.py X Y [GAP]
"""
import json, math, os, sys, urllib.request
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tests"))
from mcp_client import Session

SPOTS = [(0.18, 0.0), (0.28, 0.0), (0.37, 0.0), (0.25, 0.18)]
TIP_GAP, TIP_BELOW_TCP = 0.06, 0.015
x, y = SPOTS[int(sys.argv[1])] if len(sys.argv) == 2 else map(float, sys.argv[1:3])
TIP_GAP = float(sys.argv[3]) if len(sys.argv) > 3 else TIP_GAP
S = Session()
if S.call("get_state")["mode"] != "ACTIVE":
    assert S.call("enable")["ok"]
r = S.call("move_to_pose", x=x, y=y, z=TIP_GAP + TIP_BELOW_TCP, roll=0.0, pitch=math.pi, yaw=0.0)
if not r["ok"]:
    sys.exit(f"move failed: {r.get('error')}")
st = json.load(urllib.request.urlopen("http://127.0.0.1:7700/state"))
print(json.dumps({"spot": [x, y], "model_tip_gap_m": TIP_GAP, "joints": [round(j["pos"], 4) for j in st["joints"][:6]]}))
