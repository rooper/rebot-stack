"""Pick-and-place demo: moves one small object back and forth between two table spots.

  host/.venv/bin/python host/tools/pick_place_demo.py [--rounds 3] [--z 0.025]
      [--a 0.25 0.0] [--b 0.25 0.15]

Put the object at spot A (x, y metres from the base centre; x straight ahead, y to the left).
--z is the tool-point height at the grasp (fingertips end 15 mm lower): 0.025 suits 2-5 cm objects.
Stops at the first failure (e.g. the fingers closed on nothing) with the arm lifted and holding.
"""
import argparse, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tests"))
from mcp_client import Session

ap = argparse.ArgumentParser()
ap.add_argument("--rounds", type=int, default=3)
ap.add_argument("--z", type=float, default=0.025)
ap.add_argument("--a", type=float, nargs=2, default=[0.25, 0.0])
ap.add_argument("--b", type=float, nargs=2, default=[0.25, 0.15])
ap.add_argument("--speed", type=float, default=None)
a = ap.parse_args()
S = Session()
if S.call("get_state")["mode"] != "ACTIVE":
    r = S.call("enable"); assert r["ok"], r
spots = [tuple(a.a), tuple(a.b)]
for k in range(a.rounds * 2):
    src, dst = spots[k % 2], spots[(k + 1) % 2]
    for tool, (x, y) in (("pick", src), ("place", dst)):
        r = S.call(tool, x=x, y=y, z=a.z, speed=a.speed)
        print(f"{tool} ({x:.2f}, {y:.2f}): {'ok' if r['ok'] else r.get('error')}", flush=True)
        if not r["ok"]:
            sys.exit(1)
S.call("go_to_named_pose", name="hover")
print("done")
