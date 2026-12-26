"""Measure the table height by touching it: gripper pointing down over clear table, lower in 4 mm
steps until the wrist feels contact, then write REBOT_TABLE_Z to site.env. Stack up, person present.

  host/.venv/bin/python host/tools/touch_table.py [--x 0.25 --y 0.0] [--yes]
"""

import argparse
import json
import math
import os
import re
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tests"))
from mcp_client import Session  # noqa: E402

TIP_BELOW_TCP = 0.006     # pointing down, the fingertips reach this far below the tool point
STEP = 0.004
CONTACT_NM = 0.8          # wrist (J4) torque change that counts as touching


def driver():
    return json.load(urllib.request.urlopen("http://127.0.0.1:7700/state", timeout=2))


def j4_effort():
    vals = []
    for _ in range(5):
        vals.append(driver()["joints"][3]["effort"])
        time.sleep(0.05)
    return sum(vals) / len(vals)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, default=0.25)
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--yes", action="store_true", help="do not pause before moving")
    a = ap.parse_args()
    s = Session()
    if not a.yes:
        input(f"The gripper will point down at x={a.x} y={a.y} and lower until it touches. "
              "Clear the table there, then press Enter (Ctrl-C to stop) ")
    st = s.call("get_state")
    if st["mode"] != "ACTIVE":
        r = s.call("enable")
        if not r["ok"]:
            sys.exit(f"cannot enable: {r['error']}")
    s.call("gripper", action="close")
    r = s.call("move_to_pose", x=a.x, y=a.y, z=0.10, roll=0.0, pitch=math.pi, yaw=0.0)
    if not r["ok"]:
        sys.exit(f"cannot reach the start pose: {r['error']}")
    time.sleep(0.5)
    base = j4_effort()
    contact_z = None
    while True:
        z = s.call("get_state")["tcp"]["xyz"][2]
        if z - STEP < 0.01:
            break
        r = s.call("move_relative", dz=-STEP, speed=0.05)
        time.sleep(0.3)
        e = j4_effort()
        z = s.call("get_state")["tcp"]["xyz"][2]
        print(f"tool point z {z:.4f}  wrist torque change {e - base:+.2f} Nm" + ("" if r["ok"] else "  (move stopped)"))
        if abs(e - base) > CONTACT_NM or not r["ok"]:
            contact_z = z
            break
    s.call("stop")
    up = s.call("move_relative", dz=0.04, speed=0.1)
    if not up["ok"]:
        print(f"WARNING: could not lift off: {up['error']}")
    if contact_z is None:
        sys.exit("no contact down to tool point z = 0.01: the table is at or below the base plane; "
                 "REBOT_TABLE_Z stays as it is")
    table_z = round(contact_z - TIP_BELOW_TCP, 3)
    p = os.path.join(ROOT, "site.env")
    text = open(p).read() if os.path.exists(p) else ""
    text = re.sub(r"^REBOT_TABLE_Z=.*$", f"REBOT_TABLE_Z={table_z}", text, flags=re.M) \
        if "REBOT_TABLE_Z=" in text else text + f"REBOT_TABLE_Z={table_z}\n"
    open(p, "w").write(text)
    print(f"table surface at z = {table_z:+.3f} m in base_link; written to site.env. "
          "Restart the stack (./rebot down && ./rebot up real) to use it.")


if __name__ == "__main__":
    main()
