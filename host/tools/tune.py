#!/usr/bin/env python3
"""Step-response tuning for one joint on the live driver (real or --sim).

    tune.py JOINT [--step 0.05] [--gains KP:KD ...] [--ti S] [--api http://127.0.0.1:7700]

For each gain pair: sets it live, moves JOINT +step and back at full speed from where the arm
holds, and records the driver's 250 Hz state. Prints peak lag while moving, overshoot, time to
settle within 1 mrad, the error left after 1 s, and hold buzz (velocity noise at rest).
Gains are restored to their starting values at the end (also on Ctrl-C or a fault).

SAFETY: scripted motion. The operator must be at the arm with the e-stop, the gamepad bridge
must be stopped, and the arm must be ACTIVE and holding clear of everything by more than the
step. Only one joint moves, by --step rad (max 0.15).
"""

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from rebot_driver import protocol  # noqa: E402


def api(base, path, body=None):
    req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                 method="GET" if body is None else "POST")
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        raise SystemExit(f"{path}: {e.code} {e.read().decode()}")


class Recorder:
    def __init__(self, udp_port, idx):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(0.2)
        self.addr, self.idx = ("127.0.0.1", udp_port), idx
        self.rows, self.on, self.run = [], False, True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last = 0.0
        while self.run:
            if time.monotonic() - last > 0.5:
                self.s.sendto(protocol.SUB_MAGIC, self.addr)
                last = time.monotonic()
            try:
                data, _ = self.s.recvfrom(4096)
            except socket.timeout:
                continue
            if self.on and data[:4] == protocol.ST_MAGIC:
                st = protocol.unpack_state(data)
                self.rows.append((time.monotonic(), st["pos"][self.idx], st["vel"][self.idx], st["mode"]))

    def take(self, secs):
        self.rows, self.on = [], True
        time.sleep(secs)
        self.on = False
        return list(self.rows)


def metrics(rows, start, goal, t_cmd):
    d = goal - start
    t = [r[0] - t_cmd for r in rows]
    x = [r[1] for r in rows]
    v = [r[2] for r in rows]
    # the driver's profile: at 1.5-2 rad/s and 4x that in accel, a 0.05 rad move takes ~0.15 s
    over = max(0.0, max((xi - goal) * math.copysign(1, d) for xi in x))
    settle = None
    for k in range(len(x)):
        if all(abs(xx - goal) < 0.001 for xx in x[k:]):
            settle = t[k]
            break
    late = [abs(xi - goal) for ti, xi in zip(t, x) if ti > 1.0]
    tail_v = [vi for ti, vi in zip(t, v) if ti > 1.0]
    buzz = math.sqrt(sum(q * q for q in tail_v) / len(tail_v)) if tail_v else float("nan")
    return {"overshoot_mrad": over * 1000, "settle_s": settle, "err_after_1s_mrad": (sum(late) / len(late) * 1000) if late else float("nan"),
            "buzz_mrad_s": buzz * 1000, "faulted": any(r[3] == 4 for r in rows)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("joint")
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--gains", nargs="*", default=[], help="KP:KD pairs to try (default: current only)")
    ap.add_argument("--ti", type=float, help="integral time (s) to use for all trials")
    ap.add_argument("--hold", type=float, default=1.6, help="seconds recorded after each step")
    ap.add_argument("--api", default="http://127.0.0.1:7700")
    ap.add_argument("--udp-port", type=int, default=7701)
    a = ap.parse_args()
    if not 0 < abs(a.step) <= 0.15:
        raise SystemExit("--step must be within 0 < |step| <= 0.15 rad")
    st = api(a.api, "/state")
    if st["mode"] != "ACTIVE" or st.get("stream_captured"):
        raise SystemExit(f"arm must be ACTIVE and not streaming (mode {st['mode']}, stream {st.get('stream_captured')}); "
                         "stop the gamepad bridge, then press B / hold, and try again")
    names = [j["name"] for j in st["joints"]]
    if a.joint not in names:
        raise SystemExit(f"unknown joint {a.joint}; one of {names}")
    i = names.index(a.joint)
    jst = st["joints"][i]
    start = jst["target"]
    goal = start + a.step
    if not jst["min"] + 0.02 <= goal <= jst["max"] - 0.02:
        raise SystemExit(f"{a.joint} {start:.3f} + {a.step} leaves its limits; use a negative step or move it first")
    orig = api(a.api, "/gains")
    trials = [tuple(map(float, g.split(":"))) for g in a.gains] or [(orig["joints"][a.joint]["kp"], orig["joints"][a.joint]["kd"])]
    rec = Recorder(a.udp_port, i)
    results = []
    try:
        if a.ti:
            api(a.api, "/gains", {"integral_time_s": a.ti})
        for kp, kd in trials:
            api(a.api, "/gains", {"joints": {a.joint: {"kp": kp, "kd": kd}}})
            time.sleep(0.5)
            row = {"kp": kp, "kd": kd}
            for name, frm, to in (("out", start, goal), ("back", goal, start)):
                t_cmd = time.monotonic()
                api(a.api, "/move_joints", {"positions": {a.joint: to}, "speed": 1.0})
                m = metrics(rec.take(a.hold), frm, to, t_cmd)
                row[name] = m
                if m["faulted"]:
                    raise SystemExit(f"driver faulted during kp={kp} kd={kd}: {api(a.api, '/state')['message']}")
            results.append(row)
            o, b = row["out"], row["back"]
            print(f"kp {kp:6.1f} kd {kd:4.2f} | overshoot {o['overshoot_mrad']:5.1f}/{b['overshoot_mrad']:5.1f} mrad"
                  f" | settle {o['settle_s'] if o['settle_s'] is not None else float('nan'):5.2f}/"
                  f"{b['settle_s'] if b['settle_s'] is not None else float('nan'):5.2f} s"
                  f" | err@1s {o['err_after_1s_mrad']:4.1f}/{b['err_after_1s_mrad']:4.1f} mrad"
                  f" | buzz {o['buzz_mrad_s']:5.1f} mrad/s", flush=True)
    finally:
        api(a.api, "/gains", {"joints": {a.joint: orig["joints"][a.joint]},
                              "integral_time_s": orig["integral_time_s"]})
        rec.run = False
        print(f"restored {a.joint} kp {orig['joints'][a.joint]['kp']} kd {orig['joints'][a.joint]['kd']}, "
              f"integral_time_s {orig['integral_time_s']}")


if __name__ == "__main__":
    main()
