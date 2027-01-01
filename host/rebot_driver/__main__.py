"""rebot-driver: run the arm driver (real hardware or simulation).

    python -m rebot_driver --config config/b601_dm.yaml            # real arm
    python -m rebot_driver --config config/b601_dm.yaml --sim      # simulated arm (gravity included)

HTTP API on 127.0.0.1:7700, UDP real-time on 127.0.0.1:7701 (see protocol.py).
Ctrl-C while torque is on parks the arm (home, then torque off) before exiting.
"""

import argparse
import fcntl
import os
import signal
import sys
import time

from . import config as cfgmod
from .backends import MotorbridgeBackend, SimBackend
from .driver import Driver, Mode
from .server import UdpServer, make_http


def resolve_port(port, transport):
    """'auto' (the default) finds the USB-CAN adapter: the one USB serial device on this machine.
    None or several is an error that lists what was found; pass --port or set REBOT_PORT then."""
    if transport != "dm_serial" or port not in (None, "", "auto"):
        return port
    import glob
    found = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if len(found) == 1:
        return found[0]
    if not found:
        raise SystemExit("no USB-CAN adapter found (no /dev/cu.usbmodem* or /dev/ttyACM*): is it plugged in? "
                         "Or pass --port / set REBOT_PORT.")
    raise SystemExit(f"several USB serial devices {found}: pass --port or set REBOT_PORT to the arm's adapter")


def build(cfg, sim=False, sim_init=None, port=None):
    gravity = None
    if cfg.urdf:
        from .gravity import GravityModel
        gravity = GravityModel(cfg.urdf, [j.name for j in cfg.joints if j.gravity],
                               cfg.payload_mass_kg, cfg.payload_com_m, cfg.payload_link or None, cfg.strip_links)
    if sim:
        gidx = [i for i, j in enumerate(cfg.joints) if j.gravity]
        sim_grav = GravityModelForSim(gravity, cfg, gidx) if gravity else None
        init = [j.to_motor((sim_init or {}).get(j.name, 0.0)) for j in cfg.joints]   # joint zero, not motor zero
        backend = SimBackend(cfg.joints, sim_grav, init, motor_timeout_s=cfg.safety.motor_can_timeout_s,
                             contacts=cfg.sim_contacts)
    else:
        backend = MotorbridgeBackend(cfg.joints, resolve_port(port or os.environ.get("REBOT_PORT") or cfg.port,
                                                             cfg.transport), cfg.transport,
                                     can_timeout_s=cfg.safety.motor_can_timeout_s)
    return backend, gravity


class GravityModelForSim:
    """Plant gravity for the simulator (its own model instance, motor units)."""

    def __init__(self, gravity, cfg, gidx):
        from .gravity import GravityModel
        # the simulated plant carries the fitted tool's real mass (the model the driver uses is separate)
        self.g = GravityModel(cfg.urdf, [cfg.joints[i].name for i in gidx], cfg.payload_mass_kg,
                              cfg.payload_com_m, cfg.payload_link or None, cfg.strip_links)
        self.cfg, self.gidx = cfg, gidx

    def __call__(self, motor_pos):
        q = [self.cfg.joints[i].to_joint(motor_pos[i]) for i in self.gidx]
        g = self.g(q)
        out = [0.0] * len(self.cfg.joints)
        for k, i in enumerate(self.gidx):
            out[i] = g[k] * self.cfg.joints[i].scale
        return out


def lock_port(name):
    path = os.path.join("/tmp", "rebot-driver-" + os.path.basename(name).replace("/", "_") + ".lock")
    f = open(path, "w")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit(f"another rebot-driver already owns {name} (lock {path}). Only one program may use the bus.")
    f.write(str(os.getpid()))
    f.flush()
    return f


def main(argv=None):
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(here, "config", "b601_dm.yaml"))
    ap.add_argument("--sim", action="store_true", help="simulated arm instead of hardware")
    ap.add_argument("--port", help="serial port / CAN channel (overrides config)")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--http-port", type=int, default=7700)
    ap.add_argument("--udp-port", type=int, default=7701)
    ap.add_argument("--log-dir", default=os.path.join(here, "logs"))
    a = ap.parse_args(argv)

    cfg = cfgmod.load(a.config)
    # one driver per bus; simulators are independent, one per HTTP port
    lock = lock_port(f"sim-{a.http_port}" if a.sim else (a.port or cfg.port))
    backend, gravity = build(cfg, a.sim, port=a.port)
    drv = Driver(cfg, backend, gravity, log_dir=a.log_dir)
    from .rt import harden_process
    awake = harden_process()
    drv.start()
    udp = UdpServer(drv, a.bind, a.udp_port)
    http = make_http(drv, a.bind, a.http_port)
    print(f"rebot-driver {'SIM' if a.sim else cfg.port}: http://{a.bind}:{a.http_port}  udp {a.bind}:{a.udp_port}"
          f"  {cfg.rate_hz:.0f} Hz", flush=True)

    signals = {"n": 0}

    def on_signal(sig, frm):
        signals["n"] += 1

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    last_msg = ""
    try:
        while True:
            time.sleep(0.1)
            st = drv.status()
            msg = f"{st['mode']}: {st['message']}" + ("" if st["comm_ok"] else f" | {st['comm']}")
            if msg != last_msg:
                print(time.strftime("%H:%M:%S ") + msg, flush=True)
                last_msg = msg
            if signals["n"] == 0:
                continue
            if drv.mode == Mode.IDLE:
                break
            if signals["n"] >= 2:
                print("second signal: cutting torque now (arm will fall if unsupported)", flush=True)
                drv.disable(force=True)
                break
            if drv.mode == Mode.FAULT:
                if signals.get("warned") != 1:
                    print("in FAULT and holding: not parking automatically. Support the arm and send the "
                          "signal again to cut torque and exit.", flush=True)
                    signals["warned"] = 1
                continue
            if drv.mode != Mode.HOMING or not drv.park_after_home:
                print("parking (home, then torque off) before exit; signal again to cut torque immediately",
                      flush=True)
                try:
                    drv.home(park=True)
                except Exception as e:
                    print(f"cannot park: {e}", flush=True)
    finally:
        drv.stop_loop()
        udp.close()
        http.shutdown()
        backend.close()
        lock.close()
        if awake:
            awake.terminate()
    return 0


if __name__ == "__main__":
    sys.exit(main())
