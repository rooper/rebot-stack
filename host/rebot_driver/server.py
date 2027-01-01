"""Network front-ends for the driver: UDP real-time setpoints/state and an HTTP/JSON command API.

Both bind to 127.0.0.1 by default (Docker Desktop reaches the Mac's loopback through
host.docker.internal). Nothing here bypasses the driver's safety checks.
"""

import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import protocol
from .driver import DriverError, Mode


class UdpServer:
    def __init__(self, driver, host="127.0.0.1", port=7701):
        self.d = driver
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.port = self.sock.getsockname()[1]
        self.clients = {}   # addr -> last heard
        self.seq = 0
        self.bad = 0
        self.lock = threading.Lock()
        self.running = True
        self.pending = None
        self.wake = threading.Event()
        driver.state_listeners.append(self.broadcast)
        threading.Thread(target=self._rx, name="udp-rx", daemon=True).start()
        threading.Thread(target=self._tx, name="udp-tx", daemon=True).start()

    def _rx(self):
        from .rt import harden_thread
        harden_thread()          # setpoints feed the control loop: same scheduling class as it
        while self.running:
            try:
                data, addr = self.sock.recvfrom(2048)
            except OSError:
                if not self.running:
                    return
                continue
            with self.lock:
                self.clients[addr] = time.monotonic()
            if data[:4] == protocol.SP_MAGIC:
                try:
                    _, t_src, pos, vel = protocol.unpack_setpoint(data)
                except Exception:
                    self.bad += 1
                    continue
                self.d.setpoint(pos, vel, t_src)

    def broadcast(self):
        """Called from the control loop: only packs a packet; sending happens on the tx thread."""
        d = self.d
        flags = (1 if d.captured else 0) | (2 if d.mode == Mode.FAULT or d.fault else 0) \
            | (4 if d.comm_ok else 0) | (8 if d.enabled else 0)
        self.pending = protocol.pack_state(self.seq, time.time(), int(d.mode), flags, d.meas_report,
                                           d.meas_vel, d.effort)
        self.seq += 1
        self.wake.set()

    def _tx(self):
        while self.running:
            if not self.wake.wait(0.5):
                continue
            self.wake.clear()
            pkt = self.pending
            if pkt is None:
                continue
            now = time.monotonic()
            with self.lock:
                targets = []
                for addr, t in list(self.clients.items()):
                    if now - t > 2.0:
                        del self.clients[addr]
                    else:
                        targets.append(addr)
            for addr in targets:
                try:
                    self.sock.sendto(pkt, socket.MSG_DONTWAIT, addr)
                except (BlockingIOError, OSError):
                    pass   # never block; a slow client just misses a packet

    def close(self):
        self.running = False
        self.sock.close()


def make_http(driver, host="127.0.0.1", port=7700):
    d = driver

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        protocol_version = "HTTP/1.1"   # keep-alive: Docker Desktop's host proxy drops some new connections

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/state":
                return self._send(200, d.status())
            if self.path == "/info":
                return self._send(200, d.info())
            if self.path == "/gains":
                return self._send(200, d.gains())
            if self.path == "/events":
                return self._send(200, list(d.events))
            self._send(404, {"error": f"unknown {self.path}"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                return self._send(400, {"error": "body must be JSON"})
            p = self.path
            try:
                if p == "/enable":
                    d.enable(body.get("confirm", ""))
                    r = "enabling"
                elif p == "/disable":
                    r = d.disable(bool(body.get("force", False)))
                elif p == "/home":
                    r = d.home(park=False)
                elif p == "/park":
                    r = d.home(park=True)
                elif p == "/hold":
                    r = d.hold_here()
                elif p == "/clear":
                    r = d.clear()
                elif p == "/move_joints":
                    r = d.move_joints(body["positions"], body.get("speed", 0.5))
                elif p == "/gains":
                    r = d.set_gains(body.pop("joints", None), **body)
                elif p == "/payload":
                    d.set_payload(body.get("mass_kg", 0.0), body.get("com_m", [0, 0, 0]))
                    r = "payload set"
                else:
                    return self._send(404, {"error": f"unknown {p}"})
            except DriverError as e:
                return self._send(409, {"error": str(e), "state": d.status()})
            except (KeyError, TypeError, ValueError) as e:
                return self._send(400, {"error": f"bad request: {e}"})
            self._send(200, {"result": r, "state": d.status()})

    class Srv(ThreadingHTTPServer):
        request_queue_size = 128
    srv = Srv((host, port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, name="http", daemon=True).start()
    return srv
