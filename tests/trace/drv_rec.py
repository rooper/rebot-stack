"""Passive recorder (host): the driver's per-cycle UDP state (measured pos/vel/effort).
    python drv_rec.py OUT.jsonl SECONDS"""
import json, socket, sys, time
sys.path.insert(0, __file__.rsplit("/tests/", 1)[0] + "/host")
from rebot_driver import protocol
out, secs = open(sys.argv[1], "w"), float(sys.argv[2])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.5)
addr = ("127.0.0.1", 7701)
t0 = last = 0.0
t0 = time.time()
while time.time() - t0 < secs:
    if time.time() - last > 0.5:
        s.sendto(protocol.SUB_MAGIC, addr); last = time.time()
    try:
        data, _ = s.recvfrom(4096)
    except socket.timeout:
        continue
    if data[:4] == protocol.ST_MAGIC:
        d = protocol.unpack_state(data); d["rx"] = time.time()
        out.write(json.dumps(d) + "\n")
out.close()
