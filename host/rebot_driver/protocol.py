"""UDP wire format between the driver and real-time clients (ros2_control plugin, tools).

All little-endian. Joint order = driver /info order.

setpoint (client -> driver, port 7701):
    'RBS1' u32 seq  f64 client_time  u8 n  u8 flags(bit0: velocities present)  n * f64 pos  [n * f64 vel]
subscribe (client -> driver): 'RBQ1'   (receive state for 2 s; repeat to keep receiving)
state (driver -> client, every control cycle):
    'RBT1' u32 seq  f64 time  u8 mode  u8 flags  u8 n  n * (f64 pos, f64 vel, f64 effort)
    mode: 0 IDLE 1 ENABLING 2 ACTIVE 3 HOMING 4 FAULT
    flags: bit0 stream captured, bit1 fault, bit2 all motors replying, bit3 torque on
"""

import struct

SP_MAGIC, SUB_MAGIC, ST_MAGIC = b"RBS1", b"RBQ1", b"RBT1"
SP_HDR = struct.Struct("<4sIdBB")
ST_HDR = struct.Struct("<4sIdBBB")


def pack_setpoint(seq, t, pos, vel=None):
    n = len(pos)
    flags = 1 if vel is not None else 0
    body = struct.pack(f"<{n}d", *pos) + (struct.pack(f"<{n}d", *vel) if vel is not None else b"")
    return SP_HDR.pack(SP_MAGIC, seq & 0xFFFFFFFF, t, n, flags) + body


def unpack_setpoint(data):
    magic, seq, t, n, flags = SP_HDR.unpack_from(data)
    if magic != SP_MAGIC:
        raise ValueError("bad magic")
    off = SP_HDR.size
    need = off + 8 * n * (2 if flags & 1 else 1)
    if len(data) != need:
        raise ValueError(f"setpoint length {len(data)} != {need}")
    pos = list(struct.unpack_from(f"<{n}d", data, off))
    vel = list(struct.unpack_from(f"<{n}d", data, off + 8 * n)) if flags & 1 else None
    return seq, t, pos, vel


def pack_state(seq, t, mode, flags, pos, vel, eff):
    n = len(pos)
    vals = []
    for i in range(n):
        vals += [pos[i], vel[i], eff[i]]
    return ST_HDR.pack(ST_MAGIC, seq & 0xFFFFFFFF, t, mode, flags, n) + struct.pack(f"<{3 * n}d", *vals)


def unpack_state(data):
    magic, seq, t, mode, flags, n = ST_HDR.unpack_from(data)
    if magic != ST_MAGIC:
        raise ValueError("bad magic")
    v = struct.unpack_from(f"<{3 * n}d", data, ST_HDR.size)
    return {"seq": seq, "time": t, "mode": mode, "flags": flags,
            "pos": list(v[0::3]), "vel": list(v[1::3]), "effort": list(v[2::3])}
