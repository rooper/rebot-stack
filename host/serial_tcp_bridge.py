#!/usr/bin/env python3
"""Low-latency serial <-> TCP bridge for using a USB serial device from Docker on macOS.

Docker Desktop for Mac cannot pass USB devices into containers. Run this on the
Mac; inside the container run
    socat PTY,link=/dev/ttyDM,raw,echo=0 TCP:host.docker.internal:5555,nodelay
and point the driver at /dev/ttyDM.

One client at a time (a second connection is refused so two controllers can
never share the bus). Non-blocking I/O with select, TCP_NODELAY, no buffering.

    serial_tcp_bridge.py /dev/cu.usbmodemXXXX [--port 5555] [--bind 127.0.0.1]
"""

import argparse
import errno
import os
import select
import socket
import sys
import termios
import time
import tty


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def write_all(fd_or_sock, data, is_sock):
    view = memoryview(data)
    while view:
        try:
            n = fd_or_sock.send(view) if is_sock else os.write(fd_or_sock, view)
            view = view[n:]
        except BlockingIOError:
            select.select([], [fd_or_sock], [], 0.01)
        except OSError as e:
            if e.errno == errno.EAGAIN:
                select.select([], [fd_or_sock], [], 0.01)
            else:
                raise


def serve(dev, port, bind):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind, port))
    srv.listen(2)
    print(f"serial_tcp_bridge: {dev} <-> {bind}:{port}", flush=True)
    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setblocking(False)
        print(f"client {addr} connected", flush=True)
        try:
            fd = open_serial(dev)
        except OSError as e:
            print(f"cannot open {dev}: {e}", flush=True)
            conn.close()
            time.sleep(1)
            continue
        try:
            while True:
                r, _, _ = select.select([fd, conn, srv], [], [], 1.0)
                if srv in r:  # refuse a second client
                    extra, a2 = srv.accept()
                    print(f"refused second client {a2}", flush=True)
                    extra.close()
                if fd in r:
                    try:
                        data = os.read(fd, 4096)
                    except BlockingIOError:
                        data = b""
                    if data:
                        write_all(conn, data, True)
                if conn in r:
                    try:
                        data = conn.recv(4096)
                    except BlockingIOError:
                        continue
                    if not data:
                        break
                    write_all(fd, data, False)
        except (ConnectionError, OSError) as e:
            print(f"connection ended: {e}", flush=True)
        finally:
            conn.close()
            os.close(fd)
            print("client disconnected", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("device")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--bind", default="127.0.0.1",
                    help="127.0.0.1 is reachable from Docker Desktop via host.docker.internal")
    a = ap.parse_args()
    serve(a.device, a.port, a.bind)


if __name__ == "__main__":
    sys.exit(main())
