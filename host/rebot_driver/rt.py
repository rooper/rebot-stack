"""Best-effort timing hardening for the control thread (macOS and Linux)."""

import ctypes
import ctypes.util
import gc
import os
import subprocess
import sys

QOS_CLASS_USER_INTERACTIVE = 0x21


def harden_thread():
    """Call from the control thread. Returns a description of what was applied."""
    done = []
    if sys.platform == "darwin":
        try:
            libc = ctypes.CDLL(ctypes.util.find_library("c"))
            if libc.pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0) == 0:
                done.append("qos=user-interactive")
        except Exception as e:
            done.append(f"qos failed: {e}")
    elif sys.platform.startswith("linux"):
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(80))
            done.append("SCHED_FIFO 80")
        except (PermissionError, AttributeError, OSError):
            try:
                os.nice(-10)
                done.append("nice -10")
            except OSError:
                done.append("default scheduling (no privileges)")
    return ", ".join(done)


def harden_process():
    """Freeze startup objects out of the GC and keep the machine awake while the driver runs."""
    # Python hands the GIL between threads every 5 ms by default; the control thread must not wait that long.
    sys.setswitchinterval(0.0005)
    gc.collect()
    gc.freeze()
    gc.set_threshold(50_000, 50, 1000)
    if sys.platform == "darwin":
        try:
            # -i: no idle sleep, -s: no system sleep on AC; ends when this process exits.
            return subprocess.Popen(["caffeinate", "-i", "-s", "-w", str(os.getpid())],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            return None
    return None
