#!/usr/bin/env python3
"""Gamepad on the Mac -> sensor_msgs/Joy on /joy (via rosbridge) for the ROS teleop node.

Docker on macOS cannot see USB/Bluetooth gamepads, so this runs on the host. Uses SDL's
GameController mapping, so Xbox, PlayStation and most other pads share one layout:
  axes:    0 LX(right+) 1 LY(up+) 2 RX(right+) 3 RY(up+) 4 LT(0..1) 5 RT(0..1)
  buttons: 0 A 1 B 2 X 3 Y 4 LB 5 RB 6 Back 7 Start 8 Guide 9 LS 10 RS 11 Up 12 Down 13 Left 14 Right

    gamepad_bridge.py [--url ws://127.0.0.1:9090] [--rate 50]
"""

import argparse
import os
import signal
import sys
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")

import pygame  # noqa: E402
from pygame._sdl2 import controller as sdlc  # noqa: E402
import roslibpy  # noqa: E402

BUTTONS = [pygame.CONTROLLER_BUTTON_A, pygame.CONTROLLER_BUTTON_B, pygame.CONTROLLER_BUTTON_X,
           pygame.CONTROLLER_BUTTON_Y, pygame.CONTROLLER_BUTTON_LEFTSHOULDER,
           pygame.CONTROLLER_BUTTON_RIGHTSHOULDER, pygame.CONTROLLER_BUTTON_BACK, pygame.CONTROLLER_BUTTON_START,
           pygame.CONTROLLER_BUTTON_GUIDE, pygame.CONTROLLER_BUTTON_LEFTSTICK, pygame.CONTROLLER_BUTTON_RIGHTSTICK,
           pygame.CONTROLLER_BUTTON_DPAD_UP, pygame.CONTROLLER_BUTTON_DPAD_DOWN, pygame.CONTROLLER_BUTTON_DPAD_LEFT,
           pygame.CONTROLLER_BUTTON_DPAD_RIGHT]


def axis(c, a):
    return c.get_axis(a) / 32767.0


def read(c):
    axes = [axis(c, pygame.CONTROLLER_AXIS_LEFTX), -axis(c, pygame.CONTROLLER_AXIS_LEFTY),
            axis(c, pygame.CONTROLLER_AXIS_RIGHTX), -axis(c, pygame.CONTROLLER_AXIS_RIGHTY),
            max(0.0, axis(c, pygame.CONTROLLER_AXIS_TRIGGERLEFT)),
            max(0.0, axis(c, pygame.CONTROLLER_AXIS_TRIGGERRIGHT))]
    return [max(-1.0, min(1.0, a)) for a in axes], [int(c.get_button(b)) for b in BUTTONS]


_last_note = None


def open_controller():
    global _last_note
    sdlc.init()
    raw = []
    for i in range(pygame.joystick.get_count()):
        if sdlc.is_controller(i):
            c = sdlc.Controller(i)
            return c, c.name
        raw.append(pygame.joystick.Joystick(i).get_name())
    note = (f"joystick(s) {raw} connected but not recognised as a standard gamepad (no SDL mapping); "
            "use an Xbox/PlayStation-style controller") if raw else "no gamepad connected; waiting"
    if note != _last_note:
        print(note, flush=True)
        _last_note = note
    return None, None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="ws://127.0.0.1:9090")
    ap.add_argument("--rate", type=float, default=50.0)
    a = ap.parse_args()
    host, port = a.url.replace("ws://", "").split(":")

    pygame.init()
    pygame.joystick.init()
    # SDL replaces SIGINT/SIGTERM handlers with a QUIT event; exit promptly instead, even mid-connect.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: os._exit(0))
    ros = roslibpy.Ros(host=host, port=int(port))
    while True:                                   # the stack may still be starting
        try:
            ros.run(timeout=10)
            break
        except Exception as e:
            print(f"waiting for rosbridge {a.url} ({e})", flush=True)
            for e in pygame.event.get(pygame.QUIT):
                return 0
            time.sleep(1.0)
    pub = roslibpy.Topic(ros, "/joy", "sensor_msgs/msg/Joy", queue_size=1)
    pub.advertise()
    # feedback: rumble when the teleop reports that a jog is blocked (joint limit, singularity, collision)
    buzz = {"pending": False}
    status = roslibpy.Topic(ros, "/rebot/teleop_status", "std_msgs/msg/String")
    status.subscribe(lambda m: (print("teleop:", m["data"], flush=True),
                                buzz.update(pending=buzz["pending"] or "halting" in m["data"])))
    print(f"connected to rosbridge {a.url}", flush=True)

    c, name = None, None
    period = 1.0 / a.rate
    while True:
        t0 = time.monotonic()
        pygame.event.pump()
        for e in pygame.event.get():
            if e.type == pygame.QUIT:          # SDL turns SIGTERM/SIGINT into QUIT
                print("stopping", flush=True)
                ros.terminate()
                return 0
            if e.type in (pygame.CONTROLLERDEVICEADDED, pygame.CONTROLLERDEVICEREMOVED, pygame.JOYDEVICEADDED,
                          pygame.JOYDEVICEREMOVED):
                c = None
        if c is None or not c.attached():
            c, name = open_controller()
            if c is None:
                time.sleep(1.0)
                continue
            print(f"gamepad: {name}", flush=True)
        if not ros.is_connected:
            print("rosbridge disconnected; reconnecting", flush=True)
            try:
                ros.run(timeout=10)
                pub.advertise()
                print(f"reconnected to rosbridge {a.url}", flush=True)
            except Exception as e:
                print(f"rosbridge not reachable ({e}); retrying", flush=True)
                time.sleep(1.0)
                continue
        if buzz["pending"]:
            buzz["pending"] = False
            try:
                c.rumble(0.6, 0.9, 400)
            except Exception as e:  # some pads have no motors
                print(f"rumble unavailable: {e}", flush=True)
        axes, buttons = read(c)
        pub.publish(roslibpy.Message({"header": {"frame_id": "gamepad"}, "axes": axes, "buttons": buttons}))
        time.sleep(max(0.0, period - (time.monotonic() - t0)))


if __name__ == "__main__":
    sys.exit(main())
