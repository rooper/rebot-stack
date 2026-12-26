"""Gamepad bridge mapping matches the layout joy_teleop expects (no physical pad needed)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import pygame  # noqa: E402
import gamepad_bridge as gb  # noqa: E402

# joy_teleop: A, B, X, Y, LB, RB, BACK, START = 0..7; axes 0 LX 1 LY(up+) 2 RX 3 RY(up+) 4 LT 5 RT
EXPECT_BUTTONS = ["A", "B", "X", "Y", "LEFTSHOULDER", "RIGHTSHOULDER", "BACK", "START", "GUIDE",
                  "LEFTSTICK", "RIGHTSTICK", "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT"]


class FakePad:
    def __init__(self, axes=None, pressed=()):
        self.axes, self.pressed = axes or {}, set(pressed)

    def get_axis(self, a):
        return self.axes.get(a, 0)

    def get_button(self, b):
        return b in self.pressed


def test_button_indices():
    for i, name in enumerate(EXPECT_BUTTONS):
        _, buttons = gb.read(FakePad(pressed=[getattr(pygame, "CONTROLLER_BUTTON_" + name)]))
        assert buttons[i] == 1 and sum(buttons) == 1, (name, buttons)


def test_axes_signs_and_ranges():
    full = 32767
    axes, _ = gb.read(FakePad({pygame.CONTROLLER_AXIS_LEFTX: full, pygame.CONTROLLER_AXIS_LEFTY: -full,
                               pygame.CONTROLLER_AXIS_RIGHTX: -full, pygame.CONTROLLER_AXIS_RIGHTY: full,
                               pygame.CONTROLLER_AXIS_TRIGGERLEFT: full, pygame.CONTROLLER_AXIS_TRIGGERRIGHT: 0}))
    assert axes == [1.0, 1.0, -1.0, -1.0, 1.0, 0.0]          # stick up (SDL -y) -> +1
    axes, _ = gb.read(FakePad({pygame.CONTROLLER_AXIS_LEFTY: 32768}))   # SDL min is -32768
    assert axes[1] == -1.0 and all(-1.0 <= a <= 1.0 for a in axes)


def test_neutral_pad_is_zero():
    axes, buttons = gb.read(FakePad())
    assert axes == [0.0] * 6 and buttons == [0] * 15
