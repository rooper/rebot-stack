"""Gamepad -> MoveIt Servo (Cartesian jog) with a dead-man button.

Expects sensor_msgs/Joy in the layout published by host/gamepad_bridge.py (SDL standard mapping):
  axes:    0 LX(right+) 1 LY(up+) 2 RX(right+) 3 RY(up+) 4 LT(0..1) 5 RT(0..1)
  buttons: 0 A 1 B 2 X 3 Y 4 LB 5 RB 6 Back 7 Start 8 Guide 9 LS 10 RS 11 Up 12 Down 13 Left 14 Right

Two modes (Y toggles). Hold LB = dead-man in both; releasing it stops motion, the arm holds.

Top-down (default, for pick and place): the gripper is held pointing straight down.
  LB + left stick      move over the table               LB + right stick Y   down / up
  LB + right stick X   turn the gripper                  LB + RB + sticks     slow (precise)
  LB + A               hover pose (gripper down, 12 cm over the table)
  A                    open / close the gripper
  The fingertips stop a few mm above the table; jogging up or sideways always works.

Free (6-DOF):
  LB + left stick      move in the horizontal plane      LB + right stick Y   up / down
  LB + right stick X   rotate about vertical (yaw)       LB + RB + sticks     tilt (roll / pitch)
  LB + D-pad           wrist roll / pitch                X                    toggle base / tool frame
  LB + A               ready pose (start here: home is folded at joint limits)

Both: RT / LT close / open gripper gradually, B stop and hold, LB + Y home,
      hold Start 1 s enable, hold Back 1 s park (home, then torque off).
"""


import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

A, B, X, Y, LB, RB, BACK, START = 0, 1, 2, 3, 4, 5, 6, 7
UP, DOWN, LEFT, RIGHT = 11, 12, 13, 14


from .teleop_math import (GRIP_OPEN, TABLE_STOP, TIP_BELOW_TCP, StickFilter, envelope_point, expo,  # noqa: E402
                          quat_to_zaxis, top_down_twist)

RATE_HZ = 100.0        # jog commands go out on this fixed clock, not at the gamepad's irregular rate
RELEASE_TAU = 0.02     # s per filter stage after LB is let go: dead-man stops within ~0.1 s


def dz(v, d=0.12):
    if abs(v) < d:
        return 0.0
    return (abs(v) - d) / (1 - d) * (1 if v > 0 else -1)


class JoyTeleop(Node):
    def __init__(self):
        super().__init__("rebot_joy_teleop")
        self.lin = self.declare_parameter("max_linear", 0.15).value      # m/s
        self.ang = self.declare_parameter("max_angular", 0.8).value      # rad/s
        self.grip_speed = self.declare_parameter("gripper_speed", 0.04).value  # m/s
        self.base = self.declare_parameter("base_frame", "base_link").value
        self.tool = self.declare_parameter("tool_frame", "tool_tcp").value
        self.has_gripper = self.declare_parameter("tool", "gripper").value == "gripper"
        # how far the tool's lowest point sits below tool_tcp when it points down (table stop):
        # the gripper's fingertips 15 mm; the phone's camera face is its lowest point
        self.tip_below = self.declare_parameter("tip_below_tcp", TIP_BELOW_TCP if self.has_gripper else 0.0).value
        # how far above the table that lowest point stops. The gripper's fingertips may touch the
        # table (allowed contact), so they stop close; any other tool is collision-checked against the
        # floor, and Servo slows every direction inside 3 cm of it (scene_collision_proximity_threshold),
        # which would leave the tool unable to jog back up: stop it outside that zone.
        self.table_stop = self.declare_parameter("table_stop", TABLE_STOP if self.has_gripper else 0.035).value
        self.cb = ReentrantCallbackGroup()
        self.twist_pub = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
        self.grip_pub = self.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.status_pub = self.create_publisher(String, "/rebot/teleop_status", 10)
        # one /joy message at a time: parallel callbacks both saw a fresh button edge (double presses).
        # The jog tick shares the group, so it never sees half-updated input.
        self.joy_cb = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Joy, "/joy", self.on_joy, 10, callback_group=self.joy_cb)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10, callback_group=self.cb)
        self.srv_type = self.create_client(ServoCommandType, "/servo_node/switch_command_type", callback_group=self.cb)
        self.srv_pause = self.create_client(SetBool, "/servo_node/pause_servo", callback_group=self.cb)
        self.rebot = {n: self.create_client(Trigger, f"/rebot/{n}", callback_group=self.cb)
                      for n in ("enable", "park", "home", "hold", "ready", "hover")}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.top_down = self.declare_parameter("top_down", True).value
        self.table_z = self.declare_parameter("table_z", 0.0).value   # table surface in base_link (m)
        self.busy = None          # name of a planned move in progress; jogging waits for it
        self.last_hint = 0.0
        self.create_subscription(ServoStatus, "/servo_node/status", self.on_servo_status, 10,
                                 callback_group=self.cb)
        self.prev = []
        self.held_since = {}
        self.frame_tool = False
        self.servo_ready = False
        self.servo_setup_running = False
        self.moving = False
        self.grip = None
        self.grip_meas = None
        self.last_joy = 0.0
        self.ax = [0.0] * 6
        self.btn = [0] * 15
        self.filt = StickFilter(6)
        self.last_tick = time.monotonic()
        self.create_timer(1.0 / RATE_HZ, self.tick, callback_group=self.joy_cb)
        self.create_timer(0.05, self.watchdog, callback_group=self.cb)
        self.get_logger().info("gamepad teleop ready: hold LB to move")

    def on_js(self, msg):
        if "finger_left" in msg.name:
            self.grip_meas = msg.position[msg.name.index("finger_left")]

    def ensure_servo(self):
        """Non-blocking: returns readiness; starts the Servo setup in the background if needed."""
        if self.servo_ready:
            return True
        if not self.servo_setup_running:
            self.servo_setup_running = True
            threading.Thread(target=self._setup_servo, daemon=True).start()
        return False

    def _setup_servo(self):
        try:
            if not (self.srv_type.wait_for_service(2.0) and self.srv_pause.wait_for_service(2.0)):
                self.say("MoveIt Servo not available")
                return
            f1 = self.srv_type.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST))
            f2 = self.srv_pause.call_async(SetBool.Request(data=False))
            t0 = time.monotonic()
            while not (f1.done() and f2.done()) and time.monotonic() - t0 < 3.0:
                time.sleep(0.01)
            ok = f1.done() and f2.done() and f1.result().success and f2.result().success
            self.servo_ready = bool(ok)
            self.say("MoveIt Servo ready (twist)" if ok else "could not start MoveIt Servo")
        finally:
            self.servo_setup_running = False

    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def on_servo_status(self, m):
        # tell the operator why the arm isn't moving, at most every 3 s
        if not self.moving or time.monotonic() - self.last_hint < 3.0:
            return
        hint = None
        if m.code == ServoStatus.JOINT_BOUND:
            hint = f"{m.message}: jog back, or press LB+A for the {'hover' if self.top_down else 'ready'} pose"
        elif m.code in (ServoStatus.HALT_FOR_SINGULARITY, ServoStatus.HALT_FOR_COLLISION):
            hint = f"{m.message}: jog back the way you came, or press LB+A for the {'hover' if self.top_down else 'ready'} pose"
        if hint:
            self.last_hint = time.monotonic()
            self.say(hint)

    def call(self, name):
        if name in ("home", "ready", "hover"):
            if self.busy:
                self.say(f"still moving to {self.busy}: wait for it to finish")
                return
            self.busy = name
            self.say(f"{name}: moving")
        def run():
            c = self.rebot[name]
            if not c.wait_for_service(1.0):
                self.say(f"/rebot/{name} unavailable")
                return
            fut = c.call_async(Trigger.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 90:
                time.sleep(0.02)
            r = fut.result() if fut.done() else None
            self.say(f"{name}: {r.message}" if r else f"{name}: no response")
            self.servo_ready = False  # controllers may have restarted; re-arm Servo on next use
            if self.busy == name:
                self.busy = None
        threading.Thread(target=run, daemon=True).start()

    def stop_twist(self):
        """Stop jogging now (B, mode change, planned move, lost input): no ramp."""
        self.filt.reset()
        self._send_stop()

    def _send_stop(self):
        if self.moving:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.base
            self.twist_pub.publish(m)
        self.moving = False

    def watchdog(self):
        if self.moving and time.monotonic() - self.last_joy > 0.25:
            self.say("gamepad silent: stopping")
            self.stop_twist()

    def on_joy(self, j):
        self.last_joy = time.monotonic()
        b = list(j.buttons) + [0] * (15 - len(j.buttons))
        ax = list(j.axes) + [0.0] * (6 - len(j.axes))
        prev = self.prev or [0] * len(b)
        pressed = lambda k: b[k] and not prev[k]
        now = time.monotonic()
        for k in (START, BACK):
            if b[k]:
                self.held_since.setdefault(k, now)
            else:
                self.held_since.pop(k, None)
        if START in self.held_since and now - self.held_since[START] > 1.0:
            self.held_since[START] = float("inf")
            self.call("enable")
        if BACK in self.held_since and now - self.held_since[BACK] > 1.0:
            self.held_since[BACK] = float("inf")
            self.stop_twist()
            self.call("park")
        if pressed(B):
            self.stop_twist()
            self.call("hold")
        if pressed(X) and not self.top_down:
            self.frame_tool = not self.frame_tool
            self.say(f"jog frame: {'tool' if self.frame_tool else 'base'}")
        if pressed(Y) and not b[LB]:
            self.stop_twist()
            self.top_down = not self.top_down
            self.say("mode: top-down (gripper points down; LB+A hover)" if self.top_down
                     else "mode: free 6-DOF (LB+A ready)")
        if b[LB] and pressed(Y):
            self.stop_twist()
            self.call("home")
        if b[LB] and pressed(A):
            self.stop_twist()
            self.call("hover" if self.top_down else "ready")
        if pressed(A) and not b[LB] and not self.has_gripper:
            self.say("no gripper fitted (tool: phone holder)")
        if pressed(A) and not b[LB] and self.grip_meas is not None and self.has_gripper:
            target = 0.0 if self.grip_meas > 0.01 else GRIP_OPEN
            self.grip = None
            t = JointTrajectory()
            t.joint_names = ["finger_left"]
            t.points = [JointTrajectoryPoint(positions=[target], time_from_start=Duration(nanosec=800_000_000))]
            self.grip_pub.publish(t)
            self.say("gripper: closing" if target == 0.0 else "gripper: opening")

        # gripper: rate control from triggers, always available
        rate = (ax[4] - ax[5]) * self.grip_speed   # LT opens (+), RT closes (-)
        if abs(rate) > 0.002 and self.grip_meas is not None and self.has_gripper:
            if self.grip is None:
                self.grip = self.grip_meas
            self.grip = min(0.040, max(0.0, self.grip + rate * 0.05))
            t = JointTrajectory()
            t.joint_names = ["finger_left"]
            t.points = [JointTrajectoryPoint(positions=[self.grip], time_from_start=Duration(nanosec=100_000_000))]
            self.grip_pub.publish(t)
        elif abs(rate) <= 0.002:
            self.grip = None

        self.ax, self.btn = ax, b
        self.prev = b

    def _wanted(self):
        """Filter input from the latest gamepad state: what the operator asks for right now."""
        b, ax = self.btn, self.ax
        if not b[LB] or self.busy or time.monotonic() - self.last_joy > 0.25:
            return [0.0] * 6, False
        if not self.ensure_servo():
            return [0.0] * 6, False
        lx, ly, rx, ry = (expo(dz(a)) for a in ax[:4])
        if self.top_down:
            k = 0.3 if b[RB] else 1.0         # filtered too, so pressing RB eases the speed down
            return [lx * k, ly * k, rx * k, ry * k, 0.0, 0.0], True
        if b[RB]:
            return [0.0, 0.0, 0.0, -lx, ly, -rx], True
        return [ly, -lx, ry, (b[RIGHT] - b[LEFT]) * 0.6, (b[UP] - b[DOWN]) * 0.6, -rx], True

    def tick(self):
        """Fixed-rate jog: smooth the operator's input, then turn it into a twist for Servo. The
        table, envelope and tilt rules are applied after the smoothing, on the latest tool pose, so
        the smoothing can never carry the gripper past them."""
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        u, held = self._wanted()
        x = self.filt.step(u, dt, None if held else RELEASE_TAU)
        if self.filt.idle():
            self._send_stop()
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        if self.top_down:
            try:
                tr = self.tf.lookup_transform(self.base, self.tool, Time())
                fl = self.tf.lookup_transform(self.base, "link6", Time())
            except Exception as e:
                self.say(f"top-down mode needs the tool pose and cannot get it: {e}")
                self.stop_twist()
                return
            r, t = tr.transform.rotation, tr.transform.translation
            za = quat_to_zaxis((r.x, r.y, r.z, r.w))
            fr, ft = fl.transform.rotation, fl.transform.translation
            ex, ey, ez = envelope_point((ft.x, ft.y, ft.z), quat_to_zaxis((fr.x, fr.y, fr.z, fr.w)))
            (vx, vy, vz), (wx, wy, wz) = top_down_twist(za, t.z - self.table_z - self.tip_below * max(0.0, -za[2]),
                                                        x[0], x[1], x[2], x[3], self.lin, self.ang, False,
                                                        tcp=(ex, ey, ez - self.table_z), table_stop=self.table_stop)
            m.header.frame_id = self.base
        else:
            vx, vy, vz = x[0] * self.lin, x[1] * self.lin, x[2] * self.lin
            wx, wy, wz = x[3] * self.ang, x[4] * self.ang, x[5] * self.ang
            m.header.frame_id = self.tool if self.frame_tool else self.base
        if not any((vx, vy, vz, wx, wy, wz)):
            # nothing to do (blocked at a boundary): send nothing. Streaming zero twists makes Servo
            # rebuild its target from the measured (gravity-sagged) pose every cycle and the arm
            # creeps; without commands the arm controller holds its last commanded pose.
            self._send_stop()
            return
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = vx, vy, vz
        m.twist.angular.x, m.twist.angular.y, m.twist.angular.z = wx, wy, wz
        self.twist_pub.publish(m)
        self.moving = True


def main():
    rclpy.init()
    n = JoyTeleop()
    ex = MultiThreadedExecutor(3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
