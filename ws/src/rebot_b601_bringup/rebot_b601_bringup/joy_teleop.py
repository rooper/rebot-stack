"""Gamepad -> MoveIt Servo (Cartesian jog) with a dead-man button.

Expects sensor_msgs/Joy in the layout published by host/gamepad_bridge.py (SDL standard mapping):
  axes:    0 LX(right+) 1 LY(up+) 2 RX(right+) 3 RY(up+) 4 LT(0..1) 5 RT(0..1)
  buttons: 0 A 1 B 2 X 3 Y 4 LB 5 RB 6 Back 7 Start 8 Guide 9 LS 10 RS 11 Up 12 Down 13 Left 14 Right

Controls (hold LB = dead-man; releasing it stops motion, the arm holds):
  LB + left stick      move in the horizontal plane      LB + right stick Y   up / down
  LB + right stick X   rotate about vertical (yaw)       LB + RB + sticks     tilt (roll / pitch)
  LB + D-pad           wrist roll / pitch                X                    toggle base / tool frame
  RT / LT              close / open gripper              B                    stop and hold
  LB + Y               home                              hold Start 1 s       enable (arm)
  LB + A               ready pose (start here: home is folded at joint limits)
  hold Back 1 s        park (home, then torque off)
"""

import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

A, B, X, Y, LB, RB, BACK, START = 0, 1, 2, 3, 4, 5, 6, 7
UP, DOWN, LEFT, RIGHT = 11, 12, 13, 14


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
        self.tool = self.declare_parameter("tool_frame", "gripper_tcp").value
        self.cb = ReentrantCallbackGroup()
        self.twist_pub = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
        self.grip_pub = self.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.status_pub = self.create_publisher(String, "/rebot/teleop_status", 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10, callback_group=self.cb)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10, callback_group=self.cb)
        self.srv_type = self.create_client(ServoCommandType, "/servo_node/switch_command_type", callback_group=self.cb)
        self.srv_pause = self.create_client(SetBool, "/servo_node/pause_servo", callback_group=self.cb)
        self.rebot = {n: self.create_client(Trigger, f"/rebot/{n}", callback_group=self.cb)
                      for n in ("enable", "park", "home", "hold", "ready")}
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
            hint = f"{m.message}: press LB+A to go to the ready pose, then jog"
        elif m.code in (ServoStatus.HALT_FOR_SINGULARITY, ServoStatus.HALT_FOR_COLLISION):
            hint = f"{m.message}: jog back the way you came, or press LB+A for the ready pose"
        if hint:
            self.last_hint = time.monotonic()
            self.say(hint)

    def call(self, name):
        if name in ("home", "ready"):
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
        if pressed(X):
            self.frame_tool = not self.frame_tool
            self.say(f"jog frame: {'tool' if self.frame_tool else 'base'}")
        if b[LB] and pressed(Y):
            self.stop_twist()
            self.call("home")
        if b[LB] and pressed(A):
            self.stop_twist()
            self.call("ready")

        # gripper: rate control from triggers, always available
        rate = (ax[4] - ax[5]) * self.grip_speed   # LT opens (+), RT closes (-)
        if abs(rate) > 0.002 and self.grip_meas is not None:
            if self.grip is None:
                self.grip = self.grip_meas
            self.grip = min(0.040, max(0.0, self.grip + rate * 0.05))
            t = JointTrajectory()
            t.joint_names = ["finger_left"]
            t.points = [JointTrajectoryPoint(positions=[self.grip], time_from_start=Duration(nanosec=100_000_000))]
            self.grip_pub.publish(t)
        elif abs(rate) <= 0.002:
            self.grip = None

        if b[LB] and self.busy:
            self.prev = b                # a planned move is running: don't fight it with jog commands
            return
        if b[LB]:
            if not self.ensure_servo():
                self.prev = b
                return
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.tool if self.frame_tool else self.base
            lx, ly, rx, ry = dz(ax[0]), dz(ax[1]), dz(ax[2]), dz(ax[3])
            if b[RB]:
                m.twist.angular.x = -lx * self.ang
                m.twist.angular.y = ly * self.ang
                m.twist.angular.z = -rx * self.ang
            else:
                m.twist.linear.x = ly * self.lin
                m.twist.linear.y = -lx * self.lin
                m.twist.linear.z = ry * self.lin
                m.twist.angular.z = -rx * self.ang
            m.twist.angular.x += (b[RIGHT] - b[LEFT]) * self.ang * 0.6
            m.twist.angular.y += (b[UP] - b[DOWN]) * self.ang * 0.6
            self.twist_pub.publish(m)
            self.moving = True
        else:
            self.stop_twist()
        self.prev = b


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
