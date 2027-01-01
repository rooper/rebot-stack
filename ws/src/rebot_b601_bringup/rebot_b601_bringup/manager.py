"""Arm manager: arming/parking services, driver status, controller resync.

Services (std_srvs/Trigger): /rebot/enable /rebot/park /rebot/home /rebot/hold /rebot/clear
/rebot/disable (only at home) /rebot/disable_force.  Status: /rebot/status (std_msgs/String, JSON, 10 Hz).

hardware:=driver  forwards to rebot-driver's HTTP API, then restarts the trajectory controllers so they
                  start from the arm's actual pose (the driver refuses streams that do not).
hardware:=mock    emulates arming so the same tools work in pure simulation.
"""

import json
import threading
import time
import http.client
import urllib.parse

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ALL_CONTROLLERS = ["arm_controller", "gripper_controller"]
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
HOME = [0.0, 0.0, 0.0, -0.05, 0.0, 0.0]   # J4 just clear of the forearm
READY = [0.0, -1.0, -1.2, 0.6, 0.0, 0.0]     # SRDF "ready": arm out over the table, clear of all limits
HOVER = [0.0, -1.521, -1.152, 1.202, 0.0, 0.0]  # SRDF "hover": gripper straight down, 12 cm over the table


class Manager(Node):
    def __init__(self):
        super().__init__("rebot_manager")
        self.hardware = self.declare_parameter("hardware", "mock").value
        self.url = self.declare_parameter("driver_url", "http://host.docker.internal:7700").value
        u = urllib.parse.urlsplit(self.url)
        self.host, self.port = u.hostname, u.port or 80
        self._tls = threading.local()
        self.confirm = self.declare_parameter("enable_confirm", "B601-DM").value
        tool = self.declare_parameter("tool", "gripper").value
        self.controllers = [c for c in ALL_CONTROLLERS if c != "gripper_controller" or tool == "gripper"]
        self.cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(String, "/rebot/status", 10)
        self.list_hw = self.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components",
                                          callback_group=ReentrantCallbackGroup())
        self.set_hw = self.create_client(SetHardwareComponentState,
                                         "/controller_manager/set_hardware_component_state",
                                         callback_group=ReentrantCallbackGroup())
        self.resync_tries = 0
        self.list_ctrl = self.create_client(ListControllers, "/controller_manager/list_controllers",
                                            callback_group=ReentrantCallbackGroup())
        self.switch = self.create_client(SwitchController, "/controller_manager/switch_controller",
                                         callback_group=self.cb)
        self.arm_traj = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.state = {"mode": "UNKNOWN", "message": "starting"}
        self.joints = {}
        self.create_subscription(JointState, "/joint_states", self._js, 10, callback_group=self.cb)
        self.mock_enabled = False
        self.last_resync = 0.0
        self.lock = threading.Lock()
        self.move_group = ActionClient(self, MoveGroup, "/move_action", callback_group=self.cb)
        self.servo_pause = self.create_client(SetBool, "/servo_node/pause_servo", callback_group=self.cb)
        self.ready_lock = threading.Lock()
        for name, fn in [("enable", self.enable), ("park", self.park), ("home", self.home), ("hold", self.hold),
                         ("ready", self.ready),
                         ("hover", self.hover),
                         ("clear", self.clear), ("disable", self.disable), ("disable_force", self.disable_force)]:
            self.create_service(Trigger, f"/rebot/{name}", self._wrap(fn), callback_group=self.cb)
        self.create_timer(0.1, self.tick, callback_group=self.cb)
        self.get_logger().info(f"rebot manager ({self.hardware})")

    def _js(self, m):
        self.joints.update(zip(m.name, m.position))

    def unpark(self):
        """Folded at rest the wrist leans on the forearm (a collision in the model); lift it clear."""
        j = self.joints
        if not j or not (j.get("joint2", -1) > -0.3 and j.get("joint3", -1) > -0.3 and j.get("joint4", -1) > -0.03):
            return ""
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        target = [j[n] for n in ARM_JOINTS]
        target[3] = HOME[3]
        msg.points = [JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=1))]
        self.arm_traj.publish(msg)
        time.sleep(1.3)
        return "; wrist lifted clear of the forearm"

    # ---------------------------------------------------------------- driver http
    def http(self, method, path, body=None, timeout=3.0):
        """JSON request over a persistent connection per thread (new connections through Docker
        Desktop's host proxy are occasionally dropped). A reused connection the driver closed is
        reopened once; any other failure is reported."""
        data = json.dumps(body or {}).encode() if method == "POST" else None
        hdrs = {"Content-Type": "application/json"} if data is not None else {}
        for attempt in (0, 1):
            conn = getattr(self._tls, "conn", None)
            fresh = conn is None
            if fresh:
                conn = http.client.HTTPConnection(self.host, self.port, timeout=timeout)
                self._tls.conn = conn
            conn.timeout = timeout
            if conn.sock is not None:
                conn.sock.settimeout(timeout)
            try:
                conn.request(method, path, body=data, headers=hdrs)
                r = conn.getresponse()
                raw = r.read()
            except (http.client.RemoteDisconnected, BrokenPipeError, ConnectionResetError) as e:
                conn.close()
                self._tls.conn = None
                if fresh or attempt:
                    return False, {"error": f"rebot-driver not reachable at {self.url}: {e}"}
                continue                      # stale keep-alive connection: reopen once
            except (OSError, http.client.HTTPException) as e:
                conn.close()
                self._tls.conn = None
                return False, {"error": f"rebot-driver not reachable at {self.url}: {e}"}
            try:
                obj = json.loads(raw)
            except json.JSONDecodeError:
                return False, {"error": f"HTTP {r.status}: non-JSON reply"}
            return (200 <= r.status < 300), obj
        return False, {"error": f"rebot-driver not reachable at {self.url}"}

    # ---------------------------------------------------------------- controller resync
    def _call(self, client, req, timeout):
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def ensure_hardware(self):
        """Reconnect the ros2_control hardware if it dropped the driver (driver restart or stall)."""
        if not self.list_hw.wait_for_service(timeout_sec=2.0):
            return False, "controller_manager not available"
        res = self._call(self.list_hw, ListHardwareComponents.Request(), 3.0)
        if res is None:
            return False, "controller_manager did not list hardware"
        for c in res.component:
            if c.state.id == State.PRIMARY_STATE_ACTIVE:
                continue
            self.get_logger().warning(f"hardware '{c.name}' is {c.state.label}; reconnecting to the driver")
            req = SetHardwareComponentState.Request(name=c.name)
            req.target_state = State(id=State.PRIMARY_STATE_ACTIVE, label="active")
            r = self._call(self.set_hw, req, 35.0)
            if r is None or not r.ok:
                return False, f"could not reactivate hardware '{c.name}' (was {c.state.label})"
        return True, ""

    def restart_controllers(self, manual=False):
        if manual:
            self.resync_tries = 0
        ok, why = self.ensure_hardware()
        if not ok:
            return False, why
        if not self.switch.wait_for_service(timeout_sec=2.0):
            return False, "controller_manager not available"
        # deactivate whatever is active (best effort: some may already be inactive), then activate strictly
        off = SwitchController.Request(deactivate_controllers=self.controllers,
                                       strictness=SwitchController.Request.BEST_EFFORT)
        self._call(self.switch, off, 5.0)
        on = SwitchController.Request(activate_controllers=self.controllers + ["joint_state_broadcaster"],
                                      strictness=SwitchController.Request.BEST_EFFORT)
        self._call(self.switch, on, 5.0)
        self.last_resync = time.monotonic()
        res = self._call(self.list_ctrl, ListControllers.Request(), 3.0)
        if res is None:
            return False, "controller_manager did not list controllers"
        states = {c.name: c.state for c in res.controller}
        bad = [f"{n} {states.get(n, 'missing')}" for n in self.controllers + ["joint_state_broadcaster"]
               if states.get(n) != "active"]
        if bad:
            return False, "controller restart failed: " + ", ".join(bad)
        return True, "controllers restarted from the current pose"

    def wait_mode(self, want, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            ok, st = self.http("GET", "/state", timeout=1.0)
            if ok and st["mode"] in want:
                return st
            if ok and st["mode"] == "FAULT":
                return st
            time.sleep(0.05)
        return None

    # ---------------------------------------------------------------- services
    def _wrap(self, fn):
        def cb(req, resp):
            with self.lock:
                try:
                    resp.success, resp.message = fn()
                except Exception as e:
                    resp.success, resp.message = False, f"{type(e).__name__}: {e}"
            if resp.success:
                self.get_logger().info(f"{fn.__name__}: {resp.message}")
            else:
                self.get_logger().warning(f"{fn.__name__} refused: {resp.message}")
            return resp
        return cb

    def enable(self):
        if self.hardware == "mock":
            self.mock_enabled = True
            return True, "enabled (mock)" + self.unpark()
        ok, r = self.http("POST", "/enable", {"confirm": self.confirm})
        if not ok:
            return False, r.get("error", str(r))
        st = self.wait_mode({"ACTIVE"}, 4.0)
        if not st or st["mode"] != "ACTIVE":
            return False, f"driver did not become active: {st and st['message']}"
        ok, msg = self.restart_controllers(manual=True)
        if ok:
            time.sleep(0.2)
            msg += self.unpark()
        return ok, "enabled; " + msg

    def _driver_cmd(self, path, settle_modes=None, timeout=60.0):
        ok, r = self.http("POST", path)
        if not ok:
            return False, r.get("error", str(r))
        if settle_modes:
            st = self.wait_mode(settle_modes, timeout)
            if not st:
                return False, f"timed out waiting for {sorted(settle_modes)}"
            if st["mode"] == "FAULT":
                return False, st["message"]
            if st["mode"] == "ACTIVE":
                self.restart_controllers(manual=True)
            return True, st["message"]
        return True, r.get("result", "ok")

    def mock_home(self):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        msg.points = [JointTrajectoryPoint(positions=HOME, time_from_start=Duration(sec=4))]
        self.arm_traj.publish(msg)
        time.sleep(4.3)

    def park(self):
        if self.hardware == "mock":
            self.mock_home()
            self.mock_enabled = False
            return True, "parked (mock)"
        return self._driver_cmd("/park", {"IDLE"})

    def home(self):
        if self.hardware == "mock":
            self.mock_home()
            return True, "homing (mock)"
        return self._driver_cmd("/home", {"ACTIVE"})

    def ready(self):
        """Planned, collision-checked move to the ready pose (a good start for jogging)."""
        return self.planned_move("ready", READY)

    def hover(self):
        """Planned move to the top-down pick-and-place start pose."""
        return self.planned_move("hover", HOVER)

    def planned_move(self, name, joints):
        if not self.ready_lock.acquire(blocking=False):
            return False, "a planned move is already running"
        try:
            return self._planned_move(name, joints)
        finally:
            self.ready_lock.release()

    def _planned_move(self, name, joints):
        if self.state.get("mode") != "ACTIVE":
            return False, f"arm is {self.state.get('mode')}: enable it first"
        if not self.move_group.wait_for_server(timeout_sec=3.0):
            return False, "MoveIt move_group not available"
        # Servo's output topic preempts the planned trajectory in the arm controller, so the move
        # stalls until MoveIt times out. Pause it; the gamepad un-pauses it on the next jog.
        if self.servo_pause.service_is_ready():
            f = self.servo_pause.call_async(SetBool.Request(data=True))
            t0 = time.monotonic()
            while not f.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.01)
            if not (f.done() and f.result().success):
                return False, f"could not pause MoveIt Servo before the {name} move"
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = "arm"
        r.pipeline_id, r.planner_id = "ompl", "RRTConnectkConfigDefault"
        r.num_planning_attempts, r.allowed_planning_time = 3, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.3
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=v, tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            for n, v in zip(ARM_JOINTS, joints)])]
        g.planning_options.plan_only = False
        g.planning_options.replan = True
        g.planning_options.replan_attempts = 3
        send = self.move_group.send_goal_async(g)
        t0 = time.monotonic()
        while not send.done() and time.monotonic() - t0 < 5:
            time.sleep(0.02)
        if not send.done() or not send.result().accepted:
            return False, f"{name} move rejected by MoveIt"
        res = send.result().get_result_async()
        while not res.done() and time.monotonic() - t0 < 60:
            time.sleep(0.02)
        if not res.done():
            return False, f"{name} move timed out"
        code = res.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return False, f"{name} move failed (MoveIt error {code})"
        return True, f"at {name} pose"

    def hold(self):
        if self.hardware == "mock":
            return True, "hold (mock)"
        ok, msg = self._driver_cmd("/hold")
        if ok:
            self.restart_controllers(manual=True)
        return ok, msg

    def clear(self):
        if self.hardware == "mock":
            return True, "no fault (mock)"
        ok, msg = self._driver_cmd("/clear")
        if ok:
            self.restart_controllers(manual=True)
        return ok, msg

    def disable(self):
        if self.hardware == "mock":
            self.mock_enabled = False
            return True, "disabled (mock)"
        return self._driver_cmd("/disable")

    def disable_force(self):
        if self.hardware == "mock":
            self.mock_enabled = False
            return True, "disabled (mock)"
        ok, r = self.http("POST", "/disable", {"force": True})
        return ok, r.get("result") or r.get("error", "")

    # ---------------------------------------------------------------- status
    def tick(self):
        if self.hardware == "mock":
            st = {"mode": "ACTIVE" if self.mock_enabled else "IDLE", "hardware": "mock",
                  "message": "mock hardware", "enabled": self.mock_enabled, "fault": "", "comm_ok": True}
        else:
            ok, st = self.http("GET", "/state", timeout=0.5)
            if not ok:
                st = {"mode": "NO_DRIVER", "message": st.get("error", ""), "enabled": False, "fault": "",
                      "comm_ok": False}
            st["hardware"] = "driver"
            # resync: the driver refuses a stream that does not start at the arm (e.g. after homing).
            if ok and st.get("stream_captured"):
                self.resync_tries = 0
            if ok and st.get("mode") == "ACTIVE" and not st.get("stream_captured") and st.get("stream_error") \
                    and time.monotonic() - self.last_resync > 1.0 and not self.lock.locked():
                if self.resync_tries < 3:
                    self.resync_tries += 1
                    self.get_logger().warning(f"resyncing controllers ({self.resync_tries}/3): {st['stream_error']}")
                    threading.Thread(target=self.restart_controllers, daemon=True).start()
                elif self.resync_tries == 3:
                    self.resync_tries += 1
                    self.get_logger().error("controllers could not resync to the arm after 3 tries; the arm is "
                                            f"holding and will not follow commands. Last error: {st['stream_error']}. "
                                            "Call /rebot/hold or re-enable.")
                self.last_resync = time.monotonic()
            if self.resync_tries > 3:
                st["message"] = "controllers out of sync with the arm (holding): " + st.get("stream_error", "")
        self.state = st
        self.pub.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    n = Manager()
    ex = MultiThreadedExecutor(4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
