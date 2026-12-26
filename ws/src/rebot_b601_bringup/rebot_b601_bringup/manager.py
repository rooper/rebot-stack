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
import urllib.error
import urllib.request

import rclpy
from controller_manager_msgs.srv import SwitchController
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

CONTROLLERS = ["arm_controller", "gripper_controller"]
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
HOME = [0.0, 0.0, 0.0, -0.05, 0.0, 0.0]   # J4 just clear of the forearm


class Manager(Node):
    def __init__(self):
        super().__init__("rebot_manager")
        self.hardware = self.declare_parameter("hardware", "mock").value
        self.url = self.declare_parameter("driver_url", "http://host.docker.internal:7700").value
        self.confirm = self.declare_parameter("enable_confirm", "B601-DM").value
        self.cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(String, "/rebot/status", 10)
        self.switch = self.create_client(SwitchController, "/controller_manager/switch_controller",
                                         callback_group=self.cb)
        self.arm_traj = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.state = {"mode": "UNKNOWN", "message": "starting"}
        self.joints = {}
        self.create_subscription(JointState, "/joint_states", self._js, 10, callback_group=self.cb)
        self.mock_enabled = False
        self.last_resync = 0.0
        self.lock = threading.Lock()
        for name, fn in [("enable", self.enable), ("park", self.park), ("home", self.home), ("hold", self.hold),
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
        data = json.dumps(body or {}).encode() if method == "POST" else None
        req = urllib.request.Request(self.url + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return True, json.loads(r.read())
        except urllib.error.HTTPError as e:
            try:
                return False, json.loads(e.read())
            except Exception:
                return False, {"error": f"HTTP {e.code}"}
        except (urllib.error.URLError, OSError) as e:
            return False, {"error": f"rebot-driver not reachable at {self.url}: {e}"}

    # ---------------------------------------------------------------- controller resync
    def restart_controllers(self):
        if not self.switch.wait_for_service(timeout_sec=2.0):
            return False, "controller_manager not available"
        req = SwitchController.Request()
        req.deactivate_controllers = CONTROLLERS
        req.activate_controllers = CONTROLLERS
        req.strictness = SwitchController.Request.STRICT
        fut = self.switch.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            time.sleep(0.01)
        ok = fut.done() and fut.result() is not None and fut.result().ok
        self.last_resync = time.monotonic()
        return ok, "controllers restarted from the current pose" if ok else "controller restart failed"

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
        ok, msg = self.restart_controllers()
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
                self.restart_controllers()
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

    def hold(self):
        if self.hardware == "mock":
            return True, "hold (mock)"
        ok, msg = self._driver_cmd("/hold")
        if ok:
            self.restart_controllers()
        return ok, msg

    def clear(self):
        if self.hardware == "mock":
            return True, "no fault (mock)"
        ok, msg = self._driver_cmd("/clear")
        if ok:
            self.restart_controllers()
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
            if ok and st.get("mode") == "ACTIVE" and not st.get("stream_captured") and st.get("stream_error") \
                    and time.monotonic() - self.last_resync > 1.0 and not self.lock.locked():
                self.get_logger().warning(f"resyncing controllers: {st['stream_error']}")
                threading.Thread(target=self.restart_controllers, daemon=True).start()
                self.last_resync = time.monotonic()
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
