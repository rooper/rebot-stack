"""ROS 2 client for the arm: MoveIt move_group actions, gripper controller, planning scene, arm manager.

Synchronous methods, safe to call from worker threads. One motion at a time; stop() preempts.
"""

import json
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AllowedCollisionEntry, BoundingVolume, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PlanningSceneComponents, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
NAMED = {
    "home": [0.0, 0.0, 0.0, -0.05, 0.0, 0.0],
    "ready": [0.0, -1.0, -1.2, 0.6, 0.0, 0.0],
    "hover": [0.0, -1.521, -1.152, 1.202, 0.0, 0.0],   # gripper straight down, 12 cm over the table
}
ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}


class ArmError(Exception):
    pass


def _wait(fut, timeout):
    t0 = time.monotonic()
    while not fut.done():
        if time.monotonic() - t0 > timeout:
            return False
        time.sleep(0.005)
    return True


class ArmClient(Node):
    def __init__(self, base="base_link", tcp="tool_tcp"):
        super().__init__("rebot_mcp")
        self.base, self.tcp = base, tcp
        cb = ReentrantCallbackGroup()
        self.move = ActionClient(self, MoveGroup, "/move_action", callback_group=cb)
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory",
                                 callback_group=cb)
        self.apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=cb)
        self.get_scene = self.create_client(GetPlanningScene, "/get_planning_scene", callback_group=cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=cb)
        self.rebot = {n: self.create_client(Trigger, f"/rebot/{n}", callback_group=cb)
                      for n in ("enable", "park", "home", "hold", "clear", "disable")}
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=False)
        self.joints = {}
        self.joints_t = 0.0
        self.status = {}
        self.joint_vel = {}
        self.create_subscription(JointState, "/joint_states", self._js, 10, callback_group=cb)
        self.create_subscription(String, "/rebot/status", self._st, 10, callback_group=cb)
        self.motion_lock = threading.Lock()
        self.active_goal = None
        self.stop_requested = False
        self.stop_reason = ""
        # human override: the gamepad dead-man (LB), Start or Back means the operator has the arm
        self.operator_t = 0.0
        self.create_subscription(Joy, "/joy", self._joy, 10, callback_group=cb)

    # ------------------------------------------------------------------ state
    def _js(self, m):
        for n, p in zip(m.name, m.position):
            self.joints[n] = p
        for n, v in zip(m.name, m.velocity):
            self.joint_vel[n] = v
        self.joints_t = time.monotonic()

    def _st(self, m):
        try:
            self.status = json.loads(m.data)
            self.status_t = time.monotonic()
        except ValueError:
            pass

    def tcp_pose(self):
        try:
            t = self.tf.lookup_transform(self.base, self.tcp, rclpy.time.Time(), timeout=Duration(seconds=1.0))
        except Exception as e:
            raise ArmError(f"TCP pose unavailable ({e})")
        tr, q = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)

    OPERATOR_HOLDOFF_S = 3.0

    def _joy(self, m):
        b = list(m.buttons)
        if any(b[i] for i in (4, 6, 7) if i < len(b)):       # LB, Back, Start
            self.operator_t = time.monotonic()
            g = self.active_goal
            if g is not None and not self.stop_requested:
                self.stop_reason = "the operator took control with the gamepad"
                self.stop_requested = True
                g.cancel_goal_async()

    def operator_check(self):
        idle = time.monotonic() - self.operator_t
        if idle < self.OPERATOR_HOLDOFF_S:
            raise ArmError("the operator is using the gamepad; agent commands are refused until it has been "
                           f"released for {self.OPERATOR_HOLDOFF_S:.0f} s. Wait, or ask the operator.")

    def ready_check(self):
        self.operator_check()
        st = self.status
        if not st:
            raise ArmError("no status from the arm manager yet; is the stack running?")
        if st.get("mode") != "ACTIVE":
            hint = " Call enable first." if st.get("mode") == "IDLE" else ""
            if st.get("mode") == "FAULT":
                hint = " Inspect the fault; call clear_fault once it is safe."
            raise ArmError(f"arm not ready: mode {st.get('mode')}: {st.get('message', '')}.{hint}")
        if time.monotonic() - self.joints_t > 1.0:
            raise ArmError("no joint states in the last second")

    # ------------------------------------------------------------------ manager
    def manager(self, name, timeout=90.0):
        c = self.rebot[name]
        if not c.wait_for_service(timeout_sec=2.0):
            raise ArmError(f"/rebot/{name} not available")
        fut = c.call_async(Trigger.Request())
        if not _wait(fut, timeout):
            raise ArmError(f"/rebot/{name} timed out")
        r = fut.result()
        # /rebot/status is a 10 Hz snapshot: wait for one taken after the command finished, so the
        # next get_state shows its result (e.g. IDLE after park), not the last tick before it.
        t_done = time.monotonic()
        while getattr(self, "status_t", 0.0) <= t_done and time.monotonic() - t_done < 0.5:
            time.sleep(0.01)
        return bool(r.success), r.message

    # ------------------------------------------------------------------ planning / motion
    def _request(self, constraints, speed, pipeline, planner, plan_only):
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = "arm"
        r.num_planning_attempts = 3
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = speed
        r.max_acceleration_scaling_factor = speed
        r.pipeline_id = pipeline
        r.planner_id = planner
        r.start_state.is_diff = True
        r.goal_constraints = [constraints]
        g.planning_options.plan_only = plan_only
        g.planning_options.planning_scene_diff.is_diff = True
        g.planning_options.planning_scene_diff.robot_state.is_diff = True
        return g

    def pose_constraints(self, pos, quat, pos_tol=0.001, rot_tol=0.01):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = self.base
        pc.link_name = self.tcp
        bv = BoundingVolume()
        bv.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])]
        p = Pose()
        p.position.x, p.position.y, p.position.z = pos
        p.orientation.w = 1.0
        bv.primitive_poses = [p]
        pc.constraint_region = bv
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = self.base
        oc.link_name = self.tcp
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = quat
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = rot_tol
        oc.weight = 1.0
        c.position_constraints = [pc]
        c.orientation_constraints = [oc]
        return c

    def ik_ok(self, pos, quat, avoid_collisions):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = "arm"
        r.ik_link_name = self.tcp
        r.avoid_collisions = avoid_collisions
        r.robot_state.is_diff = True
        r.pose_stamped.header.frame_id = self.base
        r.pose_stamped.pose.position.x, r.pose_stamped.pose.position.y, r.pose_stamped.pose.position.z = pos
        o = r.pose_stamped.pose.orientation
        o.x, o.y, o.z, o.w = quat
        r.timeout.nanosec = 200_000_000
        if not self.ik.wait_for_service(timeout_sec=2.0):
            return None
        fut = self.ik.call_async(req)
        if not _wait(fut, 3.0):
            return None
        return fut.result().error_code.val == MoveItErrorCodes.SUCCESS

    def diagnose(self, pos, quat, linear):
        """Explain a failed pose plan in terms an agent can act on."""
        free = self.ik_ok(pos, quat, True)
        if free is None:
            return "planning failed (IK service unavailable for diagnosis)"
        if free:
            if linear:
                return ("the goal is reachable, but not by a straight line (path crosses a joint limit, "
                        "singularity or obstacle); try motion='free'")
            return "the goal is reachable, but no collision-free path was found; move obstacles or try a waypoint"
        if self.ik_ok(pos, quat, False):
            return ("the goal pose is in collision (with an obstacle, the floor or the arm itself); "
                    "choose another position or orientation")
        return "the goal pose is out of the arm's reach for that orientation; try another orientation or position"

    def joint_constraints(self, positions):
        c = Constraints()
        for n, v in zip(ARM_JOINTS, positions):
            c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=0.001,
                                                       tolerance_below=0.001, weight=1.0))
        return c

    def run(self, constraints, speed, linear=False, plan_only=False, timeout=60.0, goal_pose=None):
        """Plan (and execute) with move_group. Returns a result dict; raises ArmError on failure.

        A path that fails MoveIt's final collision validation (it grazed something between samples)
        is re-planned up to twice; any other failure is reported at once.
        """
        for attempt in range(3):
            try:
                out = self._run_once(constraints, speed, linear, plan_only, timeout, goal_pose)
                if attempt:
                    out["replans"] = attempt
                return out
            except ArmError as e:
                if getattr(e, "code", None) != MoveItErrorCodes.INVALID_MOTION_PLAN or attempt == 2 \
                        or self.stop_requested:
                    raise

    def _run_once(self, constraints, speed, linear, plan_only, timeout, goal_pose):
        pipeline, planner = ("pilz_industrial_motion_planner", "LIN") if linear else ("ompl", "")
        if not self.move.wait_for_server(timeout_sec=3.0):
            raise ArmError("move_group not available")
        if not self.motion_lock.acquire(blocking=False):
            raise ArmError("another motion is in progress; call stop first or wait")
        try:
            self.stop_requested = False
            self.stop_reason = ""
            g = self._request(constraints, speed, pipeline, planner, plan_only)
            t0 = time.monotonic()
            send = self.move.send_goal_async(g)
            if not _wait(send, 5.0) or not send.result().accepted:
                raise ArmError("move_group rejected the goal")
            self.active_goal = send.result()
            res_f = self.active_goal.get_result_async()
            if not _wait(res_f, timeout):
                self.active_goal.cancel_goal_async()
                raise ArmError("motion timed out and was cancelled")
            res = res_f.result().result
            code = res.error_code.val
            traj = res.planned_trajectory.joint_trajectory
            out = {"planning_time_s": round(res.planning_time, 3), "pipeline": pipeline,
                   "trajectory_points": len(traj.points),
                   "duration_s": round(traj.points[-1].time_from_start.sec
                                       + traj.points[-1].time_from_start.nanosec * 1e-9, 2) if traj.points else 0.0,
                   "wall_time_s": round(time.monotonic() - t0, 2)}
            if traj.points:
                out["final_joints"] = dict(zip(traj.joint_names, [round(x, 4) for x in traj.points[-1].positions]))
            if code != MoveItErrorCodes.SUCCESS:
                why = ERR.get(code, str(code))
                if self.stop_requested:
                    why = self.stop_reason or "stopped by request"
                elif code == MoveItErrorCodes.INVALID_MOTION_PLAN:
                    why = "every planned path grazed an obstacle or the arm (rejected by collision validation)"
                elif code in (MoveItErrorCodes.START_STATE_IN_COLLISION, MoveItErrorCodes.START_STATE_INVALID):
                    why = (f"{why}: the arm's current pose is in collision or outside its limits in the model; "
                           "remove the obstacle touching it or move it clear with move_joints")
                elif code == MoveItErrorCodes.CONTROL_FAILED:
                    st = self.status
                    why = f"execution aborted by the controller (arm: {st.get('mode')}: {st.get('message', '')})"
                elif goal_pose is not None and code in (MoveItErrorCodes.FAILURE, MoveItErrorCodes.PLANNING_FAILED,
                                                        MoveItErrorCodes.NO_IK_SOLUTION,
                                                        MoveItErrorCodes.GOAL_IN_COLLISION):
                    why = self.diagnose(*goal_pose, linear)
                err = ArmError(f"{'planning' if plan_only else 'motion'} failed: {why}", out)
                err.code = code
                raise err
            return out
        finally:
            self.active_goal = None
            self.motion_lock.release()

    def stop(self):
        self.stop_requested = True
        g = self.active_goal
        if g is not None:
            _wait(g.cancel_goal_async(), 2.0)
        return self.manager("hold")

    # ------------------------------------------------------------------ gripper
    def gripper(self, width, speed=0.04, timeout=10.0):
        travel = width / 2.0
        if not self.grip.wait_for_server(timeout_sec=3.0):
            raise ArmError("gripper controller not available")
        cur = self.joints.get("finger_left", 0.0)
        t = max(0.3, abs(travel - cur) / speed + 0.2)
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ["finger_left"]
        pt = JointTrajectoryPoint(positions=[travel])
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int((t % 1) * 1e9)
        g.trajectory.points = [pt]
        send = self.grip.send_goal_async(g)
        if not _wait(send, 5.0) or not send.result().accepted:
            raise ArmError("gripper goal rejected")
        _wait(send.result().get_result_async(), timeout)
        # the controller accepts any end position (a blocked finger is a grasp): wait until the finger
        # reaches the target or stops moving before reporting
        t_end, still_since = time.monotonic() + 2.0, None
        while time.monotonic() < t_end:
            meas = self.joints.get("finger_left", 0.0)
            if abs(meas - travel) < 0.0005:
                break
            if abs(self.joint_vel.get("finger_left", 0.0)) < 0.001:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 0.2:
                    break
            else:
                still_since = None
            time.sleep(0.02)
        meas = self.joints.get("finger_left", 0.0)
        blocked = travel < meas - 0.002
        return {"requested_width_m": round(width, 4), "width_m": round(2 * meas, 4),
                "blocked_by_object": blocked}

    # ------------------------------------------------------------------ scene
    def apply(self, objects):
        if not self.apply_scene.wait_for_service(timeout_sec=3.0):
            raise ArmError("planning scene service not available")
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = objects
        ps.robot_state.is_diff = True
        fut = self.apply_scene.call_async(ApplyPlanningScene.Request(scene=ps))
        if not _wait(fut, 5.0) or not fut.result().success:
            raise ArmError("planning scene update failed")

    def add_box(self, name, size, position, frame=None):
        o = CollisionObject()
        o.id = name
        o.header.frame_id = frame or self.base
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, position)
        p.orientation.w = 1.0
        o.primitive_poses = [p]
        o.operation = CollisionObject.ADD
        self.apply([o])

    def allow_contact(self, obj, links):
        """Let `obj` touch `links` (e.g. the surface the base stands on). Rewrites the full ACM."""
        if not self.get_scene.wait_for_service(timeout_sec=3.0):
            raise ArmError("planning scene service not available")
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        fut = self.get_scene.call_async(req)
        if not _wait(fut, 5.0):
            raise ArmError("planning scene query timed out")
        acm = fut.result().scene.allowed_collision_matrix
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]
        if obj not in names:
            names.append(obj)
            for r in rows:
                r.append(False)
            rows.append([False] * len(names))
        oi = names.index(obj)
        for link in links:
            if link in names:
                li = names.index(link)
                rows[oi][li] = rows[li][oi] = True
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
        ps = PlanningScene(is_diff=True)
        ps.allowed_collision_matrix = acm
        ps.robot_state.is_diff = True
        f2 = self.apply_scene.call_async(ApplyPlanningScene.Request(scene=ps))
        if not _wait(f2, 5.0) or not f2.result().success:
            raise ArmError("could not update the allowed collision matrix")

    def remove(self, name):
        o = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        o.header.frame_id = self.base
        self.apply([o])

    def objects(self):
        if not self.get_scene.wait_for_service(timeout_sec=3.0):
            raise ArmError("planning scene service not available")
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        fut = self.get_scene.call_async(req)
        if not _wait(fut, 5.0):
            raise ArmError("planning scene query timed out")
        out = []
        for o in fut.result().scene.world.collision_objects:
            d = {"name": o.id, "frame": o.header.frame_id}
            if o.primitives:
                d["size"] = list(o.primitives[0].dimensions)
                pp = o.primitive_poses[0].position if o.primitive_poses else o.pose.position
                d["position"] = [round(pp.x + o.pose.position.x, 4), round(pp.y + o.pose.position.y, 4),
                                 round(pp.z + o.pose.position.z, 4)]
            out.append(d)
        return out
