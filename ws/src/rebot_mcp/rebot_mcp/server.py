"""MCP server: a robot arm for AI agents (streamable HTTP, default http://127.0.0.1:8081/mcp).

Every tool goes through the safety policy (workspace box, speed cap, step limits) and MoveIt
(collision-checked planning against the robot and the planning scene). The real-time driver
underneath adds its own limits, following-error detection and hold-on-loss.
"""

import functools
import inspect
import json
import math
import os
import sys
import threading
import time

import anyio
import rclpy
from rclpy.executors import MultiThreadedExecutor

from mcp.server.mcpserver import MCPServer
from mcp.server.transport_security import TransportSecuritySettings

from . import safety
from .arm import NAMED, ArmClient, ArmError
from .safety import Policy, Refused

TOOL_TEXT = {
    "gripper": ("a parallel gripper",
                "The tool point (tool_tcp) sits between the fingertips; its +Z axis points out of the gripper.",
                "plan / move_* / gripper / pick / place"),
    "phone": ("a phone holder (no gripper)",
              "The tool point (tool_tcp) is the phone's camera; its +Z axis is the view direction.",
              "plan / move_*"),
}
INSTRUCTIONS = """\
You control a real 6-axis robot arm (Seeed reBot B601-DM) with {0}.
Frames: base_link is the robot base; +X forward, +Y left, +Z up, metres and radians.
{1}
Workflow: get_state -> enable (if mode is IDLE) -> {2} -> park when done.
Every motion is collision-checked against the robot and the planning scene; add obstacles with add_box.
Refusals explain what to change. Call stop at once if anything looks wrong. Prefer small, slow
moves (speed 0.1-0.3) near objects or people. Use motion="linear" for straight-line approaches.
"""


def build_policy(node):
    p = Policy()
    get = lambda k, d: node.declare_parameter(f"policy.{k}", d).value
    p.x = tuple(get("workspace_x", list(p.x)))
    p.y = tuple(get("workspace_y", list(p.y)))
    p.z = tuple(get("workspace_z", list(p.z)))
    p.max_speed = get("max_speed", p.max_speed)
    p.default_speed = get("default_speed", p.default_speed)
    p.allow_enable = get("allow_enable", p.allow_enable)
    return p


class Audit:
    def __init__(self, path):
        self.path = path
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.lock = threading.Lock()

    def __call__(self, tool, args, ok, result):
        rec = {"t": time.time(), "tool": tool, "args": args, "ok": ok, "result": result}
        with self.lock, open(self.path, "a") as f:
            f.write(json.dumps(rec, default=str) + "\n")


def make_server(arm: ArmClient, policy: Policy, audit: Audit, hardware: str, end_tool: str = "gripper"):
    if end_tool not in TOOL_TEXT:
        raise ValueError(f"unknown tool {end_tool!r}: one of {sorted(TOOL_TEXT)}")
    srv = MCPServer("rebot-arm", instructions=INSTRUCTIONS.format(*TOOL_TEXT[end_tool]))

    def tool(fn):
        """Run the blocking body in a worker thread; refusals and arm errors become clear results."""
        @functools.wraps(fn)
        async def wrapper(**kw):
            def body():
                try:
                    r = fn(**kw)
                    audit(fn.__name__, kw, True, r)
                    return r
                except (Refused, ArmError) as e:
                    msg = e.args[0] if e.args else str(e)
                    r = {"ok": False, "error": msg}
                    if len(e.args) > 1 and isinstance(e.args[1], dict):
                        r["detail"] = e.args[1]
                    audit(fn.__name__, kw, False, r)
                    return r
            return await anyio.to_thread.run_sync(body)
        wrapper.__signature__ = inspect.signature(fn)
        return srv.tool()(wrapper)

    # gripper tools exist only when the gripper is fitted (agents see what the arm can actually do)
    gripper_tool = tool if end_tool == "gripper" else (lambda fn: fn)

    def pose_dict():
        pos, q = arm.tcp_pose()
        r, p, y = safety.quat_to_rpy(*q)
        return {"xyz": [round(v, 4) for v in pos], "rpy": [round(r, 4), round(p, 4), round(y, 4)],
                "quat_xyzw": [round(v, 5) for v in q], "frame": "base_link"}

    def done(extra):
        out = {"ok": True, **extra}
        try:
            out["tcp"] = pose_dict()
        except ArmError:
            pass
        return out

    @tool
    def get_state() -> dict:
        """Arm status: mode (IDLE/ACTIVE/FAULT...), joint angles (rad), tool pose, gripper width, limits.
        If `problem` is present, the joint angles and pose are unknown (null) and the arm cannot be used."""
        st = dict(arm.status)
        now = time.monotonic()
        problems = []
        if now - getattr(arm, "status_t", 0.0) > 1.0:
            problems.append("no status from the arm manager (stack starting or crashed)")
        elif not st.get("comm_ok", True):
            problems.append(f"motors not replying: {st.get('comm', '')}. Is the arm's power on?")
        if now - getattr(arm, "joints_t", 0.0) > 1.0:
            problems.append("no joint states in the last second")
        out = {"mode": st.get("mode", "UNKNOWN"), "message": st.get("message", ""), "fault": st.get("fault", ""),
               "hardware": hardware,
               "joints": {k: round(v, 4) for k, v in sorted(arm.joints.items()) if k != "finger_right"},
               "tool": end_tool,
               **({"gripper_width_m": round(2 * arm.joints.get("finger_left", 0.0), 4)} if end_tool == "gripper" else {}),
               "limits": {"workspace_m": {"x": policy.x, "y": policy.y, "z": policy.z},
                          "max_speed": policy.max_speed, "gripper_max_width_m": policy.gripper_max_width},
               "named_poses": sorted(NAMED)}
        if problems:
            out["problem"] = "; ".join(problems)
            out["joints"] = None
            out.pop("gripper_width_m", None)
            return out
        try:
            out["tcp"] = pose_dict()
        except ArmError as e:
            out["tcp_error"] = str(e)
        return out

    @tool
    def enable() -> dict:
        """Turn on motor torque (the arm holds its current pose). Needed before any motion."""
        if not policy.allow_enable:
            raise Refused("agents may not enable this arm (policy.allow_enable=false); ask the operator")
        arm.operator_check()
        ok, msg = arm.manager("enable")
        if not ok:
            raise ArmError(msg)
        return {"ok": True, "message": msg}

    @tool
    def park() -> dict:
        """Move to the home pose, then turn torque off. Use when finished."""
        arm.operator_check()
        ok, msg = arm.manager("park")
        if not ok:
            raise ArmError(msg)
        return {"ok": True, "message": msg}

    @tool
    def stop() -> dict:
        """Stop any motion immediately and hold the current pose (torque stays on)."""
        ok, msg = arm.stop()
        return {"ok": ok, "message": msg}

    @tool
    def clear_fault() -> dict:
        """Clear a fault after the cause is resolved; the arm holds where it is."""
        ok, msg = arm.manager("clear")
        if not ok:
            raise ArmError(msg)
        return {"ok": True, "message": msg}

    def target_quat(roll, pitch, yaw):
        if roll is None and pitch is None and yaw is None:
            return arm.tcp_pose()[1]
        if None in (roll, pitch, yaw):
            raise Refused("give all of roll, pitch, yaw, or none to keep the current orientation")
        safety.check_finite(roll=roll, pitch=pitch, yaw=yaw)
        return safety.rpy_to_quat(roll, pitch, yaw)

    def parse_motion(motion_type):
        if motion_type not in ("free", "linear"):
            raise Refused("motion must be 'free' (collision-free path) or 'linear' (straight line)")
        return motion_type == "linear"

    @tool
    def move_to_pose(x: float, y: float, z: float, roll: float | None = None, pitch: float | None = None,
                     yaw: float | None = None, motion: str = "free", speed: float | None = None) -> dict:
        """Move the tool point to (x, y, z) metres in base_link, optionally with orientation roll/pitch/yaw
        (radians, all three or none = keep current). motion: 'free' or 'linear'. speed: 0-1 fraction."""
        safety.check_position(policy, x, y, z)
        sp = safety.clamp_speed(policy, speed)
        lin = parse_motion(motion)
        arm.ready_check()
        q = target_quat(roll, pitch, yaw)
        return done(arm.run(arm.pose_constraints((x, y, z), q), sp, linear=lin, goal_pose=((x, y, z), q)))


    @tool
    def move_relative(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, droll: float = 0.0,
                      dpitch: float = 0.0, dyaw: float = 0.0, frame: str = "base", motion: str = "linear",
                      speed: float | None = None) -> dict:
        """Move the tool point by an offset (metres / radians) in the 'base' or 'tool' frame.
        Default is a straight-line move."""
        safety.check_step(policy, dx, dy, dz, droll, dpitch, dyaw)
        sp = safety.clamp_speed(policy, speed)
        lin = parse_motion(motion)
        arm.ready_check()
        pos, q = arm.tcp_pose()
        npos, nq = safety.relative_target(pos, q, dx, dy, dz, droll, dpitch, dyaw, frame)
        safety.check_position(policy, *npos)
        return done(arm.run(arm.pose_constraints(npos, nq), sp, linear=lin, goal_pose=(npos, nq)))

    @tool
    def move_joints(joint1: float, joint2: float, joint3: float, joint4: float, joint5: float,
                    joint6: float, speed: float | None = None) -> dict:
        """Move to joint angles (radians), collision-checked."""
        j = [joint1, joint2, joint3, joint4, joint5, joint6]
        safety.check_finite(**{f"joint{i + 1}": v for i, v in enumerate(j)})
        sp = safety.clamp_speed(policy, speed)
        arm.ready_check()
        return done(arm.run(arm.joint_constraints(j), sp))

    @tool
    def go_to_named_pose(name: str, speed: float | None = None) -> dict:
        """Move to a named pose: 'home' (folded, all zeros), 'ready' (raised, gripper forward-down) or
        'hover' (gripper straight down, 12 cm above the table: the start for pick and place)."""
        if name not in NAMED:
            raise Refused(f"unknown pose {name!r}; choose from {sorted(NAMED)}")
        sp = safety.clamp_speed(policy, speed)
        arm.ready_check()
        return done(arm.run(arm.joint_constraints(NAMED[name]), sp))

    @tool
    def plan(x: float, y: float, z: float, roll: float | None = None, pitch: float | None = None,
             yaw: float | None = None, motion: str = "free") -> dict:
        """Dry run: check whether the tool point can reach a pose without moving. Returns duration and
        final joint angles, or the reason it is unreachable."""
        safety.check_position(policy, x, y, z)
        lin = parse_motion(motion)
        q = target_quat(roll, pitch, yaw)
        return {"ok": True, "reachable": True,
                **arm.run(arm.pose_constraints((x, y, z), q), policy.default_speed, linear=lin, plan_only=True,
                         goal_pose=((x, y, z), q))}

    @gripper_tool
    def gripper(width_m: float | None = None, action: str | None = None) -> dict:
        """Set the gripper. action 'open' or 'close', or width_m (jaw opening, 0 to 0.08 m).
        Reports blocked_by_object=true when the fingers stop on something (a grasp)."""
        if (width_m is None) == (action is None):
            raise Refused("give exactly one of width_m or action ('open' / 'close')")
        if action is not None:
            if action not in ("open", "close"):
                raise Refused("action must be 'open' or 'close'")
            width_m = 0.07 if action == "open" else 0.0
        safety.check_gripper(policy, width_m)
        arm.ready_check()
        return {"ok": True, **arm.gripper(width_m)}

    APPROACH = 0.08   # pick/place: approach and retreat straight down/up from this far above

    def top_down(x, y, z, yaw, speed):
        """Move above (x, y), gripper pointing straight down, then straight down to z."""
        q = safety.rpy_to_quat(0.0, math.pi, yaw)
        above = (x, y, z + APPROACH)
        arm.run(arm.pose_constraints(above, q), speed, goal_pose=(above, q))
        arm.run(arm.pose_constraints((x, y, z), q), speed * 0.5, linear=True, goal_pose=((x, y, z), q))
        return q, above

    def retreat(above, q, speed):
        arm.run(arm.pose_constraints(above, q), speed * 0.5, linear=True, goal_pose=(above, q))

    @gripper_tool
    def pick(x: float, y: float, z: float = 0.025, yaw: float = 0.0, speed: float | None = None) -> dict:
        """Pick up a small object from the table with the gripper pointing straight down: open, move
        8 cm above (x, y), descend straight down to tool-point height z, close, lift straight up.
        z: metres above the table for the tool point, which sits 15 mm back from the fingertips:
        fingertips end at z - 0.015. Default 0.025 (tips 1 cm up) suits objects 2-5 cm tall;
        minimum 0.02. yaw: gripper rotation about vertical (radians; 0 = jaws close along y).
        Fails (ok=false) if the fingers close on nothing."""
        safety.check_finite(x=x, y=y, z=z, yaw=yaw)
        safety.check_position(policy, x, y, z)
        safety.check_position(policy, x, y, z + APPROACH)
        sp = safety.clamp_speed(policy, speed)
        arm.ready_check()
        arm.gripper(0.07)
        q, above = top_down(x, y, z, yaw, sp)
        g = arm.gripper(0.0)
        retreat(above, q, sp)
        if not g["blocked_by_object"]:
            raise ArmError(f"closed on nothing at ({x:.3f}, {y:.3f}, {z:.3f}): the object is not "
                           "between the fingers. Check its position (and height for z) and try again.")
        return done({"holding": True, "width_m": g["width_m"]})

    @gripper_tool
    def place(x: float, y: float, z: float = 0.025, yaw: float = 0.0, speed: float | None = None) -> dict:
        """Put down the held object: move 8 cm above (x, y) pointing straight down, descend to tool-point
        height z (the same z it was picked at, plus the height of anything it is placed on), open,
        lift straight up."""
        safety.check_finite(x=x, y=y, z=z, yaw=yaw)
        safety.check_position(policy, x, y, z)
        safety.check_position(policy, x, y, z + APPROACH)
        sp = safety.clamp_speed(policy, speed)
        arm.ready_check()
        q, above = top_down(x, y, z, yaw, sp)
        arm.gripper(0.07)
        retreat(above, q, sp)
        return done({"holding": False})

    @tool
    def add_box(name: str, size_x: float, size_y: float, size_z: float, x: float, y: float, z: float) -> dict:
        """Add a box obstacle (metres, centre position in base_link) that every motion will avoid."""
        safety.check_finite(size_x=size_x, size_y=size_y, size_z=size_z, x=x, y=y, z=z)
        if min(size_x, size_y, size_z) <= 0:
            raise Refused("box sizes must be positive")
        arm.add_box(name, (size_x, size_y, size_z), (x, y, z))
        return {"ok": True, "objects": arm.objects()}

    @tool
    def remove_object(name: str) -> dict:
        """Remove an obstacle by name."""
        if name == "floor":
            raise Refused("the floor is a permanent safety object")
        arm.remove(name)
        return {"ok": True, "objects": arm.objects()}

    @tool
    def list_objects() -> dict:
        """List obstacles in the planning scene."""
        return {"ok": True, "objects": arm.objects()}

    return srv


def main(argv=None):
    rclpy.init(args=argv)
    arm = ArmClient()
    hardware = arm.declare_parameter("hardware", "mock").value
    port = arm.declare_parameter("port", 8081).value
    bind = arm.declare_parameter("bind", "0.0.0.0").value
    floor_z = arm.declare_parameter("floor_z", 0.0).value
    end_tool = arm.declare_parameter("tool", "gripper").value
    policy = build_policy(arm)
    audit = Audit(arm.declare_parameter("audit_log", os.path.expanduser("~/.ros/rebot_mcp_audit.jsonl")).value)
    ex = MultiThreadedExecutor(6)
    ex.add_node(arm)
    threading.Thread(target=ex.spin, daemon=True).start()

    # Default scene: the surface the arm stands on, so no plan goes below the base.
    def add_floor():
        for _ in range(60):
            try:
                arm.add_box("floor", (1.6, 1.6, 0.02), (0.0, 0.0, floor_z - 0.011))
                # the base stands on it; fingertips touch it when picking flat things (the real
                # table stops them). Without this, touching it left Servo and MoveIt both refusing
                # every move ("start state in collision").
                arm.allow_contact("floor", ["base_link", "link1"] + (
                    ["finger_left_link", "finger_right_link", "soft_tip_left", "soft_tip_right"]
                    if end_tool == "gripper" else []))
                arm.get_logger().info("added floor to the planning scene")
                return
            except ArmError:
                time.sleep(1.0)
        arm.get_logger().error("could not add the floor to the planning scene")
    threading.Thread(target=add_floor, daemon=True).start()

    srv = make_server(arm, policy, audit, hardware, end_tool)
    sec = TransportSecuritySettings(allowed_hosts=[f"127.0.0.1:{port}", f"localhost:{port}", "127.0.0.1", "localhost"],
                                    allowed_origins=[f"http://127.0.0.1:{port}", f"http://localhost:{port}"])
    arm.get_logger().info(f"MCP server on http://127.0.0.1:{port}/mcp ({hardware})")
    try:
        anyio.run(lambda: srv.run_streamable_http_async(host=bind, port=port, transport_security=sec))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
