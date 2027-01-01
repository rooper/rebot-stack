"""Full reBot B601-DM stack.

    ros2 launch rebot_b601_bringup rebot.launch.py hardware:=mock     # pure simulation
    ros2 launch rebot_b601_bringup rebot.launch.py hardware:=driver   # rebot-driver on the host (real or --sim)

Starts ros2_control (250 Hz) with trajectory controllers, MoveIt move_group (OMPL + Pilz),
MoveIt Servo, the arm manager, gamepad teleop, rosbridge (9090), foxglove_bridge (8765),
the MCP agent server (8081) and optionally RViz.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_param_builder import ParameterBuilder
from moveit_configs_utils import MoveItConfigsBuilder
from rebot_b601_bringup.teleop_math import reach_beyond_tcp


TOOLS = ("gripper", "phone")
PHONE_ARGS = {"phone_box": "REBOT_PHONE_BOX", "phone_box_pose": "REBOT_PHONE_BOX_POSE", "phone_tcp": "REBOT_PHONE_TCP"}


def moveit_config(hardware, driver_host, driver_udp_port, driver_http_port, tool, tool_args):
    desc = os.path.join(get_package_share_directory("rebot_b601_description"), "urdf", "rebot_b601.urdf.xacro")
    mc = (
        MoveItConfigsBuilder("ReBot_Arm_DM", package_name="rebot_b601_moveit_config")
        .robot_description(file_path=desc, mappings={"hardware": hardware, "driver_host": driver_host,
                                                     "driver_udp_port": driver_udp_port,
                                                     "driver_http_port": driver_http_port,
                                                     "tool": tool, **tool_args})
        .robot_description_semantic(file_path="config/rebot_b601.srdf.xacro", mappings={"tool": tool})
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    if tool != "gripper":      # no gripper controller to execute on
        scm = mc.trajectory_execution["moveit_simple_controller_manager"]
        scm["controller_names"] = [c for c in scm["controller_names"] if c != "gripper_controller"]
        scm.pop("gripper_controller", None)
    return mc


def launch_setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    hardware, driver_host, tool = lc("hardware"), lc("driver_host"), lc("tool")
    if hardware not in ("mock", "driver"):
        raise RuntimeError(f"hardware must be mock or driver, got {hardware}")
    if tool not in TOOLS:
        raise RuntimeError(f"tool must be one of {TOOLS}, got {tool!r} (REBOT_TOOL)")
    tool_args = {}
    if tool == "phone":
        tool_args = {k: lc(k) for k in PHONE_ARGS}
        missing = [PHONE_ARGS[k] for k, v in tool_args.items() if not v.strip()]
        if missing:
            raise RuntimeError(f"tool phone needs its measured geometry: set {', '.join(missing)} in site.env "
                               "(see site.env.example)")
    udp, http, bind = lc("driver_udp_port"), lc("driver_http_port"), lc("bind")
    mc = moveit_config(hardware, driver_host, udp, http, tool, tool_args)
    teleop_tool = {}
    if tool == "phone":     # the holder's lowest point, pointing down, for the gamepad's table stop
        num = lambda k: [float(v) for v in tool_args[k].split()]
        teleop_tool["tip_below_tcp"] = reach_beyond_tcp(num("phone_tcp"), num("phone_box"), num("phone_box_pose"))
    mshare = get_package_share_directory("rebot_b601_moveit_config")
    controllers = os.path.join(mshare, "config", "ros2_controllers.yaml")
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[mc.robot_description], output="log"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"], output="log"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers], remappings=[("~/robot_description", "/robot_description")],
             output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "arm_controller"]
                       + (["gripper_controller"] if tool == "gripper" else [])
                       + ["--controller-manager-timeout", "60"], output="screen"),
        # respawn: move_group segfaulted (exit -11) on 2026-12-26 under rapid overlapping goals
        Node(package="moveit_ros_move_group", executable="move_group", respawn=True, respawn_delay=2.0,
             parameters=[mc.to_dict(), {"publish_robot_description_semantic": True}], output="log"),
        Node(package="moveit_servo", executable="servo_node", name="servo_node", respawn=True, respawn_delay=2.0,
             parameters=[
                 {"moveit_servo": ParameterBuilder("rebot_b601_moveit_config").yaml("config/servo.yaml").to_dict()},
                 mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                 mc.joint_limits, {"update_period": 0.01, "planning_group_name": "arm"}],
             output="log"),
        Node(package="rebot_b601_bringup", executable="manager", respawn=True, respawn_delay=1.0,
             parameters=[{"hardware": hardware, "driver_url": f"http://{driver_host}:{http}", "tool": tool}],
             output="screen"),
        Node(package="rebot_b601_bringup", executable="joy_teleop", respawn=True, respawn_delay=1.0,
             parameters=[{"table_z": float(lc("table_z")), "tool": tool, **teleop_tool}], output="screen"),
    ]
    if lc("web") == "true":
        nodes += [
            Node(package="rosbridge_server", executable="rosbridge_websocket",
                 parameters=[{"port": int(lc("rosbridge_port")), "address": bind}], output="log"),
            Node(package="foxglove_bridge", executable="foxglove_bridge",
                 parameters=[{"port": int(lc("foxglove_port")), "address": bind}], output="log"),
        ]
    if lc("mcp") == "true":
        nodes.append(TimerAction(period=3.0, actions=[
            Node(package="rebot_mcp", executable="rebot_mcp", output="screen", respawn=True, respawn_delay=2.0,
                 parameters=[{"hardware": hardware, "port": int(lc("mcp_port")), "bind": bind, "floor_z": float(lc("table_z")), "tool": tool,
                                         "audit_log": os.path.join(lc("audit_dir"), "mcp_audit.jsonl")}])]))
    if lc("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="log",
                          arguments=["-d", os.path.join(get_package_share_directory("rebot_b601_bringup"),
                                                        "config", "rebot.rviz")],
                          parameters=[mc.robot_description, mc.robot_description_semantic,
                                      mc.robot_description_kinematics, mc.planning_pipelines, mc.joint_limits]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="mock", description="mock | driver"),
        DeclareLaunchArgument("driver_host", default_value="host.docker.internal"),
        DeclareLaunchArgument("driver_udp_port", default_value="7701"),
        DeclareLaunchArgument("driver_http_port", default_value="7700"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument("foxglove_port", default_value="8765"),
        DeclareLaunchArgument("mcp_port", default_value="8081"),
        DeclareLaunchArgument("bind", default_value="0.0.0.0",
                              description="address for rosbridge, foxglove and MCP (0.0.0.0 in Docker, 127.0.0.1 native)"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("web", default_value="true"),
        DeclareLaunchArgument("mcp", default_value="true"),
        DeclareLaunchArgument("table_z", default_value=os.environ.get("REBOT_TABLE_Z", "0.0"),
                              description="table surface height in base_link (m); the planner's floor and "
                                          "the gamepad table stop use it"),
        DeclareLaunchArgument("audit_dir", default_value=os.path.expanduser("~/.ros")),
        DeclareLaunchArgument("tool", default_value=os.environ.get("REBOT_TOOL", "gripper"),
                              description="end tool on the J6 flange: gripper | phone"),
        *[DeclareLaunchArgument(k, default_value=os.environ.get(e, "")) for k, e in PHONE_ARGS.items()],
        OpaqueFunction(function=launch_setup),
    ])
