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


def moveit_config(hardware, driver_host):
    desc = os.path.join(get_package_share_directory("rebot_b601_description"), "urdf", "rebot_b601.urdf.xacro")
    return (
        MoveItConfigsBuilder("ReBot_Arm_DM", package_name="rebot_b601_moveit_config")
        .robot_description(file_path=desc, mappings={"hardware": hardware, "driver_host": driver_host})
        .robot_description_semantic(file_path="config/rebot_b601.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )


def launch_setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    hardware, driver_host = lc("hardware"), lc("driver_host")
    if hardware not in ("mock", "driver"):
        raise RuntimeError(f"hardware must be mock or driver, got {hardware}")
    mc = moveit_config(hardware, driver_host)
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
             arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller",
                        "--controller-manager-timeout", "60"], output="screen"),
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
             parameters=[{"hardware": hardware, "driver_url": f"http://{driver_host}:7700"}], output="screen"),
        Node(package="rebot_b601_bringup", executable="joy_teleop", respawn=True, respawn_delay=1.0,
             parameters=[{"table_z": float(lc("table_z"))}], output="screen"),
    ]
    if lc("web") == "true":
        nodes += [
            Node(package="rosbridge_server", executable="rosbridge_websocket",
                 parameters=[{"port": 9090, "address": "0.0.0.0"}], output="log"),
            Node(package="foxglove_bridge", executable="foxglove_bridge",
                 parameters=[{"port": 8765, "address": "0.0.0.0"}], output="log"),
        ]
    if lc("mcp") == "true":
        nodes.append(TimerAction(period=3.0, actions=[
            Node(package="rebot_mcp", executable="rebot_mcp", output="screen", respawn=True, respawn_delay=2.0,
                 parameters=[{"hardware": hardware, "port": 8081, "floor_z": float(lc("table_z")),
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
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("web", default_value="true"),
        DeclareLaunchArgument("mcp", default_value="true"),
        DeclareLaunchArgument("table_z", default_value=os.environ.get("REBOT_TABLE_Z", "0.0"),
                              description="table surface height in base_link (m); the planner's floor and "
                                          "the gamepad table stop use it"),
        DeclareLaunchArgument("audit_dir", default_value=os.path.expanduser("~/.ros")),
        OpaqueFunction(function=launch_setup),
    ])
