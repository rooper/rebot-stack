"""Passive recorder (runs in the ROS container): every stage of the gamepad pipeline, with receive times.
    python3 ros_rec.py OUT.jsonl SECONDS"""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Joy, JointState
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory
from control_msgs.msg import JointTrajectoryControllerState

out, secs = open(sys.argv[1], "w"), float(sys.argv[2])
rclpy.init()
n = Node("trace_rec")
def w(kind, **d):
    d["k"], d["t"] = kind, time.time()
    out.write(json.dumps(d) + "\n")
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
q = QoSProfile(depth=50)
n.create_subscription(Joy, "/joy", lambda m: w("joy", a=list(m.axes), b=list(m.buttons)), q)
n.create_subscription(TwistStamped, "/servo_node/delta_twist_cmds", lambda m: w(
    "twist", s=st(m.header), l=[m.twist.linear.x, m.twist.linear.y, m.twist.linear.z],
    r=[m.twist.angular.x, m.twist.angular.y, m.twist.angular.z]), q)
n.create_subscription(JointTrajectory, "/arm_controller/joint_trajectory", lambda m: w(
    "traj", s=st(m.header), p=[list(pt.positions) for pt in m.points], v=[list(pt.velocities) for pt in m.points],
    tf=[pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in m.points]), q)
n.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", lambda m: w(
    "ref", s=st(m.header), p=list(m.reference.positions), v=list(m.reference.velocities),
    fb=list(m.feedback.positions)), q)
n.create_subscription(JointState, "/joint_states", lambda m: w("js", s=st(m.header), names=list(m.name), p=list(m.position)), q)
t0 = time.time()
while time.time() - t0 < secs:
    rclpy.spin_once(n, timeout_sec=0.05)
out.close()
