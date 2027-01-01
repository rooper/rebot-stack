"""Diagnostic (run inside the container): send twists straight to Servo, report status codes and joint motion."""
import sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node("servo_probe")
codes = {}; js = {}
n.create_subscription(ServoStatus, "/servo_node/status", lambda m: codes.__setitem__(m.message, codes.get(m.message, 0) + 1), 10)
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
pub = n.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
end = time.time() + 5
while time.time() < end and len(js) < 6: rclpy.spin_once(n, timeout_sec=0.05)
assert js, "no /joint_states received"
q0 = dict(js)
end = time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 3)
while time.time() < end:
    m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = "base_link"
    ax = sys.argv[2] if len(sys.argv) > 2 else "x"                # base_link axis to jog along
    setattr(m.twist.linear, ax, 0.05); pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.01)
print("status:", codes)
print("joint deltas:", {k: round(js[k] - q0.get(k, 0), 4) for k in js})
