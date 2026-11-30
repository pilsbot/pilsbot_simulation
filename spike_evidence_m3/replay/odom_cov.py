#!/usr/bin/env python3
"""/odom_raw -> /odom with the twist covariance diagonal under test (vx, vy, wz); the rest as in
acker_diff_controller.yaml (1e6)."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init()
n = Node('odom_cov')
vx, vy, wz = (n.declare_parameter(k, 0.0).value for k in ('vx_var', 'vy_var', 'wz_var'))
tin = n.declare_parameter('in', '/odom_raw').value
tout = n.declare_parameter('out', '/odom').value
send_tf = n.declare_parameter('tf', False).value
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
br = TransformBroadcaster(n)
pub = n.create_publisher(Odometry, tout, 50)
def cb(m):
    c = [0.0] * 36
    for i, v in enumerate([vx, vy, 1e6, 1e6, 1e6, wz]):
        c[i * 7] = v
    m.twist.covariance = c
    pub.publish(m)
    if send_tf:
        t = TransformStamped(); t.header = m.header; t.child_frame_id = m.child_frame_id
        t.transform.translation.x = m.pose.pose.position.x; t.transform.translation.y = m.pose.pose.position.y
        t.transform.translation.z = m.pose.pose.position.z; t.transform.rotation = m.pose.pose.orientation
        br.sendTransform(t)
n.create_subscription(Odometry, tin, cb, 50)
try:
    rclpy.spin(n)
except Exception:
    pass
