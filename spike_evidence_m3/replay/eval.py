#!/usr/bin/env python3
"""Record /odometry/filtered, /odometry/gps, /gt/pose and map->base_footprint (tf) to an npz on exit."""
import math, signal, sys
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9
rclpy.init()
n = Node('spike_eval')
out = n.declare_parameter('out', '').value
D = {'filt': [], 'gps': [], 'gt': []}
n.create_subscription(Odometry, '/odometry/filtered', lambda m: D['filt'].append(
    [st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation),
     m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35]]), 50)
n.create_subscription(Odometry, '/odometry/gps', lambda m: D['gps'].append(
    [st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, 0, m.pose.covariance[0], 0, 0]), 50)
n.create_subscription(PoseStamped, '/gt/pose', lambda m: D['gt'].append(
    [st(m.header), m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation), 0, 0, 0]), 200)
def save():
    np.savez(out, **{k: np.array(v) for k, v in D.items()})
    print(f'eval: saved {out}: ' + ', '.join(f'{k} {len(v)}' for k, v in D.items()), flush=True)
try:
    rclpy.spin(n)
except BaseException:
    pass
finally:
    save()
