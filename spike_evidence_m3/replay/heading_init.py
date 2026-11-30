#!/usr/bin/env python3
"""SPIKE: heading from the GNSS track. Collect /fix (antenna, ENU at the datum) and the odometry
pose (odom frame) at each fix; once odometry has driven `distance` metres, rotate the odometry
path onto the fix path (2D Procrustes, no scale), and reset the EKF once via /set_pose with that
heading and the fitted position. Works with turns in the path; independent of the start heading."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

A, E2 = 6378137.0, 6.69437999014e-3


class HeadingInit(Node):
    def __init__(self):
        super().__init__('heading_init')
        self.distance = self.declare_parameter('distance', 20.0).value
        self.lat0, self.lon0 = self.declare_parameter('datum', [53.0758, 8.8072]).value
        self.lever = self.declare_parameter('antenna_x', 0.30).value  # gps in base_footprint, x
        self.yaw_var = self.declare_parameter('yaw_variance', math.radians(5.0) ** 2).value
        phi = math.radians(self.lat0)
        s = 1 - E2 * math.sin(phi) ** 2
        self.m_n = math.radians(1) * A * (1 - E2) / s ** 1.5
        self.m_e = math.radians(1) * A / math.sqrt(s) * math.cos(phi)
        self.odom = None
        self.pairs = []
        self.travelled = 0.0
        self.last_xy = None
        self.done = False
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(NavSatFix, '/fix', self.on_fix, 10)

    @staticmethod
    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_odom(self, m):
        p = m.pose.pose.position
        if self.last_xy is not None:
            self.travelled += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        self.odom = m

    def on_fix(self, f):
        if self.done or self.odom is None:
            return
        o = self.odom.pose.pose
        yaw = self.yaw_of(o.orientation)
        ax = o.position.x + self.lever * math.cos(yaw)
        ay = o.position.y + self.lever * math.sin(yaw)
        e = (f.longitude - self.lon0) * self.m_e
        n = (f.latitude - self.lat0) * self.m_n
        self.pairs.append((ax, ay, e, n))
        if self.travelled < self.distance or len(self.pairs) < 5:
            return
        P = np.array([p[:2] for p in self.pairs])
        Q = np.array([p[2:] for p in self.pairs])
        pc, qc = P.mean(0), Q.mean(0)
        H = (P - pc).T @ (Q - qc)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        heading = yaw + th
        ant = R @ (np.array([ax, ay]) - pc) + qc
        bx = ant[0] - self.lever * math.cos(heading)
        by = ant[1] - self.lever * math.sin(heading)
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = f.header.stamp
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(bx), float(by)
        msg.pose.pose.orientation.z = math.sin(heading / 2)
        msg.pose.pose.orientation.w = math.cos(heading / 2)
        c = [0.0] * 36
        c[0] = c[7] = 4.0
        c[14] = c[21] = c[28] = 1e-6
        c[35] = self.yaw_var
        msg.pose.covariance = c
        self.pub.publish(msg)
        self.done = True
        self.get_logger().info(
            f'heading from {len(self.pairs)} fixes over {self.travelled:.1f} m: {math.degrees(heading):.1f} deg '
            f'(odom->map rotation {math.degrees(th):.1f} deg), position ({bx:.2f}, {by:.2f})')


def main():
    rclpy.init()
    n = HeadingInit()
    try:
        rclpy.spin(n)
    except BaseException:
        pass


if __name__ == '__main__':
    main()
