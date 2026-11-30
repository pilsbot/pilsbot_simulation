#!/usr/bin/env python3
"""SPIKE pilsbot_simulation#19: drive a route by odometry, republish Gazebo ground
truth as /gt/pose (PoseStamped, stamped with the sim clock at receipt; the
bridged Pose_V carries no stamps).

usage: drive.py <route>   routes: block (citysim_block from the spawn point),
        circles (flat ground: straights and circles both ways), block_west
"""
import math
import os
import sys
import threading

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage

ROUTES = {
    # (kind, amount, speed, steering): wait [s], straight [m], turn [deg]
    'block': [('wait', 10, 0, 0), ('straight', 15.8, 1.0, 0.0), ('turn', 90, 1.0, -0.111),
              ('straight', 22.0, 1.0, 0.0), ('wait', 5, 0, 0)],
    'block_north': [('wait', 10, 0, 0), ('straight', 32.0, 1.0, 0.0), ('wait', 5, 0, 0)],
    'block_west': [('wait', 10, 0, 0), ('straight', 30.0, 1.0, 0.0), ('wait', 5, 0, 0)],
    'circles2': [('wait', 3, 0, 0), ('straight', 4, 0.4, 0.0), ('turn', 360, 0.4, -0.3),
                 ('straight', 3, 0.8, 0.0), ('turn', 360, 0.8, -0.15), ('straight', 4, 1.0, 0.0),
                 ('turn', 360, 1.0, -0.111), ('straight', 4, 1.0, 0.0),
                 ('turn', -360, 1.0, 0.111), ('straight', 8, 1.0, 0.0),
                 ('turn', -360, 0.4, 0.3), ('straight', 3, 0.4, 0.0), ('wait', 3, 0, 0)],
    'circles': [('wait', 3, 0, 0), ('straight', 10, 1.0, 0.0),
                ('turn', 360, 0.8, -0.3), ('straight', 5, 0.8, 0.0),
                ('turn', -360, 0.8, 0.3), ('straight', 5, 0.5, 0.0),
                ('turn', 360, 1.0, -0.15), ('straight', 3, 1.0, 0.0),
                ('turn', -360, 1.0, 0.15), ('straight', 5, 1.0, 0.0), ('wait', 3, 0, 0)],
}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Driver(Node):
    def __init__(self):
        super().__init__('spike_driver', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(AckermannDriveStamped, '/pilsbot_velocity_controller/cmd_vel', 10)
        self.gt_pub = self.create_publisher(PoseStamped, '/gt/pose', 50)
        self.odom = None
        self.lock = threading.Lock()
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(TFMessage, '/gt/poses', self.on_gt, 50)
        # Optional: republish <frame> -> base_footprint from tf as /est/<frame> (PoseStamped).
        self.est_frames = [f for f in os.environ.get('EST_FRAMES', '').split(',') if f]
        if self.est_frames:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.est_pubs = {f: self.create_publisher(PoseStamped, f'/est/{f}', 10) for f in self.est_frames}
            self.create_timer(0.2, self.on_est)

    def on_est(self):
        for f in self.est_frames:
            try:
                t = self.tf_buffer.lookup_transform(f, 'base_footprint', rclpy.time.Time())
            except Exception:
                continue
            p = PoseStamped()
            p.header = t.header
            p.pose.position.x = t.transform.translation.x
            p.pose.position.y = t.transform.translation.y
            p.pose.position.z = t.transform.translation.z
            p.pose.orientation = t.transform.rotation
            self.est_pubs[f].publish(p)

    def on_odom(self, m):
        with self.lock:
            self.odom = m

    def on_gt(self, m):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        for t in m.transforms:
            if t.child_frame_id == 'pilsbot':
                p = PoseStamped()
                p.header.stamp = now.to_msg()
                p.header.frame_id = 'world'
                p.pose.position.x = t.transform.translation.x
                p.pose.position.y = t.transform.translation.y
                p.pose.position.z = t.transform.translation.z
                p.pose.orientation = t.transform.rotation
                self.gt_pub.publish(p)
                return

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(steer)
        m.drive.steering_angle_velocity = 1.0
        self.pub.publish(m)


def main():
    route = ROUTES[sys.argv[1]]
    rclpy.init()
    n = Driver()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    rate = n.create_rate(20)
    while n.odom is None or n.now_s() == 0.0:
        rate.sleep()
    print('odom up at sim', round(n.now_s(), 2), flush=True)
    # The controllers come up inactive and are activated by the hardware activator.
    while True:
        n.send(0.0, 0.0)
        rate.sleep()
        if n.now_s() > 8.0:
            break
    for kind, amount, speed, steer in route:
        t0 = n.now_s()
        with n.lock:
            o0 = n.odom
        x0, y0, yaw0 = o0.pose.pose.position.x, o0.pose.pose.position.y, yaw_of(o0.pose.pose.orientation)
        travelled, turned, last_yaw = 0.0, 0.0, yaw0
        lx, ly = x0, y0
        last_send = -1.0
        while True:
            t = n.now_s()
            with n.lock:
                o = n.odom
            x, y, yaw = o.pose.pose.position.x, o.pose.pose.position.y, yaw_of(o.pose.pose.orientation)
            travelled += math.hypot(x - lx, y - ly)
            lx, ly = x, y
            turned += math.atan2(math.sin(yaw - last_yaw), math.cos(yaw - last_yaw))
            last_yaw = yaw
            if kind == 'wait' and t - t0 >= amount:
                break
            if kind == 'straight' and travelled >= amount:
                break
            if kind == 'turn' and abs(math.degrees(turned)) >= abs(amount):
                break
            if t - last_send >= 0.1:
                n.send(speed if kind != 'wait' else 0.0, steer)
                last_send = t
            rate.sleep()
        print(f'{kind} {amount} done at sim {n.now_s():.2f}: odom travelled {travelled:.2f} m, '
              f'turned {math.degrees(turned):.1f} deg', flush=True)
    for _ in range(10):
        n.send(0.0, 0.0)
        rate.sleep()
    print('route done at sim', round(n.now_s(), 2), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
