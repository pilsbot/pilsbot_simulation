#!/usr/bin/env python3
"""Real-time factor from /clock against wall time, every 10 s of wall time, until SIGINT."""
import time, rclpy
from rosgraph_msgs.msg import Clock
from rclpy.node import Node
rclpy.init()
n = Node('rtf_probe')
s = {'t': None}
def cb(m):
    s['t'] = m.clock.sec + m.clock.nanosec * 1e-9
n.create_subscription(Clock, '/clock', cb, 10)
w0, c0, vals = None, None, []
try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
        if s['t'] is None:
            continue
        w = time.monotonic()
        if w0 is None:
            w0, c0 = w, s['t']
        elif w - w0 >= 10.0:
            r = (s['t'] - c0) / (w - w0)
            vals.append(r)
            print(f'rtf {r:.3f}', flush=True)
            w0, c0 = w, s['t']
except KeyboardInterrupt:
    pass
if vals:
    vals.sort()
    print(f'RTF median {vals[len(vals)//2]:.3f} min {vals[0]:.3f} max {vals[-1]:.3f} n {len(vals)}', flush=True)
