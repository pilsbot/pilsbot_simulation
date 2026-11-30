#!/usr/bin/env python3
"""Criterion 1: drive gnss_imu_relay.py (running, use_sim_time false) with a stationary truth on
/gz/navsat at 1 Hz stamps for N s (published fast), collect /fix, report error statistics."""
import math, sys, time, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import ll_to_enu
N = int(sys.argv[1]) if len(sys.argv) > 1 else 7200
rclpy.init(); n = Node('relay_stats')
pub = n.create_publisher(NavSatFix, '/gz/navsat', 100)
got = {}
n.create_subscription(NavSatFix, '/fix', lambda m: got.__setitem__(m.header.stamp.sec, (m.latitude, m.longitude, m.position_covariance[0], m.position_covariance_type, m.header.frame_id)), 1000)
time.sleep(2.0)
for k in range(N):
    m = NavSatFix(); m.header.stamp.sec = k; m.latitude = 53.0758; m.longitude = 8.8072
    pub.publish(m)
    for _ in range(3): rclpy.spin_once(n, timeout_sec=0.0)
    time.sleep(0.003)
t0 = time.time()
while len(got) < N and time.time() - t0 < 10: rclpy.spin_once(n, timeout_sec=0.1)
ks = sorted(got); a = np.array([got[k][:2] for k in ks])
e, nn = ll_to_enu(a[:, 0], a[:, 1]); r = np.hypot(e, nn)
print(f'received {len(ks)}/{N}; covariance type {got[ks[0]][3]} var_e {got[ks[0]][2]:.3f} frame {got[ks[0]][4]}')
print(f'east mean {e.mean():+.2f} std {e.std():.2f}; north mean {nn.mean():+.2f} std {nn.std():.2f} m')
print(f'horizontal error: CEP(50%) {np.percentile(r,50):.2f} m, 68% {np.percentile(r,68):.2f}, 95% {np.percentile(r,95):.2f}, max {r.max():.2f}; rms {np.sqrt((r**2).mean()):.2f}')
def acf(x, lag):
    x = x - x.mean(); return (x[:-lag] * x[lag:]).mean() / x.var()
lags = [1, 5, 10, 30, 60, 120, 240, 480]
print('autocorrelation east/north at lag [s]: ' + ', '.join(f'{L}: {acf(e,L):.2f}/{acf(nn,L):.2f}' for L in lags))
c = np.array([acf(e, L) for L in range(1, 600)]); tau = 1 + np.argmax(c < math.exp(-1))
print(f'1/e autocorrelation time (east): {tau} s')
de = np.diff(e); dn = np.diff(nn)
print(f'fix-to-fix change std: east {de.std():.2f} north {dn.std():.2f} m (jitter)')
