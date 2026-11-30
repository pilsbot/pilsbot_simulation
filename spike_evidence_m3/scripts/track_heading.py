"""Heading from the GNSS track: rotate the odometry path onto the /fix path (2D Procrustes, no
scale) using the fixes since the start; error against truth vs distance driven. GNSS error =
the relay's model (Gauss-Markov 2.10 m / 120 s + 0.30 m jitter), many seeds, on block0's truth."""
import sys, math, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
d = read(sys.argv[1], ['/gz/navsat', '/odom', '/gt/pose'])
nav = fix_arr(d['/gz/navsat']); od = odom_arr(d['/odom']); gt = pose_arr(d['/gt/pose'])
t = nav[:, 0]; t = t[(t > od[0, 0]) & (t < od[-1, 0])]
nav = nav[np.isin(nav[:, 0], t)]
ox = np.interp(t, od[:, 0], od[:, 1]); oy = np.interp(t, od[:, 0], od[:, 2]); oyaw = np.interp(t, od[:, 0], np.unwrap(od[:, 3]))
# antenna in odom frame (lever arm 0.30 m forward)
ax, ay = ox + 0.30 * np.cos(oyaw), oy + 0.30 * np.sin(oyaw)
gx, gy, _ = interp_pose(gt, t)
dist = np.r_[0, np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))]
true_rot = 0.0  # odom started aligned with the world in this bag
rng = np.random.default_rng(1)
S, tau, sj = 2.10, 120.0, 0.30
res = {D: [] for D in (5, 10, 15, 20, 30, 40)}
for seed in range(500):
    e = np.zeros((len(t), 2)); drift = rng.normal(0, S, 2)
    for k in range(len(t)):
        if k: a = math.exp(-(t[k] - t[k-1]) / tau); drift = a * drift + math.sqrt(1 - a * a) * S * rng.normal(size=2)
        e[k] = drift + rng.normal(0, sj, 2)
    fx, fy = nav[:, 1] + e[:, 0], nav[:, 2] + e[:, 1]
    for D in res:
        m = dist <= D
        if dist[-1] < D: continue
        P = np.column_stack([ax[m], ay[m]]); Q = np.column_stack([fx[m], fy[m]])
        P -= P.mean(0); Q -= Q.mean(0)
        H = P.T @ Q
        rot = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        res[D].append(math.degrees(wrap(rot - true_rot)))
for D, v in res.items():
    v = np.abs(np.array(v))
    print(f'after {D:2d} m: |heading error| median {np.median(v):.1f} deg, 95% {np.percentile(v,95):.1f}, max {v.max():.1f} (n={len(v)})')
