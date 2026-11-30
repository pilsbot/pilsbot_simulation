"""Both backends at the same place? rtabmap (rtabmap_map + fixed offset = ENU of rtabmap's GPS origin)
vs the EKF (replay on the same bag and the same recorded /fix) vs GT."""
import sys, math, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
bag, npz, lat, lon = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
ox, oy = (float(v) for v in ll_to_enu(lat, lon))
print(f'offset map -> rtabmap_map = ENU of rtabmap GPS origin: ({ox:.2f}, {oy:.2f}) m, yaw 0')
d = read(bag, ['/est/rtabmap_map', '/gt/pose'])
est = pose_arr(d['/est/rtabmap_map']); gt = pose_arr(d['/gt/pose'])
z = np.load(npz); f = z['filt']
dist_g = np.r_[0, np.cumsum(np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])))]
t = est[(est[:, 0] > gt[0, 0]) & (est[:, 0] < min(gt[-1, 0], f[-1, 0])), 0]
dist = np.interp(t, gt[:, 0], dist_g)
gx, gy, gyaw = interp_pose(gt, t)
m = np.isin(est[:, 0], t)
rx, ry, ryaw = est[m, 1] + ox, est[m, 2] + oy, est[m, 3]
ex = np.interp(t, f[:, 0], f[:, 1]); ey = np.interp(t, f[:, 0], f[:, 2]); eyaw = wrap(np.interp(t, f[:, 0], np.unwrap(f[:, 3])))
for lo, hi in [(0, 20), (20, 1e9)]:
    k = (dist >= lo) & (dist < hi)
    if not k.any(): continue
    a = np.hypot(rx[k] - gx[k], ry[k] - gy[k]); b = np.hypot(ex[k] - gx[k], ey[k] - gy[k]); c = np.hypot(rx[k] - ex[k], ry[k] - ey[k])
    ha = np.degrees(np.abs(wrap(ryaw[k] - gyaw[k]))); hb = np.degrees(np.abs(wrap(eyaw[k] - gyaw[k]))); hc = np.degrees(np.abs(wrap(ryaw[k] - eyaw[k])))
    print(f'driven {lo}-{hi if hi < 1e9 else "end"} m (n={k.sum()}): rtabmap-GT pos mean {a.mean():.2f} max {a.max():.2f} m, heading max {ha.max():.1f} deg | '
          f'EKF-GT pos mean {b.mean():.2f} max {b.max():.2f}, heading max {hb.max():.1f} | rtabmap-EKF pos mean {c.mean():.2f} max {c.max():.2f} m, heading max {hc.max():.1f} deg')
