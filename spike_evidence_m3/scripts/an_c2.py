"""Criterion 2: /odom twist (vx, vy, wz) against ground truth, by phase class."""
import sys, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
W = 0.5  # averaging window [s]
rows = []
for bag in sys.argv[1:]:
    d = read(bag, ['/joint_states', '/odom', '/gz/imu', '/pilsbot_velocity_controller/cmd_vel', '/gt/pose'])
    js = d['/joint_states']; i = js[0].name.index('steering_axle_joint')
    st = np.array([[stamp(m.header), m.position[i]] for m in js])
    od = odom_arr(d['/odom']); gi = imu_arr(d['/gz/imu']); gt = pose_arr(d['/gt/pose'])
    cmd = np.array([[stamp(m.header), m.drive.speed, m.drive.steering_angle] for m in d['/pilsbot_velocity_controller/cmd_vel']])
    # times of command changes
    ch = cmd[np.r_[True, np.any(np.diff(cmd[:, 1:], axis=0) != 0, axis=1)], 0]
    yaw_u = np.unwrap(gt[:, 3])
    for t in np.arange(cmd[0, 0] + 1, cmd[-1, 0] - 1, W):
        a, b = t - W / 2, t + W / 2
        c = cmd[np.searchsorted(cmd[:, 0], t) - 1]
        since = t - ch[ch <= t].max()
        mo = (od[:, 0] >= a) & (od[:, 0] < b); mi = (gi[:, 0] >= a) & (gi[:, 0] < b)
        sj = st[(st[:, 0] >= a) & (st[:, 0] < b), 1]
        if mo.sum() < 5 or mi.sum() < 5 or len(sj) < 3:
            continue
        xa, ya = np.interp(a, gt[:, 0], gt[:, 1]), np.interp(a, gt[:, 0], gt[:, 2])
        xb, yb = np.interp(b, gt[:, 0], gt[:, 1]), np.interp(b, gt[:, 0], gt[:, 2])
        yaw = np.interp(t, gt[:, 0], yaw_u)
        vxw, vyw = (xb - xa) / W, (yb - ya) / W
        gvx = np.cos(yaw) * vxw + np.sin(yaw) * vyw
        gvy = -np.sin(yaw) * vxw + np.cos(yaw) * vyw
        rows.append([c[1], c[2], since, np.abs(sj - c[2]).max(), od[mo, 4].mean(), od[mo, 5].mean(),
                     od[mo, 6].mean(), gvx, gvy, gi[mi, 1].mean()])
R = np.array(rows)
names = ['cmd_v', 'cmd_steer', 'since', 'steer_err', 'ovx', 'ovy', 'owz', 'gvx', 'gvy', 'gwz']
C = {n: R[:, k] for k, n in enumerate(names)}
moving = C['cmd_v'] > 0
steady = C['since'] > 2.5
tracking = C['steer_err'] < 0.05
def stats(label, m):
    if m.sum() == 0:
        print(label, 'none'); return
    ex = C['ovx'][m] - C['gvx'][m]; ey = C['ovy'][m] - C['gvy'][m]; ew = C['owz'][m] - C['gwz'][m]
    print(f"{label:38s} n={m.sum():4d} ({m.sum()*W:5.1f} s) | vx err mean {ex.mean():+.4f} std {ex.std():.4f} rms {np.sqrt((ex**2).mean()):.4f} m/s"
          f" | vy err rms {np.sqrt((ey**2).mean()):.4f} (gt vy max {np.abs(C['gvy'][m]).max():.3f})"
          f" | wz err mean {ew.mean():+.4f} std {ew.std():.4f} rms {np.sqrt((ew**2).mean()):.4f} rad/s max {np.abs(ew).max():.3f}")
print('steady = >2.5 s after a command change; tracking = steering joint within 0.05 rad of the command')
stats('standstill', ~moving & steady)
stats('straight, steady', moving & steady & (C['cmd_steer'] == 0) & tracking)
stats('left turn (steer<0), steady', moving & steady & (C['cmd_steer'] < 0) & tracking)
stats('right turn (steer>0), steady', moving & steady & (C['cmd_steer'] > 0) & tracking)
stats('all moving, tracking (incl. transitions)', moving & tracking)
stats('steering NOT tracking (runaway events)', moving & ~tracking)
for s in sorted(set(np.round(C['cmd_steer'][moving], 3))):
    for v in sorted(set(C['cmd_v'][moving & (np.round(C['cmd_steer'], 3) == s)])):
        stats(f'  steer {s:+.3f} v {v:.1f} steady+tracking', moving & steady & tracking & (np.round(C['cmd_steer'], 3) == s) & (C['cmd_v'] == v))
