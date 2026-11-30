"""Criterion 2, per phase: odom distance and yaw change vs GT over each constant command."""
import sys, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
for bag in sys.argv[1:]:
    d = read(bag, ['/joint_states', '/odom', '/pilsbot_velocity_controller/cmd_vel', '/gt/pose'])
    js = d['/joint_states']; i = js[0].name.index('steering_axle_joint')
    st = np.array([[stamp(m.header), m.position[i]] for m in js])
    od = odom_arr(d['/odom']); gt = pose_arr(d['/gt/pose'])
    cmd = np.array([[stamp(m.header), m.drive.speed, m.drive.steering_angle] for m in d['/pilsbot_velocity_controller/cmd_vel']])
    idx = np.r_[0, np.where(np.any(np.diff(cmd[:, 1:], axis=0) != 0, axis=1))[0] + 1, len(cmd) - 1]
    print(bag.split('/')[-1])
    gy = np.unwrap(gt[:, 3]); oy = np.unwrap(od[:, 3])
    for a, b in zip(idx[:-1], idx[1:]):
        t0, t1 = cmd[a, 0] + 2.0, cmd[b, 0]  # skip the first 2 s of each command
        if t1 - t0 < 2 or cmd[a, 1] == 0:
            continue
        sj = st[(st[:, 0] >= t0) & (st[:, 0] < t1), 1]
        m = (od[:, 0] >= t0) & (od[:, 0] <= t1)
        ox, oyy = od[m, 1], od[m, 2]
        odist = np.sum(np.hypot(np.diff(ox), np.diff(oyy)))
        mg = (gt[:, 0] >= t0) & (gt[:, 0] <= t1)
        gdist = np.sum(np.hypot(np.diff(gt[mg, 1]), np.diff(gt[mg, 2])))
        odyaw = np.degrees(np.interp(t1, od[:, 0], oy) - np.interp(t0, od[:, 0], oy))
        gdyaw = np.degrees(np.interp(t1, gt[:, 0], gy) - np.interp(t0, gt[:, 0], gy))
        trk = np.abs(sj - cmd[a, 2]).max()
        print(f'  v {cmd[a,1]:.1f} steer {cmd[a,2]:+.3f} {t1-t0:5.1f} s: dist odom {odist:6.2f} gt {gdist:6.2f} ({100*(odist-gdist)/max(gdist,1e-3):+5.1f} %) | dyaw odom {odyaw:+7.1f} gt {gdyaw:+7.1f} ({odyaw-gdyaw:+6.1f} deg, {100*(odyaw-gdyaw)/max(abs(gdyaw),1e-3):+5.1f} %) | max steer err {trk:.3f}')
