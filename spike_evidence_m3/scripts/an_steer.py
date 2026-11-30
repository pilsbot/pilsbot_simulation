import sys, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
d = read(sys.argv[1], ['/joint_states', '/odom', '/gz/imu', '/pilsbot_velocity_controller/cmd_vel', '/gt/pose'])
js = d['/joint_states']; i = js[0].name.index('steering_axle_joint')
st = np.array([[stamp(m.header), m.position[i]] for m in js])
od = odom_arr(d['/odom']); gi = imu_arr(d['/gz/imu'])
cmd = np.array([[stamp(m.header), m.drive.speed, m.drive.steering_angle] for m in d['/pilsbot_velocity_controller/cmd_vel']])
gt = pose_arr(d['/gt/pose'])
step = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
for t in np.arange(cmd[0,0], cmd[-1,0], step):
    c = cmd[np.searchsorted(cmd[:,0], t)-1]
    s = np.interp(t, st[:,0], st[:,1]); o = od[np.searchsorted(od[:,0], t)-1]; w = np.interp(t, gi[:,0], gi[:,1]) if len(gi) else float("nan")
    g = interp_pose(gt, np.array([t]))
    print(f't {t:7.2f} cmd v {c[1]:.2f} steer {c[2]:+.3f} | steer joint {s:+.3f} | odom vx {o[4]:.2f} wz {o[6]:+.3f} yaw {np.degrees(o[3]):+7.1f} | gt wz {w:+.3f} yaw {np.degrees(g[2][0]):+7.1f} xy {g[0][0]:6.2f} {g[1][0]:6.2f}')
