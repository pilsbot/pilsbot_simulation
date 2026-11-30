import sys, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
d = read(sys.argv[1], ['/gz/navsat', '/fix', '/gt/pose', '/gz/imu', '/imu/data'])
gt = pose_arr(d['/gt/pose']); nav = fix_arr(d['/gz/navsat']); fix = fix_arr(d['/fix'])
x, y, yaw = interp_pose(gt, nav[:, 0])
ax, ay = x + 0.30*np.cos(yaw), y + 0.30*np.sin(yaw)
ok = (nav[:,0] > gt[0,0]) & (nav[:,0] < gt[-1,0])
dn = np.hypot(nav[ok,1]-ax[ok], nav[ok,2]-ay[ok])
print(f'gz navsat vs GT antenna (local tangent ENU at origin): n={ok.sum()} mean {dn.mean():.3f} m max {dn.max():.3f} m; mean de {np.mean(nav[ok,1]-ax[ok]):+.3f} dn {np.mean(nav[ok,2]-ay[ok]):+.3f}')
e = fix[:, 1:3] - nav[:, 1:3]
r = np.hypot(e[:,0], e[:,1])
print(f'/fix - /gz/navsat: n={len(r)} mean e {e[:,0].mean():+.2f} n {e[:,1].mean():+.2f}; std e {e[:,0].std():.2f} n {e[:,1].std():.2f}; horizontal median {np.median(r):.2f} max {r.max():.2f}')
print('fix rate: dt median', np.median(np.diff(fix[:,0])), 'stamps', fix[:3,0])
gi = imu_arr(d['/gz/imu']); ri = imu_arr(d['/imu/data'])
print(f'imu: n {len(ri)} rate {1/np.median(np.diff(ri[:,0])):.1f} Hz; wz noise std {np.std(ri[:,1]-gi[:,1]):.4f} mean {np.mean(ri[:,1]-gi[:,1]):+.2e}')
gyaw = gt[:,3]; print('GT yaw start/end deg', np.degrees(gyaw[0]).round(2), np.degrees(gyaw[-1]).round(2), ' gz imu yaw start/end', np.degrees(gi[0,2]).round(2), np.degrees(gi[-1,2]).round(2))
