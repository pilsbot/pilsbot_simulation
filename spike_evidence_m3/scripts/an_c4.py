"""Criterion 4: where is rtabmap's map frame? Fit world <- rtabmap_map (rotation + translation) from
/est/rtabmap_map against GT, over the whole run and per segment; compare with the first /fix."""
import sys, math, numpy as np
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import *
bag = sys.argv[1]; frame = sys.argv[2] if len(sys.argv) > 2 else 'rtabmap_map'
d = read(bag, [f'/est/{frame}', '/gt/pose', '/fix', '/odom'])
est = pose_arr(d[f'/est/{frame}']); gt = pose_arr(d['/gt/pose']); fix = fix_arr(d['/fix'])
est = est[(est[:, 0] > gt[0, 0]) & (est[:, 0] < gt[-1, 0])]
gx, gy, gyaw = interp_pose(gt, est[:, 0])
print(f'{len(est)} estimates from t={est[0,0]:.1f} to {est[-1,0]:.1f}')
def fit(P, Q):
    pc, qc = P.mean(0), Q.mean(0); H = (P - pc).T @ (Q - qc)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]); R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return th, qc - R @ pc, R
P = est[:, 1:3]; Q = np.column_stack([gx, gy])
th, tr, R = fit(P, Q)
res = Q - (P @ R.T + tr)
print(f'world <- {frame}: rotation {math.degrees(th):+.2f} deg, translation ({tr[0]:+.2f}, {tr[1]:+.2f}) m; residual rms {np.sqrt((res**2).sum(1).mean()):.2f} m')
print(f'raw: {frame} pose minus GT: mean ({(P-Q)[:,0].mean():+.2f}, {(P-Q)[:,1].mean():+.2f}), heading diff mean {np.degrees(np.mean(wrap(est[:,3]-gyaw))):+.2f} deg')
for k in range(0, len(est), max(1, len(est)//12)):
    print(f'  t {est[k,0]:7.1f}: {frame} ({est[k,1]:7.2f}, {est[k,2]:6.2f}, {math.degrees(est[k,3]):+6.1f}) GT ({gx[k]:7.2f}, {gy[k]:6.2f}, {math.degrees(gyaw[k]):+6.1f})')
print('first fixes ENU (antenna):', fix[:3, 1:3].round(2).tolist(), 'at t', fix[:3, 0].tolist())
