"""Summarise matrix.txt: per variant x heading, errors at 10/20/30/40 m (pos m / |heading| deg), over seeds."""
import json, sys, re, collections
rows = collections.defaultdict(list)
for l in open(sys.argv[1]):
    if not l[:2] in ('A_','B_','C_','D_','E_','F_','G_'): continue
    name = l.split()[0]; d = json.loads(l[l.index('{'):])
    v, h, s = re.match(r'([A-G])_h(-?\d+)_s(\d+)', name).groups()
    rows[(v, int(h))].append(d)
lab = {'A': 'odom vx+vy+wz, IMU wz', 'B': 'odom vx+vy+wz, no IMU', 'C': 'start_heading given (C_h5: 5 deg off)', 'D': 'spec: odom vx+wz, IMU wz, q_yaw 1e-4', 'E': 'track init @20 m, IMU, q_yaw 1e-3', 'F': 'track init @20 m, no IMU, q_yaw 1e-3', 'G': 'start_heading given, q_yaw 1e-3'}
print('variant | heading error at start | n | pos err [m] / |heading err| [deg] at 10, 20, 30, 40 m (median, worst) | worst after 20 m | converged (<=3 m, <=10 deg until end) by')
for (v, h), ds in sorted(rows.items()):
    cells = []
    for m in (10, 20, 30, 40):
        p = sorted(d[f'@{m}m'][0] for d in ds); a = sorted(abs(d[f'@{m}m'][1]) for d in ds)
        cells.append(f'{p[len(p)//2]:.1f}/{a[len(a)//2]:.0f} ({p[-1]:.1f}/{a[-1]:.0f})')
    wp = max(d['max_after20'][0] for d in ds); wa = max(d['max_after20'][1] for d in ds)
    ch = sorted(d['conv_heading_m'] for d in ds); cp = sorted(d['conv_pos_m'] for d in ds)
    print(f'{v} {lab[v][:38]:38s} | {h:+4d} | {len(ds)} | ' + ' | '.join(cells) + f' | {wp:.1f} m / {wa:.0f} deg | heading {ch} m; pos {cp} m')
