#!/usr/bin/env python3
"""Score replay npz files: heading/position error of /odometry/filtered vs GT against distance driven."""
import sys, json, numpy as np
MARKS = [0, 5, 10, 15, 20, 25, 30, 40]
def wrap(a): return np.arctan2(np.sin(a), np.cos(a))
def score(path, pos_tol=3.0, yaw_tol=10.0):
    z = np.load(path)
    f, g = z['filt'], z['gt']
    g = g[np.argsort(g[:, 0])]
    t_first_gps = z['gps'][0, 0] if len(z['gps']) else g[0, 0]
    f = f[(f[:, 0] >= max(g[0, 0], t_first_gps + 0.5)) & (f[:, 0] <= g[-1, 0])]
    gx = np.interp(f[:, 0], g[:, 0], g[:, 1]); gy = np.interp(f[:, 0], g[:, 0], g[:, 2])
    gyaw = wrap(np.interp(f[:, 0], g[:, 0], np.unwrap(g[:, 3])))
    dist_g = np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))]
    dist = np.interp(f[:, 0], g[:, 0], dist_g)
    pe = np.hypot(f[:, 1] - gx, f[:, 2] - gy)
    he = np.degrees(wrap(f[:, 3] - gyaw))
    res = {'file': path.split('/')[-1]}
    for d in MARKS:
        i = np.searchsorted(dist, d)
        if i < len(dist):
            res[f'@{d}m'] = (round(float(pe[i]), 2), round(float(he[i]), 1))
    res['final'] = (round(float(pe[-1]), 2), round(float(he[-1]), 1), round(float(dist[-1]), 1))
    # distance after which errors stay within tolerance until the end
    bad_h = np.where(np.abs(he) > yaw_tol)[0]; bad_p = np.where(pe > pos_tol)[0]
    res['conv_heading_m'] = round(float(dist[bad_h[-1] + 1]) if len(bad_h) and bad_h[-1] + 1 < len(dist) else (0.0 if not len(bad_h) else float('inf')), 1)
    res['conv_pos_m'] = round(float(dist[bad_p[-1] + 1]) if len(bad_p) and bad_p[-1] + 1 < len(dist) else (0.0 if not len(bad_p) else float('inf')), 1)
    m20 = dist >= 20
    res['max_after20'] = (round(float(pe[m20].max()), 2), round(float(np.abs(he[m20]).max()), 1)) if m20.any() else None
    gp = z['gps']
    if len(gp):
        gpx = np.interp(gp[:, 0], g[:, 0], g[:, 1]); gpy = np.interp(gp[:, 0], g[:, 0], g[:, 2])
        res['gps_err_mean'] = round(float(np.hypot(gp[:, 1] - gpx, gp[:, 2] - gpy).mean()), 2)
    return res
if __name__ == '__main__':
    for p in sys.argv[1:]:
        print(json.dumps(score(p)))
