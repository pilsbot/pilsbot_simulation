"""From the replay npz files: worst position / heading error after D m driven, per variant and start heading error,
over seeds. usage: an_after.py D prefix..."""
import sys, glob, re, collections, numpy as np
D = float(sys.argv[1])
def wrap(a): return np.arctan2(np.sin(a), np.cos(a))
rows = collections.defaultdict(list)
for pre in sys.argv[2:]:
    for p in sorted(glob.glob(f'/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike/res/{pre}_h*_s*.npz')):
        v, h, s = re.search(r'/([A-G])_h(-?\d+)_s(\d+)\.npz', p).groups()
        z = np.load(p); f, g = z['filt'], z['gt']; g = g[np.argsort(g[:, 0])]
        f = f[(f[:, 0] >= g[0, 0]) & (f[:, 0] <= g[-1, 0])]
        dist = np.interp(f[:, 0], g[:, 0], np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))])
        gx = np.interp(f[:, 0], g[:, 0], g[:, 1]); gy = np.interp(f[:, 0], g[:, 0], g[:, 2]); gyaw = np.interp(f[:, 0], g[:, 0], np.unwrap(g[:, 3]))
        m = dist >= D
        pe = np.hypot(f[m, 1] - gx[m], f[m, 2] - gy[m]); he = np.degrees(np.abs(wrap(f[m, 3] - gyaw[m])))
        rows[(v, int(h))].append((pe.max(), he.max(), pe.mean(), he.mean()))
print(f'after {D:.0f} m driven (to the end, ~49 m): worst position error [m] / worst |heading error| [deg] over seeds; mean over the run in brackets')
for (v, h), r in sorted(rows.items()):
    r = np.array(r)
    print(f'{v} start error {h:+4d} deg, n={len(r)}: worst {r[:,0].max():.2f} m / {r[:,1].max():.1f} deg; per seed max pos {np.round(r[:,0],1).tolist()} max hdg {np.round(r[:,1],1).tolist()}; mean {r[:,2].mean():.2f} m / {r[:,3].mean():.1f} deg')
