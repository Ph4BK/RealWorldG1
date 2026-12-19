"""Inspect what Go2's 619 npz occupancy actually encodes (vs the PCD)."""
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'tools'))
import build_g1_619_map as B  # noqa: E402

MAP = Path('/workspace/maps/619_scene_v1_candidate')
GO2 = Path('/workspace/nav/tools/619_map_v1_clean_5cm.npz')

g = np.load(GO2)
gocc = np.asarray(g['occ']).astype(bool)
origin = tuple(float(v) for v in g['origin'])
res = float(g['res'])
print('go2 occ cells:', int(gocc.sum()), 'of', gocc.size)
print('go2 extra keys:', [k for k in g.files if k not in ('occ', 'origin', 'res')])
for k in g.files:
    if k not in ('occ', 'origin', 'res'):
        print('  ', k, '=', g[k])

pts = np.asarray(B.read_pcd_xyz(MAP / 'map.pcd'), dtype=np.float64)
band = pts[(pts[:, 2] >= 0.05) & (pts[:, 2] <= 1.30)]
rows, cols = gocc.shape
cx = np.floor((band[:, 0] - origin[0]) / res).astype(np.int64)
cy = np.floor((band[:, 1] - origin[1]) / res).astype(np.int64)
ok = (cx >= 0) & (cx < cols) & (cy >= 0) & (cy < rows)
counts = np.zeros(gocc.shape, dtype=np.int32)
np.add.at(counts, (cy[ok], cx[ok]), 1)

occ = gocc
with_pts = occ & (counts > 0)
no_pts = occ & (counts == 0)
print('go2 occupied cells WITH pcd support :', int(with_pts.sum()), '(%.1f%%)' % (100 * with_pts.sum() / occ.sum()))
print('go2 occupied cells WITHOUT pcd support:', int(no_pts.sum()), '(%.1f%%)' % (100 * no_pts.sum() / occ.sum()))
print('free cells WITH points (contradiction) :', int((~occ & (counts >= 2)).sum()))

# where are the no-support cells?
ys, xs = np.nonzero(no_pts)
if len(ys):
    wx = origin[0] + (xs + .5) * res
    wy = origin[1] + (ys + .5) * res
    print('no-support cells bbox: x %.1f..%.1f  y %.1f..%.1f' % (wx.min(), wx.max(), wy.min(), wy.max()))
    print('sample points:', [(round(float(a), 2), round(float(b), 2)) for a, b in zip(wx[:5], wy[:5])])
