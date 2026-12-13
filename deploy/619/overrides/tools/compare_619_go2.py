"""Compare 619 candidate denoise thresholds against the Go2 cleaned reference."""
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'tools'))
import build_g1_619_map as B  # noqa: E402

MAP = Path('/workspace/maps/619_scene_v1_candidate')
GO2 = Path('/workspace/nav/tools/619_map_v1_clean_5cm.npz')

d = np.load(MAP / 'bev_occupancy.npz')
occ = np.asarray(d['occ']).astype(bool)
origin = tuple(float(v) for v in d['origin'])
res = float(d['res'])

g = np.load(GO2)
gocc = np.asarray(g['occ']).astype(bool)
gorigin = tuple(float(v) for v in g['origin'])
gres = float(g['res'])
print('candidate shape', occ.shape, 'origin', origin, 'res', res)
print('go2       shape', gocc.shape, 'origin', gorigin, 'res', gres)

pts = np.asarray(B.read_pcd_xyz(MAP / 'map.pcd'), dtype=np.float64)
band = pts[(pts[:, 2] >= 0.05) & (pts[:, 2] <= 1.30)]
rows, cols = occ.shape
cx = np.floor((band[:, 0] - origin[0]) / res).astype(np.int64)
cy = np.floor((band[:, 1] - origin[1]) / res).astype(np.int64)
ok = (cx >= 0) & (cx < cols) & (cy >= 0) & (cy < rows)
counts = np.zeros(occ.shape, dtype=np.int32)
np.add.at(counts, (cy[ok], cx[ok]), 1)

# map go2 grid onto the candidate grid (same res; check offsets)
assert abs(res - gres) < 1e-9, (res, gres)
oy = int(round((gorigin[1] - origin[1]) / res))
ox = int(round((gorigin[0] - origin[0]) / res))
print('go2 grid offset in candidate frame:', ox, oy)
ref = np.zeros_like(occ)
ref[oy:oy + gocc.shape[0], ox:ox + gocc.shape[1]] = gocc

res_row = {}
for t in (2, 3, 4, 5, 6, 8, 10):
    v = counts >= t
    inter = int((v & ref).sum())
    union = int((v | ref).sum())
    res_row[t] = {
        'cells': int(v.sum()),
        'iou_vs_go2': round(inter / max(1, union), 4),
        'go2_cells_missing': int((ref & ~v).sum()),
        'extra_vs_go2': int((v & ~ref).sum()),
    }
    print(t, res_row[t])

Path('/tmp/619_denoise_vs_go2.json').write_text(json.dumps(res_row, indent=2), encoding='utf-8')
