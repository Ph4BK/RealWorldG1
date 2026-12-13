"""619 map: Go2-style point-support cleaning analysis (read-only, no robot).

Reuses codex's builder for PCD loading/projection conventions, then applies the
Go2 obstacle_extract support test: a candidate cell survives only if it has
>= MIN_POINTS points inside a 0.25 m neighbourhood (3x3 cells at 5 cm is 0.15 m,
so we use a disk of 0.25 m on the point set).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'tools'))

import build_g1_619_map as B  # noqa: E402

CLUSTER_M = 0.25      # Go2: 鏀寔鍗婂緞
MIN_POINTS = 10       # Go2: 鏈€灏戠偣鏁?

def load_points(pcd_path):
    fn = getattr(B, 'read_pcd_xyz', None)
    if fn is None:
        names = [n for n in dir(B) if 'pcd' in n.lower() or 'point' in n.lower()]
        raise SystemExit('cannot find PCD loader in builder; candidates: %s' % names)
    return fn(pcd_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map-dir', type=Path, required=True)
    ap.add_argument('--out-npz', type=Path, required=True)
    ap.add_argument('--report', type=Path)
    args = ap.parse_args()

    occ_orig = np.load(args.map_dir / 'bev_occupancy.npz')
    occ = np.asarray(occ_orig['occ']).astype(bool)
    origin = tuple(float(v) for v in occ_orig['origin'])
    res = float(occ_orig['res'])

    pts = load_points(args.map_dir / 'map.pcd')
    pts = np.asarray(pts, dtype=np.float64)
    print('PCD points:', pts.shape)

    band = pts[(pts[:, 2] >= 0.05) & (pts[:, 2] <= 1.30)]
    print('points in height band:', len(band))

    rows, cols = occ.shape
    xs = origin[0] + (np.arange(cols) + 0.5) * res
    ys = origin[1] + (np.arange(rows) + 0.5) * res

    cell_x = np.floor((band[:, 0] - origin[0]) / res).astype(int)
    cell_y = np.floor((band[:, 1] - origin[1]) / res).astype(int)
    inside = (cell_x >= 0) & (cell_x < cols) & (cell_y >= 0) & (cell_y < rows)
    counts = np.zeros_like(occ, dtype=np.int32)
    np.add.at(counts, (cell_y[inside], cell_x[inside]), 1)

    base = counts >= 2
    print('cells with >=2 points:', int(base.sum()), '| package occupancy:', int(occ.sum()),
          '| identical to package:', bool(np.array_equal(base, occ)))

    # Go2-style support test: neighbourhood point count within CLUSTER_M
    r = int(np.ceil(CLUSTER_M / res))
    kernel = np.zeros((2 * r + 1, 2 * r + 1), dtype=bool)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    kernel[(xx ** 2 + yy ** 2) * res ** 2 <= CLUSTER_M ** 2] = True
    from numpy.lib.stride_tricks import sliding_window_view
    padded = np.pad(counts.astype(np.int64), r, mode='constant')
    windows = sliding_window_view(padded, (2 * r + 1, 2 * r + 1))
    support = (windows * kernel).sum(axis=(-1, -2))

    cleaned = base & (support >= MIN_POINTS)
    removed = int(base.sum() - cleaned.sum())
    print('support>=%d kept %d cells; removed %d (%.1f%%)'
          % (MIN_POINTS, int(cleaned.sum()), removed, 100.0 * removed / max(1, base.sum())))

    report = {
        'cluster_m': CLUSTER_M,
        'min_points': MIN_POINTS,
        'cells_base': int(base.sum()),
        'cells_cleaned': int(cleaned.sum()),
        'cells_removed': removed,
        'removed_fraction': round(removed / max(1, base.sum()), 4),
        'matches_package_occupancy': bool(np.array_equal(base, occ)),
    }
    np.savez_compressed(args.out_npz, occ=cleaned.astype(np.uint8),
                        origin=np.array(origin, dtype=np.float64), res=np.float64(res))
    if args.report:
        args.report.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
