"""619 map speckle analysis: points-per-cell histogram + neighbour-support denoise.

Produces a 4-panel preview comparing:
  A) candidate (>=2 points per 5cm cell)
  B) >=5 points
  C) >=8 points
  D) per-point 10cm neighbour support (>=4 neighbours) then >=2 per cell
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

ZLO, ZHI = 0.05, 1.30


def project(pts, origin, res, shape):
    rows, cols = shape
    cx = np.floor((pts[:, 0] - origin[0]) / res).astype(np.int64)
    cy = np.floor((pts[:, 1] - origin[1]) / res).astype(np.int64)
    ok = (cx >= 0) & (cx < cols) & (cy >= 0) & (cy < rows)
    counts = np.zeros(shape, dtype=np.int32)
    np.add.at(counts, (cy[ok], cx[ok]), 1)
    return counts


def neighbour_support(pts, r=0.10):
    """Count neighbours within r (box) using a hashed grid; O(N)."""
    q = np.floor(pts / r).astype(np.int64)
    keys, inv, cnt = np.unique(q, axis=0, return_inverse=True, return_counts=True)
    lookup = {tuple(k): c for k, c in zip(keys, cnt)}
    total = np.zeros(len(pts), dtype=np.int32)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                off = np.array([dx, dy, dz])
                nk = keys + off
                add = np.array([lookup.get(tuple(k), 0) for k in nk], dtype=np.int32)
                total += add[inv]
    return total - 1  # exclude self


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map-dir', type=Path, required=True)
    ap.add_argument('--png', type=Path)
    ap.add_argument('--report', type=Path)
    args = ap.parse_args()

    d = np.load(args.map_dir / 'bev_occupancy.npz')
    base = np.asarray(d['occ']).astype(bool)
    origin = tuple(float(v) for v in d['origin'])
    res = float(d['res'])

    pts = np.asarray(B.read_pcd_xyz(args.map_dir / 'map.pcd'), dtype=np.float64)
    band = pts[(pts[:, 2] >= ZLO) & (pts[:, 2] <= ZHI)]
    counts = project(band, origin, res, base.shape)

    occ_cells = counts[base]
    hist = {int(t): int((counts >= t).sum()) for t in (2, 3, 5, 8, 10, 15, 20)}
    pct = {str(t): round(float((occ_cells < t).mean()), 4) for t in (2, 3, 5, 8, 10)}
    print('occupied cells by threshold:', json.dumps(hist, ensure_ascii=False))

    variants = {
        'A_candidate_count2': counts >= 2,
        'B_count5': counts >= 5,
        'C_count8': counts >= 8,
    }
    nb = neighbour_support(band, 0.10)
    keep_pts = band[nb >= 4]
    print('points: band=%d, kept after neighbour support=%d (%.1f%%)'
          % (len(band), len(keep_pts), 100.0 * len(keep_pts) / max(1, len(band))))
    variants['D_support_ge4'] = project(keep_pts, origin, res, base.shape) >= 2

    report = {'threshold_counts': hist, 'fraction_cells_below': pct,
              'points_band': int(len(band)), 'points_after_support': int(len(keep_pts))}
    base_cells = int(variants['A_candidate_count2'].sum())
    for k, v in variants.items():
        report[k] = int(v.sum())
        print('%-20s cells=%d (%.1f%% of candidate)' % (k, int(v.sum()), 100.0 * int(v.sum()) / max(1, base_cells)))

    np.savez_compressed('/tmp/619_D_support_ge4.npz', occ=variants['D_support_ge4'].astype(np.uint8),
                        origin=np.array(origin, dtype=np.float64), res=np.float64(res))
    Path(args.report).write_text(json.dumps(report, indent=2), encoding='utf-8')

    if args.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 4, figsize=(22, 6))
        for ax, (name, occ) in zip(axes, variants.items()):
            ax.imshow(occ, origin='lower', cmap='gray_r',
                      extent=[origin[0], origin[0] + occ.shape[1] * res,
                              origin[1], origin[1] + occ.shape[0] * res])
            ax.set_title('%s  (%d cells)' % (name, int(occ.sum())))
            ax.set_xlabel('X (m)')
        axes[0].set_ylabel('Y (m)')
        fig.suptitle('619 map denoise variants | offline only | no inflation')
        fig.tight_layout()
        fig.savefig(args.png, dpi=110)
        print('preview ->', args.png)


if __name__ == '__main__':
    main()
