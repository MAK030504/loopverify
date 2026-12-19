"""M1 spot check: count GT revisit pairs on one sequence over a tolerance grid.

Usage: python scripts/m1_spotcheck_labels.py configs/m1/spotcheck_escalator_gt.yaml
Writes to cfg.out_dir: config.yaml (copy), counts.csv, segments.csv,
pairs_<d>m_<a>deg.csv, cross_floor_pairs.csv, summary.yaml, spotcheck.png.
"""
import csv
import hashlib
import shutil
import sys
from itertools import product
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from datasets.trajectory import load_tum  # noqa: E402
from io_utils import savetxt_lf  # noqa: E402
from labels.gt_labeller import Tolerance, pair_errors, revisit_pairs, revisit_segments  # noqa: E402


def main(cfg_path):
    cfg = yaml.safe_load(Path(cfg_path).read_text())
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")

    gt_path = ROOT / cfg["gt_path"]
    sha = hashlib.sha256(gt_path.read_bytes()).hexdigest()
    if sha != cfg["gt_sha256"]:
        raise SystemExit(f"GT file hash mismatch: {sha}")
    full = load_tum(gt_path)
    tr = full.subsample(cfg["subsample_period_s"])
    gap = cfg["min_time_gap_s"]

    rows = []
    for d, a in product(cfg["dist_tol_m"], cfg["angle_tol_deg"]):
        tol = Tolerance(d, a, gap)
        pairs = revisit_pairs(tr, tol)
        segs = revisit_segments(pairs, tr)
        poses_with_revisit = len(np.unique(pairs[:, 1])) if len(pairs) else 0
        rows.append(dict(dist_tol_m=d, angle_tol_deg=a, min_time_gap_s=gap, n_pairs=len(pairs),
                         n_later_poses_with_revisit=poses_with_revisit, n_episodes=len(segs)))
        savetxt_lf(out / f"pairs_{d:g}m_{a:g}deg.csv", pairs, fmt="%d", delimiter=",", header="i,j", comments="")
    with open(out / "counts.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    st = cfg["show_tolerance"]
    tol = Tolerance(st["dist_tol_m"], st["angle_tol_deg"], gap)
    pairs = revisit_pairs(tr, tol)
    segs = revisit_segments(pairs, tr)
    with open(out / "segments.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["t_start_s", "t_end_s", "n_pairs", "mean_z_m"])
        for a, b, n in segs:
            m = (tr.t - tr.t[0] >= a) & (tr.t - tr.t[0] <= b)
            w.writerow([round(a, 1), round(b, 1), n, round(float(tr.p[m, 2].mean()), 2)])

    # Cross-floor aliasing pairs: horizontally close, vertically apart.
    cf = cfg["cross_floor"]
    dxy = np.linalg.norm(tr.p[:, None, :2] - tr.p[None, :, :2], axis=-1)
    dz = np.abs(tr.p[:, None, 2] - tr.p[None, :, 2])
    dtm = tr.t[None, :] - tr.t[:, None]
    ci, cj = np.nonzero((dxy <= cf["xy_tol_m"]) & (dz >= cf["min_dz_m"]) & (dtm >= gap))
    savetxt_lf(out / "cross_floor_pairs.csv", np.column_stack([ci, cj]), fmt="%d", delimiter=",",
               header="i,j", comments="")

    dp, da, dt = pair_errors(tr, pairs[:, 0], pairs[:, 1]) if len(pairs) else ([], [], [])
    summary = dict(
        gt_file=cfg["gt_path"], gt_sha256=sha, n_gt_poses=len(full), n_subsampled=len(tr),
        duration_s=float(tr.t[-1] - tr.t[0]), path_length_m=float(full.path_length()[-1]),
        show_tolerance=dict(dist_tol_m=tol.dist_tol_m, angle_tol_deg=tol.angle_tol_deg, min_time_gap_s=gap),
        show_n_pairs=int(len(pairs)), show_episodes=[[round(a, 1), round(b, 1), n] for a, b, n in segs],
        show_max_dist_m=float(np.max(dp)) if len(pairs) else None,
        show_max_angle_deg=float(np.max(da)) if len(pairs) else None,
        n_cross_floor_pairs=int(len(ci)),
    )
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    make_figure(tr, pairs, ci, cj, out / "spotcheck.png", tol, cfg)
    print(yaml.safe_dump(summary, sort_keys=False))
    print(Path(out / "counts.csv").read_text())


def make_figure(tr, pairs, ci, cj, path, tol, cfg):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = tr.t - tr.t[0]
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    ax[0].plot(t, tr.p[:, 2], color="0.4", lw=1, label="GT height")
    if len(pairs):
        j = np.unique(pairs[:, 1])
        ax[0].scatter(t[j], tr.p[j, 2], s=8, color="tab:blue", zorder=3,
                      label=f"pose with a true revisit (≤{tol.dist_tol_m:g} m, ≤{tol.angle_tol_deg:g}°)")
    ax[0].set_xlabel("time [s]"); ax[0].set_ylabel("z [m]"); ax[0].legend(loc="lower right", fontsize=8)
    ax[0].set_title("Height over time")
    ax[1].plot(tr.p[:, 0], tr.p[:, 1], color="0.6", lw=1, label="GT path (top view)")
    if len(ci):
        ax[1].scatter(tr.p[ci, 0], tr.p[ci, 1], s=10, color="tab:red", zorder=3,
                      label=f"cross-floor aliasing pairs ({len(ci)})")
    if len(pairs):
        ax[1].scatter(tr.p[pairs[:, 0], 0], tr.p[pairs[:, 0], 1], s=6, color="tab:blue", zorder=4,
                      label=f"true revisit pairs ({len(pairs)})")
    ax[1].set_aspect("equal"); ax[1].set_xlabel("x [m]"); ax[1].set_ylabel("y [m]")
    ax[1].legend(loc="best", fontsize=8); ax[1].set_title("Top view")
    fig.suptitle(f"M1 spot check, {cfg['dataset']} {cfg['sequence']} (GT only, {1 / cfg['subsample_period_s']:g} Hz)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)


if __name__ == "__main__":
    main(sys.argv[1])
