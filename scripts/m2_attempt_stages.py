"""Tabulate where ComputeSim3 stopped for each retrieved candidate, split by GT label.

Usage: python scripts/m2_attempt_stages.py configs/m2/<experiment>.yaml
Writes out_dir/{config.yaml, attempt_candidates_labelled.csv, stage_counts.csv, summary.yaml}.
"""
import csv
import shutil
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.dump_io import gt_at  # noqa: E402
from datasets.trajectory import load_tum  # noqa: E402
from labels.gt_labeller import Tolerance, label_pairs, pair_errors  # noqa: E402


def main(cfg_path):
    cfg = yaml.safe_load(Path(cfg_path).read_text())
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    gt = load_tum(ROOT / cfg["gt_path"])
    tol = Tolerance(**cfg["tolerance"])
    with open(ROOT / cfg["attempts_csv"], newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        a = gt_at(gt, float(r["cand_t"]), cfg["gt_max_dt_s"])
        b = gt_at(gt, float(r["cur_t"]), cfg["gt_max_dt_s"])
        r["dt_s"] = f'{float(r["cur_t"]) - float(r["cand_t"]):.3f}'
        if a is None or b is None:
            r.update(gt_dist_m="", gt_angle_deg="", gt_label="")
            continue
        dp, da, _ = pair_errors(gt, np.array([a]), np.array([b]))
        r.update(gt_dist_m=f"{dp[0]:.3f}", gt_angle_deg=f"{da[0]:.2f}",
                 gt_label=int(label_pairs(gt, np.array([a]), np.array([b]), tol)[0]))
    with open(out / "attempt_candidates_labelled.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    cnt = Counter((r["stage"], r["gt_label"]) for r in rows)
    stages = sorted({r["stage"] for r in rows})
    with open(out / "stage_counts.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["stage", "gt_true", "gt_false", "gt_unmatched", "total"])
        for s in stages:
            t, fa, u = cnt[(s, 1)], cnt[(s, 0)], cnt[(s, "")]
            w.writerow([s, t, fa, u, t + fa + u])
    lab = [r for r in rows if r["gt_label"] != ""]
    bow = np.array([int(r["n_bow_matches"]) for r in rows if int(r["n_bow_matches"]) >= 0])
    inl = np.array([int(r["best_sim3_inliers"]) for r in rows if int(r["best_sim3_inliers"]) >= 0])
    summary = dict(
        n_attempt_keyframes=len({r["cur_kf_id"] for r in rows}),
        n_candidates=len(rows),
        n_gt_true=sum(r["gt_label"] == 1 for r in lab),
        n_gt_false=sum(r["gt_label"] == 0 for r in lab),
        n_gt_unmatched=len(rows) - len(lab),
        stages={s: sum(r["stage"] == s for r in rows) for s in stages},
        bow_matches=dict(n=int(bow.size), median=float(np.median(bow)) if bow.size else None,
                         max=int(bow.max()) if bow.size else None, n_ge20=int((bow >= 20).sum())),
        sim3_inliers=dict(n=int(inl.size), median=float(np.median(inl)) if inl.size else None,
                          max=int(inl.max()) if inl.size else None),
        gt_dist_m_median=float(np.median([float(r["gt_dist_m"]) for r in lab])) if lab else None,
        dt_s_median=float(np.median([float(r["dt_s"]) for r in rows])),
    )
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summary, sort_keys=False))
    print((out / "stage_counts.csv").read_text())


if __name__ == "__main__":
    main(sys.argv[1])
