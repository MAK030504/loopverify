"""M3 / E1: offline AP and MR of the baseline V0 (ROVER with fixed tau) from the saved M2 tables.

Usage: python scripts/m3_e1_baseline.py configs/m3/e1_v0.yaml

Candidate sets per dataset (LOG M3.2):
  verified         passed ORB-SLAM2's own geometric check (>= 40 matches), candidates_table.csv
  retrieval_posed  retrieval stage with a usable PnP pose (>= min_inliers): the verifier's input
  retrieval_all    every retrieval-stage candidate; those without a pose cannot be verified and
                   are rejected at every threshold
Scorers:
  rover            confidence = -score; PGO not converged or no pose -> rejected (-inf)
  gv_inliers       reference: number of geometric inliers (PnP inliers, or ORB-SLAM2's total
                   matches for 'verified'), like the GV rows of ROVER's Table I
Labels:
  place            GT distance <= d, relative angle <= a, time gap >= min_time_gap_s
                   (a candidate seconds after its match, same pass, counts as false)
  place_revisit    as place, but candidates with GT time gap < min_time_gap_s are left out:
                   they are neither a revisit nor a false loop (LOG M3.2)
  constraint       |measured - GT relative pose| <= (err_t_m, err_r_deg); posed candidates only,
                   only where the GT-to-camera transform is known (Warehouse)
Outputs (out_dir): metrics.csv (all combinations), pr_curves.csv (primary tolerance),
summary.yaml, config.yaml. Figures: scripts/m3_plot_e1.py.
"""
from __future__ import annotations

import csv
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eval.metrics import (at_threshold, average_precision, max_recall_at_full_precision,  # noqa: E402
                          precision_recall_curve)

INF = float("inf")


def _f(v):
    return float(v) if v not in ("", None, "nan") else np.nan


def load_set(path: Path, kind: str, min_inliers: int) -> dict[str, dict]:
    """Return {set_name: columns} for one table."""
    rows = list(csv.DictReader(open(path, newline="")))
    if kind == "verified":
        sets = {"verified": rows}
        gv_col = "n_total_matches"
    else:
        posed = [r for r in rows if r["pose_ok"] == "1" and int(r["n_pnp_inliers"]) >= min_inliers]
        sets = {"retrieval_posed": posed, "retrieval_all": rows}
        gv_col = "n_pnp_inliers"
    out = {}
    for name, rs in sets.items():
        score = np.array([_f(r["rover_score"]) for r in rs])
        conv = np.array([r["rover_converged"] == "1" for r in rs])
        rover = np.where(conv & np.isfinite(score), -score, -INF)
        out[name] = dict(
            rover=rover,
            gv_inliers=np.array([float(r[gv_col]) for r in rs]),
            gt_matched=np.array([r["gt_matched"] == "1" for r in rs]),
            gt_dist=np.array([_f(r["gt_dist_m"]) for r in rs]),
            gt_angle=np.array([_f(r["gt_angle_deg"]) for r in rs]),
            gt_dt=np.array([_f(r["gt_dt_s"]) for r in rs]),
            rel_t=np.array([_f(r.get("gt_rel_err_t_m", "")) for r in rs]),
            rel_r=np.array([_f(r.get("gt_rel_err_r_deg", "")) for r in rs]),
            pose_ok=np.array([r.get("pose_ok", "1") == "1" for r in rs]),
        )
    return out


def evaluate(conf, y, tau_conf=None) -> dict:
    m = dict(n=int(len(y)), n_pos=int(y.sum()), n_neg=int((y == 0).sum()))
    if m["n_pos"] == 0:
        m.update(AP=np.nan, MR=np.nan)
    else:
        m.update(AP=average_precision(conf, y), MR=max_recall_at_full_precision(conf, y))
    if tau_conf is not None:
        r = at_threshold(conf, y, tau_conf)
        m.update(tau_tp=r["tp"], tau_fp=r["fp"], tau_precision=r["precision"], tau_recall=r["recall"])
    return m


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    tau, gap = float(cfg["tau"]), float(cfg["min_time_gap_s"])
    prim = cfg["primary_tolerance"]
    grid = [(d, a) for d in cfg["tolerance_grid"]["dist_tol_m"] for a in cfg["tolerance_grid"]["angle_tol_deg"]]
    if (prim["dist_tol_m"], prim["angle_tol_deg"]) not in grid:
        grid.append((prim["dist_tol_m"], prim["angle_tol_deg"]))
    ctol = cfg["constraint_tolerance"]

    metrics, curves, summary = [], [], {}
    for ds, dcfg in cfg["datasets"].items():
        sets = {}
        if dcfg.get("verified_table"):
            sets.update(load_set(ROOT / dcfg["verified_table"], "verified", cfg["min_inliers"]))
        sets.update(load_set(ROOT / dcfg["retrieval_table"], "retrieval", cfg["min_inliers"]))
        summary[ds] = {"paper": dcfg["paper"], "ours": {}}
        for sname, S in sets.items():
            labels = []
            g = S["gt_matched"]
            long_gap = S["gt_dt"] >= gap
            for d, a in grid:
                y = (S["gt_dist"] <= d) & (S["gt_angle"] <= a) & long_gap
                labels.append(("place", d, a, g, y.astype(int)))
                labels.append(("place_revisit", d, a, g & long_gap, y.astype(int)))
            has_rel = np.isfinite(S["rel_t"]) & S["pose_ok"]
            if has_rel.any() and sname != "retrieval_all":
                y = (S["rel_t"] <= ctol["err_t_m"]) & (S["rel_r"] <= ctol["err_r_deg"])
                labels.append(("constraint", ctol["err_t_m"], ctol["err_r_deg"], has_rel, y.astype(int)))
            for lname, d, a, keep, y in labels:
                for scorer in ("rover", "gv_inliers"):
                    conf = S[scorer][keep]
                    m = evaluate(conf, y[keep], -tau if scorer == "rover" else None)
                    row = dict(dataset=ds, candidate_set=sname, label=lname, tol_a=d, tol_b=a,
                               scorer=scorer, **m)
                    metrics.append(row)
                    primary = (lname == "constraint") or (d == prim["dist_tol_m"] and a == prim["angle_tol_deg"])
                    if primary:
                        key = f"{sname}/{lname}/{scorer}"
                        summary[ds]["ours"][key] = {k: (None if isinstance(v, float) and np.isnan(v) else
                                                       (round(v * 100, 2) if k in ("AP", "MR") else v))
                                                    for k, v in m.items()}
                        if m["n_pos"] > 0:
                            thr, p, r = precision_recall_curve(conf, y[keep])
                            curves += [dict(dataset=ds, candidate_set=sname, label=lname, scorer=scorer,
                                            threshold=t, precision=pp, recall=rr) for t, pp, rr in zip(thr, p, r)]

    fields = ["dataset", "candidate_set", "label", "tol_a", "tol_b", "scorer", "n", "n_pos", "n_neg",
              "AP", "MR", "tau_tp", "tau_fp", "tau_precision", "tau_recall"]
    with open(out / "metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        w.writerows(metrics)
    with open(out / "pr_curves.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["dataset", "candidate_set", "label", "scorer", "threshold",
                                          "precision", "recall"], lineterminator="\n")
        w.writeheader()
        w.writerows(curves)
    summary["note"] = ("AP and MR in %. tau_* = ROVER decision at the paper's tau. "
                       "place / place_revisit at the primary tolerance; tol_a/tol_b in metrics.csv are "
                       "(dist m, angle deg) for place labels and (err m, err deg) for constraint.")
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summary, sort_keys=False))


if __name__ == "__main__":
    main(sys.argv[1])
