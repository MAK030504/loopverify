"""M5 / E2: tune V1/V2 on the validation set (Warehouse), evaluate all variants on the test set.

Usage: python scripts/m5_e2_variants.py configs/m5/e2.yaml
Outputs (out_dir): tuning.yaml, metrics.csv, pr_curves.csv (primary tolerance), gamma_sweep.csv
(V1/V2 over a fixed gamma grid, D14), summary.yaml, config.yaml. Figure: scripts/m5_plot_e2.py.

Candidate sets on the test sequence (as in E1): retrieval_posed (PnP pose with >= min_inliers:
what a verifier receives) and retrieval_all (candidates without a pose are rejected).
Labels: place and place_revisit (E1, LOG M3.2).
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
from uncertainty.drift import DriftModel, covariance  # noqa: E402
from verifiers.adaptive import (accept_scaled, accept_v0, accept_v3, chi2_limit, confidences,  # noqa: E402
                                mahalanobis, tune_gamma)

INF = float("inf")


def _f(v):
    return float(v) if v not in ("", None, "nan") else np.nan


def load(table: Path, residuals: Path, min_inliers: int, fit: dict, v3cfg: dict) -> dict:
    rows = list(csv.DictReader(open(table, newline="")))
    res = {(r["cur_kf_id"], r["cand_kf_id"]): r for r in csv.DictReader(open(residuals, newline=""))}
    tr = DriftModel.from_dict(fit["translation_m"][v3cfg["translation_model"]])
    ro = DriftModel.from_dict(fit["rotation_deg"][v3cfg["rotation_model"]])
    n = len(rows)
    m = np.full(n, INF)
    for k, r in enumerate(rows):
        if r["pose_ok"] != "1":
            continue
        q = res[(r["cur_kf_id"], r["cand_kf_id"])]
        L = float(q["path_len_m"])
        if abs(L - float(r["path_len_m"])) > 1e-4 * max(1.0, L):
            raise ValueError(f"path length mismatch for {r['cur_kf_id']}->{r['cand_kf_id']}")
        rv = np.array([float(q[c]) for c in ("r_tx", "r_ty", "r_tz", "r_rx", "r_ry", "r_rz")])
        m[k] = mahalanobis(rv[None], covariance(L, tr, ro))[0]
    d = dict(
        s=np.array([_f(r["rover_score"]) for r in rows]),
        conv=np.array([r["rover_converged"] == "1" for r in rows]),
        L=np.array([float(r["path_len_m"]) for r in rows]),
        m=m,
        posed=np.array([r["pose_ok"] == "1" and int(r["n_pnp_inliers"]) >= min_inliers for r in rows]),
        gt_matched=np.array([r["gt_matched"] == "1" for r in rows]),
        gt_dist=np.array([_f(r["gt_dist_m"]) for r in rows]),
        gt_angle=np.array([_f(r["gt_angle_deg"]) for r in rows]),
        gt_dt=np.array([_f(r["gt_dt_s"]) for r in rows]),
        rel_t=np.array([_f(r.get("gt_rel_err_t_m", "")) for r in rows]),
        rel_r=np.array([_f(r.get("gt_rel_err_r_deg", "")) for r in rows]),
    )
    # Candidates below min_inliers get no verifier input: treat as unscored for every variant.
    d["m"] = np.where(d["posed"], d["m"], INF)
    d["conv"] = d["conv"] & d["posed"]
    return d


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    fit = yaml.safe_load(open(ROOT / cfg["drift_fit"]))
    models = {name: DriftModel.from_dict(fit["translation_m"][v["translation_model"]])
              for name, v in cfg["variants"].items()}
    tau0, tf, p = float(cfg["tau0"]), float(cfg["tau_floor"]), float(cfg["v3"]["p"])

    # ---- tuning on the validation set
    tc = cfg["tuning"]
    V = load(ROOT / tc["retrieval_table"], ROOT / tc["residuals"], cfg["min_inliers"], fit, cfg["v3"])
    ct = tc["constraint_tolerance"]
    has = V["posed"] & np.isfinite(V["rel_t"])
    wrong = has & ~((V["rel_t"] <= ct["err_t_m"]) & (V["rel_r"] <= ct["err_r_deg"]))
    right = has & ~wrong
    tuning = {"dataset": tc["dataset"], "n_posed": int(V["posed"].sum()),
              "n_wrong": int(wrong.sum()), "n_right": int(right.sum()), "gamma": {}, "check": {}}
    gammas = {}
    for name, model in models.items():
        g, info = tune_gamma(V["s"], V["conv"], V["L"], wrong, model, tf, float(cfg["gamma_margin"]))
        gammas[name] = g
        tuning["gamma"][name] = {"gamma": g, **info, "model": model.to_dict()}
    accepts = {
        "V0": accept_v0(V["s"], V["conv"], tau0),
        **{n: accept_scaled(V["s"], V["conv"], V["L"], models[n], gammas[n], tf) for n in models},
        "V3": accept_v3(V["m"], p),
    }
    accepts["V2+V3"] = accepts["V2"] & accepts["V3"]
    for n, a in accepts.items():
        tuning["check"][n] = {"accepted_wrong": int((a & wrong).sum()), "accepted_right": int((a & right).sum())}
    tuning["chi2_limit"] = chi2_limit(p)

    # ---- test set
    T = load(ROOT / cfg["test"]["retrieval_table"], ROOT / cfg["test"]["residuals"], cfg["min_inliers"],
             fit, cfg["v3"])
    conf = confidences(T["s"], T["conv"], T["L"], T["m"], tf, models, p)
    # operating-point thresholds on each confidence
    op = {"V0": -tau0, **{n: -gammas[n] for n in models}, "V3": -chi2_limit(p), "V2+V3": -gammas["V2"]}
    gap = float(cfg["min_time_gap_s"])
    prim = cfg["primary_tolerance"]
    grid = [(a, b) for a in cfg["tolerance_grid"]["dist_tol_m"] for b in cfg["tolerance_grid"]["angle_tol_deg"]]
    metrics, curves, summary = [], [], {}
    sets = {"retrieval_posed": T["posed"], "retrieval_all": np.ones(len(T["s"]), bool)}
    long_gap = T["gt_dt"] >= gap
    for sname, smask in sets.items():
        for dtol, atol in grid:
            y = ((T["gt_dist"] <= dtol) & (T["gt_angle"] <= atol) & long_gap).astype(int)
            for lname, keep in (("place", smask & T["gt_matched"]),
                                ("place_revisit", smask & T["gt_matched"] & long_gap)):
                for var, c in conf.items():
                    yy, cc = y[keep], c[keep]
                    r = at_threshold(cc, yy, op[var])
                    row = dict(candidate_set=sname, label=lname, dist_tol_m=dtol, angle_tol_deg=atol,
                               variant=var, n_pos=int(yy.sum()), n_neg=int((yy == 0).sum()),
                               AP=average_precision(cc, yy), MR=max_recall_at_full_precision(cc, yy),
                               op_tp=r["tp"], op_fp=r["fp"], op_precision=r["precision"], op_recall=r["recall"])
                    metrics.append(row)
                    if dtol == prim["dist_tol_m"] and atol == prim["angle_tol_deg"]:
                        summary.setdefault(f"{sname}/{lname}", {})[var] = {
                            "AP": round(100 * row["AP"], 2), "MR": round(100 * row["MR"], 2),
                            "op_tp": row["op_tp"], "op_fp": row["op_fp"],
                            "op_recall": round(100 * row["op_recall"], 2)}
                        if sname == "retrieval_posed":
                            thr, pr, rc = precision_recall_curve(cc, yy)
                            curves += [dict(label=lname, variant=var, threshold=t, precision=a, recall=b)
                                       for t, a, b in zip(thr, pr, rc)]
    # gamma sweep (D14): precision/recall of V1/V2 over a fixed grid, posed set, primary tolerance
    sweep = []
    y = ((T["gt_dist"] <= prim["dist_tol_m"]) & (T["gt_angle"] <= prim["angle_tol_deg"]) & long_gap).astype(int)
    for lname, keep in (("place", T["posed"] & T["gt_matched"]),
                        ("place_revisit", T["posed"] & T["gt_matched"] & long_gap)):
        for var in models:
            for g in cfg["gamma_grid"]:
                r = at_threshold(conf[var][keep], y[keep], -float(g))
                sweep.append(dict(label=lname, variant=var, gamma=g, tp=r["tp"], fp=r["fp"],
                                  precision=r["precision"], recall=r["recall"]))
        r = at_threshold(conf["V0"][keep], y[keep], -tau0)
        sweep.append(dict(label=lname, variant="V0", gamma="", tp=r["tp"], fp=r["fp"],
                          precision=r["precision"], recall=r["recall"]))
    with open(out / "gamma_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(sweep[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(sweep)
    # where the test candidates sit relative to the validation range
    tp_mask = T["posed"] & T["gt_matched"] & long_gap & (T["gt_dist"] <= prim["dist_tol_m"]) \
        & (T["gt_angle"] <= prim["angle_tol_deg"])
    summary["test_true_loops"] = {
        "path_length_m": [float(np.min(T["L"][tp_mask])), float(np.median(T["L"][tp_mask])),
                          float(np.max(T["L"][tp_mask]))],
        "rover_score_median": float(np.nanmedian(T["s"][tp_mask & T["conv"]])),
        **{f"sigma_{n}_at_median_L": float(models[n].sigma(np.median(T["L"][tp_mask]))) for n in models},
    }
    with open(out / "metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(metrics[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(metrics)
    with open(out / "pr_curves.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["label", "variant", "threshold", "precision", "recall"],
                           lineterminator="\n")
        w.writeheader()
        w.writerows(curves)
    (out / "tuning.yaml").write_text(yaml.safe_dump(tuning, sort_keys=False), newline="\n")
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    print(yaml.safe_dump({"tuning": tuning, "test": summary}, sort_keys=False))


if __name__ == "__main__":
    main(sys.argv[1])
