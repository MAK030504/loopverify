"""M8 fix 4a / E2b: E2 re-tuned on a validation set with injected false loops, tested on Escalator.

Validation negatives = Warehouse's real wrong constraints (E2) + the injected false loops of
scripts/m8_inject_warehouse.py for one d_far setting. Tuning rule D13 for every variant:
threshold = margin x the hardest negative (largest score accepted by no negative). V0 keeps
tau0 = 0.5 (ROVER, untuned) and V0-tuned gets tau tuned the same way, so the comparison with
V1/V2 is between equally tuned thresholds (as in E6). The test set, labels, tolerance grid and
metrics are exactly E2's; nothing is chosen on Escalator.

Usage: python scripts/m8_e2b.py configs/m8/e2b.yaml
Writes <out_dir>/dfar_<d>/{tuning.yaml, metrics.csv, summary.yaml} and <out_dir>/e2b_summary.csv.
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
sys.path.insert(0, str(ROOT / "scripts"))
from eval.metrics import at_threshold, average_precision, max_recall_at_full_precision  # noqa: E402
from m5_e2_variants import load  # noqa: E402
from uncertainty.drift import DriftModel  # noqa: E402
from verifiers.adaptive import chi2_limit, confidences, tune_gamma  # noqa: E402


def concat(a: dict, b: dict) -> dict:
    return {k: np.concatenate([a[k], b[k]]) for k in a}


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    e2 = yaml.safe_load(open(ROOT / cfg["e2_config"]))
    out_root = ROOT / cfg["out_dir"]
    out_root.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out_root / "config.yaml")
    fit = yaml.safe_load(open(ROOT / e2["drift_fit"]))
    models = {n: DriftModel.from_dict(fit["translation_m"][v["translation_model"]]) for n, v in e2["variants"].items()}
    tau0, tf, p, margin = float(e2["tau0"]), float(e2["tau_floor"]), float(e2["v3"]["p"]), float(e2["gamma_margin"])
    tc, ct = e2["tuning"], e2["tuning"]["constraint_tolerance"]
    real = load(ROOT / tc["retrieval_table"], ROOT / tc["residuals"], e2["min_inliers"], fit, e2["v3"])
    T = load(ROOT / e2["test"]["retrieval_table"], ROOT / e2["test"]["residuals"], e2["min_inliers"], fit, e2["v3"])
    gap = float(e2["min_time_gap_s"])
    long_gap = T["gt_dt"] >= gap
    conf = confidences(T["s"], T["conv"], T["L"], T["m"], tf, models, p)
    summary_rows = []
    for d in cfg["d_far_m"]:
        idir = ROOT / cfg["inject_dir"] / f"dfar_{d:g}"
        inj = load(idir / "injected_table.csv", idir / "injected_residuals.csv", e2["min_inliers"], fit, e2["v3"])
        V = concat(real, inj)
        n_real = len(real["s"])
        has = V["posed"] & np.isfinite(V["rel_t"])
        wrong = has & ~((V["rel_t"] <= ct["err_t_m"]) & (V["rel_r"] <= ct["err_r_deg"]))
        source = np.array(["real"] * n_real + ["injected"] * len(inj["s"]))
        tuning = {"d_far_m": d, "n_real_wrong": int((wrong & (source == "real")).sum()),
                  "n_injected_wrong": int((wrong & (source == "injected")).sum()),
                  "n_injected_not_wrong": int((~wrong & (source == "injected")).sum()),
                  "n_wrong_converged": int((wrong & V["conv"]).sum())}
        # V0-tuned: tau = margin x smallest converged wrong score (accepts no wrong candidate)
        wc = wrong & V["conv"]
        tau_t = float(margin * np.min(V["s"][wc]))
        thr = {"V0": -tau0, "V0-tuned": -tau_t}
        tuning["V0-tuned"] = {"tau": tau_t, "hardest_source": str(source[wc][np.argmin(V["s"][wc])])}
        for n, model in models.items():
            g, info = tune_gamma(V["s"], V["conv"], V["L"], wrong, model, tf, margin)
            thr[n] = -g
            q = np.where(wc, (V["s"] - tf) / model.sigma(V["L"]), np.inf)
            tuning[n] = {"gamma": g, **info, "hardest_source": str(source[np.argmin(q)]),
                         "e2_gamma": None}
        e2t = yaml.safe_load(open(ROOT / e2["out_dir"] / "tuning.yaml"))
        for n in models:
            tuning[n]["e2_gamma"] = e2t["gamma"][n]["gamma"]
        tuning["V3"] = {"chi2_limit": chi2_limit(p), "p": p}
        c = {**conf, "V0-tuned": conf["V0"]}
        thr["V3"] = -chi2_limit(p)
        od = out_root / f"dfar_{d:g}"
        od.mkdir(parents=True, exist_ok=True)
        (od / "tuning.yaml").write_text(yaml.safe_dump(tuning, sort_keys=False), newline="\n")
        metrics = []
        grid = [(a, b) for a in e2["tolerance_grid"]["dist_tol_m"] for b in e2["tolerance_grid"]["angle_tol_deg"]]
        for dtol, atol in grid:
            y = ((T["gt_dist"] <= dtol) & (T["gt_angle"] <= atol) & long_gap).astype(int)
            for lname, keep in (("place", T["posed"] & T["gt_matched"]),
                                ("place_revisit", T["posed"] & T["gt_matched"] & long_gap)):
                for var in ("V0", "V0-tuned", *models, "V3"):
                    yy, cc = y[keep], c[var][keep]
                    r = at_threshold(cc, yy, thr[var])
                    row = dict(d_far_m=d, label=lname, dist_tol_m=dtol, angle_tol_deg=atol, variant=var,
                               n_pos=int(yy.sum()), n_neg=int((yy == 0).sum()), AP=average_precision(cc, yy),
                               MR=max_recall_at_full_precision(cc, yy), op_tp=r["tp"], op_fp=r["fp"],
                               op_precision=r["precision"], op_recall=r["recall"])
                    metrics.append(row)
                    if (dtol, atol) == (e2["primary_tolerance"]["dist_tol_m"], e2["primary_tolerance"]["angle_tol_deg"]):
                        summary_rows.append(row)
        with open(od / "metrics.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(metrics[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(metrics)
        print(yaml.safe_dump(tuning, sort_keys=False))
    with open(out_root / "e2b_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary_rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(summary_rows)
    for r in summary_rows:
        if r["label"] == "place_revisit":
            print(f"d_far {r['d_far_m']:>4} {r['variant']:8s} AP {100*r['AP']:6.2f} MR {100*r['MR']:6.2f} "
                  f"TP {r['op_tp']:4d} FP {r['op_fp']:3d} recall {100*r['op_recall']:5.1f}")


if __name__ == "__main__":
    main(sys.argv[1])
