"""M8 fixes 3, 4b, 5 (real) / E2c: label tolerance, re-tuning and V3 measurement noise on building_day,
tested once on Escalator.

Validation = FusionPortable 20220225_building_day (real, revisits; one global scale 1.147 removed, D18).
1. Fix 3: label tolerance chosen by MCC between the place label and constraint correctness
   (relative-pose error <= 0.5 m and 5 deg against GT) over E2's grid (D19; F1 was agreed first but
   degenerates when 91 % are correct, LOG M8.11).
2. Fix 5: Sigma_meas from the validation true loops (chosen label): robust isotropic estimate,
   per-axis sigma = median(|error|) / 1.538 (median of the norm of a 3-D standard normal).
3. Fix 4b: drift models from configs/m8/drift_building.yaml; D13 tuning (margin x the hardest
   validation negative) for V0-tuned, V1, V2 and V3m-tuned, negatives = validation revisit-gap
   candidates labelled false. Building scores and residual translations are divided by est_scale.
4. Test on Escalator once with the chosen tolerance (and E2's grid for reference); nothing on
   Escalator is used for any choice. Escalator's own scale is not touched.

Usage: python scripts/m8_e2c.py configs/m8/e2c.yaml
Writes <out_dir>/{tolerance_selection.csv, tuning.yaml, metrics.csv, summary.csv}.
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
from eval.metrics import at_threshold, average_precision, max_recall_at_full_precision  # noqa: E402
from uncertainty.drift import DriftModel, covariance  # noqa: E402
from verifiers.adaptive import chi2_limit, mahalanobis, ratio  # noqa: E402

INF = np.inf
MEDIAN_NORM_3D = 1.5382   # median of the norm of a 3-D standard normal


def _f(x):
    return float(x) if x not in ("", None) else np.nan


def load(table: Path, residuals: Path, min_inl: int, scale: float) -> dict:
    rows = list(csv.DictReader(open(table, newline="")))
    res = {(r["cur_kf_id"], r["cand_kf_id"]): r for r in csv.DictReader(open(residuals, newline=""))}
    n = len(rows)
    r6 = np.full((n, 6), np.nan)
    for k, r in enumerate(rows):
        q = res.get((r["cur_kf_id"], r["cand_kf_id"]))
        if r["pose_ok"] == "1" and q is not None:
            r6[k] = [float(q[c]) for c in ("r_tx", "r_ty", "r_tz", "r_rx", "r_ry", "r_rz")]
    r6[:, :3] /= scale
    posed = np.array([r["pose_ok"] == "1" and int(r["n_pnp_inliers"]) >= min_inl for r in rows])
    s = np.array([_f(r["rover_score"]) for r in rows]) / scale
    return dict(s=s, conv=np.array([r["rover_converged"] == "1" for r in rows]) & posed & np.isfinite(s),
                L=np.array([float(r["path_len_m"]) for r in rows]) / scale, r=r6, posed=posed,
                gt_matched=np.array([r["gt_matched"] == "1" for r in rows]),
                gt_dist=np.array([_f(r["gt_dist_m"]) for r in rows]),
                gt_angle=np.array([_f(r["gt_angle_deg"]) for r in rows]),
                gt_dt=np.array([_f(r["gt_dt_s"]) for r in rows]),
                rel_t=np.array([_f(r.get("gt_rel_err_t_m", "")) for r in rows]),
                rel_r=np.array([_f(r.get("gt_rel_err_r_deg", "")) for r in rows]))


def mahal(D: dict, tr: DriftModel, ro: DriftModel, Sm: np.ndarray) -> np.ndarray:
    m = np.full(len(D["L"]), INF)
    for k in np.flatnonzero(D["posed"] & np.isfinite(D["r"][:, 0])):
        m[k] = mahalanobis(D["r"][k][None], covariance(D["L"][k], tr, ro) + Sm)[0]
    return m


def mcc(y, ok):
    tp, fp = (y & ok).sum(), (y & ~ok).sum()
    fn, tn = (~y & ok).sum(), (~y & ~ok).sum()
    den = np.sqrt(float((tp + fp) * (tp + fn) * (tn + fp) * (tn + fn)))
    return float((tp * tn - fp * fn) / den) if den else 0.0, int(tp), int(fp), int(fn), int(tn)


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    gap, margin, tf, tau0, p = (float(cfg[k]) for k in ("min_time_gap_s", "margin", "tau_floor", "tau0", "p"))
    ct = cfg["constraint_tolerance"]
    V = load(ROOT / cfg["validation"]["retrieval_table"], ROOT / cfg["validation"]["residuals"],
             int(cfg["min_inliers"]), float(cfg["validation"]["est_scale"]))
    T = load(ROOT / cfg["test"]["retrieval_table"], ROOT / cfg["test"]["residuals"], int(cfg["min_inliers"]), 1.0)
    grid = [(a, b) for a in cfg["tolerance_grid"]["dist_tol_m"] for b in cfg["tolerance_grid"]["angle_tol_deg"]]

    # 1. tolerance (fix 3)
    sel = V["posed"] & V["gt_matched"] & np.isfinite(V["rel_t"]) & (V["gt_dt"] >= gap)
    ok = (V["rel_t"] <= ct["err_t_m"]) & (V["rel_r"] <= ct["err_r_deg"])
    rows = []
    for d, a in grid:
        y = (V["gt_dist"] <= d) & (V["gt_angle"] <= a)
        mc, tp, fp, fn, tn = mcc(y[sel], ok[sel])
        f1 = 2 * tp / max(2 * tp + fp + fn, 1)
        rows.append(dict(dist_tol_m=d, angle_tol_deg=a, MCC=round(mc, 4), F1=round(f1, 4), tp=tp, fp=fp, fn=fn, tn=tn))
    best = max(rows, key=lambda r: r["MCC"])
    dtol, atol = best["dist_tol_m"], best["angle_tol_deg"]
    write(out / "tolerance_selection.csv", rows)

    # 2. Sigma_meas (fix 5)
    yv = (V["gt_dist"] <= dtol) & (V["gt_angle"] <= atol) & (V["gt_dt"] >= gap)
    tm = sel & yv
    st = float(np.median(V["rel_t"][tm]) / MEDIAN_NORM_3D)                    # per-axis, m
    sr = float(np.radians(np.median(V["rel_r"][tm])) / MEDIAN_NORM_3D)        # per-axis, rad
    Sm = np.diag([st ** 2] * 3 + [sr ** 2] * 3)

    # 3. drift models and tuning (fix 4b)
    fit = yaml.safe_load(open(ROOT / cfg["drift_fit"]))
    models = {n: DriftModel.from_dict(fit["translation_m"][k]) for n, k in cfg["variants"].items()}
    tr = DriftModel.from_dict(fit["translation_m"]["power"])
    ro = DriftModel.from_dict(fit["rotation_deg"]["power"])
    zero = np.zeros((6, 6))
    for D in (V, T):
        D["m_drift"] = mahal(D, tr, ro, zero)
        D["m_meas"] = mahal(D, tr, ro, Sm)
    # Tuning negatives. "constraint" (E2/E2b protocol): relative-pose error above constraint_tolerance.
    # "place": revisit-gap candidates labelled false (first E2c run; departs from E2, LOG M8.11).
    if cfg.get("tuning_negatives", "constraint") == "constraint":
        neg = V["conv"] & np.isfinite(V["rel_t"]) & ~((V["rel_t"] <= ct["err_t_m"]) & (V["rel_r"] <= ct["err_r_deg"]))
    else:
        neg = V["conv"] & V["gt_matched"] & (V["gt_dt"] >= gap) & ~yv
    tuning = {"tuning_negatives": cfg.get("tuning_negatives", "constraint"), "chosen_tolerance": {"dist_tol_m": dtol, "angle_tol_deg": atol, "MCC": best["MCC"]},
              "sigma_meas_per_axis": {"t_m": st, "r_rad": sr, "n_true_loops": int(tm.sum())},
              "n_validation_negatives_converged": int(neg.sum()),
              "n_validation_positives_converged": int((V["conv"] & yv & V["gt_matched"]).sum()),
              "drift_fit": cfg["drift_fit"]}
    tau_t = float(margin * V["s"][neg].min())
    tuning["V0-tuned"] = {"tau": tau_t}
    thr_scale = {}
    for n, model in models.items():
        q = ratio(V["s"], V["L"], model, tf)[neg]
        unav = int((q <= 0).sum())
        g = 0.0 if unav else float(margin * q.min())
        tuning[n] = {"gamma": g, "unavoidable_fp": unav, "min_ratio": float(q[q > 0].min()) if (q > 0).any() else None}
        thr_scale[n] = g
    mneg = V["m_meas"][neg & np.isfinite(V["m_meas"])]
    lim_t = float(margin * mneg.min())
    tuning["V3m-tuned"] = {"limit": lim_t}
    tuning["chi2_limit"] = chi2_limit(p)
    tuning["validation_V3m_true_accept_at_chi2"] = float(np.mean(V["m_meas"][tm] <= chi2_limit(p)))
    tuning["validation_V3_true_accept_at_chi2"] = float(np.mean(V["m_drift"][tm] <= chi2_limit(p)))
    (out / "tuning.yaml").write_text(yaml.safe_dump(tuning, sort_keys=False), newline="\n")

    # 4. test on Escalator
    conv = T["conv"]
    conf = {"V0": np.where(conv, -T["s"], -INF), "V0-tuned": np.where(conv, -T["s"], -INF)}
    thr = {"V0": -tau0, "V0-tuned": -tau_t}
    for n, model in models.items():
        conf[n] = np.where(conv, -ratio(T["s"], T["L"], model, tf), -INF)
        thr[n] = -thr_scale[n]
    conf["V3"] = -T["m_drift"]
    thr["V3"] = -chi2_limit(p)
    conf["V3m"] = conf["V3m-tuned"] = -T["m_meas"]
    thr["V3m"], thr["V3m-tuned"] = -chi2_limit(p), -lim_t
    long_gap = T["gt_dt"] >= gap
    metrics, summ = [], []
    for d, a in grid:
        y = ((T["gt_dist"] <= d) & (T["gt_angle"] <= a) & long_gap)
        for lname, keep in (("place", T["posed"] & T["gt_matched"]),
                            ("place_revisit", T["posed"] & T["gt_matched"] & long_gap)):
            for var in conf:
                yy, cc = y[keep].astype(int), conf[var][keep]
                r = at_threshold(cc, yy, thr[var])
                row = dict(label=lname, dist_tol_m=d, angle_tol_deg=a, variant=var, n_pos=int(yy.sum()),
                           n_neg=int((yy == 0).sum()), AP=round(average_precision(cc, yy), 5),
                           MR=round(max_recall_at_full_precision(cc, yy), 5), op_tp=r["tp"], op_fp=r["fp"],
                           op_recall=round(r["recall"], 4))
                metrics.append(row)
                if (d, a) == (dtol, atol):
                    summ.append(row)
            # V2 + V3m (both must accept)
            for var, lim in (("V2+V3m", chi2_limit(p)), ("V2+V3m-tuned", lim_t)):
                acc = (conf["V2"] >= thr["V2"]) & (T["m_meas"] <= lim)
                yy = y[keep]
                row = dict(label=lname, dist_tol_m=d, angle_tol_deg=a, variant=var, n_pos=int(yy.sum()),
                           n_neg=int((~yy).sum()), AP="", MR="", op_tp=int((acc[keep] & yy).sum()),
                           op_fp=int((acc[keep] & ~yy).sum()),
                           op_recall=round(float((acc[keep] & yy).sum() / max(yy.sum(), 1)), 4))
                metrics.append(row)
                if (d, a) == (dtol, atol):
                    summ.append(row)
    write(out / "metrics.csv", metrics)
    write(out / "summary.csv", summ)
    print(yaml.safe_dump(tuning, sort_keys=False))
    for r in summ:
        if r["label"] == "place_revisit":
            ap = f"{100 * r['AP']:6.2f}" if r["AP"] != "" else "     -"
            mr = f"{100 * r['MR']:6.2f}" if r["MR"] != "" else "     -"
            print(f"{r['variant']:13s} AP {ap} MR {mr} TP {r['op_tp']:4d}/{r['n_pos']} FP {r['op_fp']:3d}/{r['n_neg']}")


def write(p: Path, rows: list[dict]) -> None:
    with open(p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main(sys.argv[1])
