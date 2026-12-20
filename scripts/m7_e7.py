"""M7 / E7: ablations of the adaptive verifier, from saved scores only.

  drift growth   scaled threshold with sigma(L) from the sqrt (V1), linear or power (V2) fit
  floor          tau_floor = 0.5 (D13) or 0
  p              chi-square confidence of V3 and V2+V3
Every setting is tuned on validation data with the D13 rule (gamma = margin x the smallest wrong
ratio; p is not tuned) and reported on test data:
  real       E2 data: tune on Warehouse robot1 (wrong = constraint error, as E2), test on Escalator
             (posed candidates, place_revisit label at 2 m / 30 deg)
  synthetic  E6 data: per graph and drift level, tune on validation seeds, test seeds 11-15,
             100 true + 100 false, mean and std over seeds
Usage: python scripts/m7_e7.py configs/m7/e7.yaml
Writes <out_dir>/e7_real.csv, e7_synthetic_per_seed.csv, e7_synthetic.csv.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from eval.metrics import at_threshold, average_precision, max_recall_at_full_precision  # noqa: E402
from m5_e2_variants import load as e2_load  # noqa: E402
from m7_e6 import fit_drift, load_set, mahal, subset  # noqa: E402
from uncertainty.drift import DriftModel  # noqa: E402
from verifiers.adaptive import SIGMA_EPS, chi2_limit  # noqa: E402

INF = float("inf")


def scaled_conf(s, conv, L, model: DriftModel, tf: float):
    return np.where(conv & np.isfinite(s), -(s - tf) / np.maximum(model.sigma(L), SIGMA_EPS), -INF)


def tune_thr(conf, wrong, margin: float) -> float:
    """Threshold on the confidence scale (accept conf >= thr), D13 rule."""
    sv = -conf[wrong & np.isfinite(conf)]
    if len(sv) == 0:
        raise ValueError("no wrong candidate to tune on")
    pos = sv[sv > 0]
    return -(margin * pos.min()) if len(pos) and not (sv <= 0).any() else 0.0


def settings(cfg, models: dict):
    """(name, family, params) for every ablation setting."""
    out = []
    for kind in cfg["ablations"]["scaled_models"]:
        for tf in cfg["ablations"]["tau_floor"]:
            out.append((f"scaled[{kind},floor={tf}]", "scaled", dict(kind=kind, tf=float(tf))))
    for p in cfg["ablations"]["p_values"]:
        out.append((f"V3[p={p}]", "v3", dict(p=float(p))))
        out.append((f"V2+V3[p={p}]", "v2v3", dict(p=float(p))))
    return out


def run_setting(fam, prm, tune: dict, test: dict, models: dict, margin: float):
    """tune/test: dict with s, conv, L, m and (tune) wrong / (test) y. models: kind -> DriftModel."""
    if fam == "scaled":
        ct = scaled_conf(tune["s"], tune["conv"], tune["L"], models[prm["kind"]], prm["tf"])
        thr = tune_thr(ct, tune["wrong"], margin)
        c = scaled_conf(test["s"], test["conv"], test["L"], models[prm["kind"]], prm["tf"])
        param = -thr
    else:
        lim = chi2_limit(prm["p"])
        if fam == "v3":
            c, thr = np.where(np.isfinite(test["m"]), -test["m"], -INF), -lim
        else:   # V2+V3: power model with floor 0.5, gamma tuned as V2
            ct = scaled_conf(tune["s"], tune["conv"], tune["L"], models["power"], 0.5)
            thr = tune_thr(ct, tune["wrong"], margin)
            c2 = scaled_conf(test["s"], test["conv"], test["L"], models["power"], 0.5)
            c = np.where(np.isfinite(test["m"]) & (test["m"] <= lim), c2, -INF)
        param = lim
    y = test["y"]
    op = at_threshold(c, y, thr)
    return dict(param=round(float(param), 6), AP=round(100 * average_precision(c, y), 3),
                MR=round(100 * max_recall_at_full_precision(c, y), 3), tp=op["tp"], fp=op["fp"],
                precision=round(float(op["precision"]), 4) if op["tp"] + op["fp"] else float("nan"),
                recall=round(float(op["recall"]), 4))


def real(cfg) -> list[dict]:
    e2 = yaml.safe_load(open(ROOT / cfg["e2_config"]))
    fit = yaml.safe_load(open(ROOT / e2["drift_fit"]))
    models = {k: DriftModel.from_dict(fit["translation_m"][k]) for k in ("sqrt", "linear", "power")}
    tc = e2["tuning"]
    V = e2_load(ROOT / tc["retrieval_table"], ROOT / tc["residuals"], e2["min_inliers"], fit, e2["v3"])
    ct = tc["constraint_tolerance"]
    has = V["posed"] & np.isfinite(V["rel_t"])
    V["wrong"] = has & ~((V["rel_t"] <= ct["err_t_m"]) & (V["rel_r"] <= ct["err_r_deg"]))
    T = e2_load(ROOT / e2["test"]["retrieval_table"], ROOT / e2["test"]["residuals"], e2["min_inliers"], fit, e2["v3"])
    prim = e2["primary_tolerance"]
    long_gap = T["gt_dt"] >= float(e2["min_time_gap_s"])
    keep = T["posed"] & T["gt_matched"] & long_gap
    y = ((T["gt_dist"] <= prim["dist_tol_m"]) & (T["gt_angle"] <= prim["angle_tol_deg"]) & long_gap).astype(int)
    test = {k: T[k][keep] for k in ("s", "conv", "L", "m")}
    test["y"] = y[keep]
    rows = []
    for name, fam, prm in settings(cfg, models):
        rows.append(dict(setting=name, n_pos=int(test["y"].sum()), n_neg=int((test["y"] == 0).sum()),
                         **run_setting(fam, prm, V, test, models, float(cfg["tuning_margin"]))))
    return rows


def synthetic(cfg) -> list[dict]:
    e6 = yaml.safe_load(open(ROOT / cfg["e6_config"]))
    npool, nf = int(e6["candidates"]["n_false_pool"]), int(e6["main_false_count"])
    rows = []
    for graph in e6["graphs"]:
        for k in e6["levels"]:
            drift = fit_drift(e6, graph, k)
            models = {kind: drift[kind]["trans"] for kind in ("sqrt", "linear", "power")}

            def prep(seed):
                S = subset(load_set(e6, graph, k, seed), nf, npool)
                S["m"] = mahal(S, drift["power"]["trans"], drift["power"]["rot"])
                return S
            Vs = [prep(s) for s in e6["seeds"]["validation"]]
            V = {key: np.concatenate([x[key] for x in Vs]) for key in Vs[0]}
            V["wrong"] = ~V["label"]
            for seed in e6["seeds"]["test"]:
                T = prep(seed)
                T["y"] = T["label"].astype(int)
                for name, fam, prm in settings(cfg, models):
                    rows.append(dict(graph=graph, k=k, seed=seed, setting=name,
                                     **run_setting(fam, prm, V, T, models, float(cfg["tuning_margin"]))))
            print(f"E7 synthetic {graph} k={k} done", flush=True)
    return rows


def write(p: Path, rows: list[dict]) -> None:
    with open(p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.yaml").write_text(open(cfg_path).read(), newline="\n")
    r = real(cfg)
    write(out / "e7_real.csv", r)
    for x in r:
        print(x)
    s = synthetic(cfg)
    write(out / "e7_synthetic_per_seed.csv", s)
    agg = {}
    for x in s:
        agg.setdefault((x["graph"], x["k"], x["setting"]), []).append(x)
    summ = []
    for (g, k, name), xs in agg.items():
        d = dict(graph=g, k=k, setting=name, n_seeds=len(xs), param_mean=round(float(np.mean([x["param"] for x in xs])), 6))
        for a in ("AP", "MR", "recall", "fp"):
            v = np.array([x[a] for x in xs], float)
            d[f"{a}_mean"], d[f"{a}_std"] = round(float(v.mean()), 3), round(float(v.std(ddof=1)), 3)
        summ.append(d)
    write(out / "e7_synthetic.csv", summ)
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1])
