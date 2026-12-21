"""M8 fix 5 (synthetic part): V3 with a loop-measurement noise term, on the E6 pose graphs.

V3 tested r = Log(inv(T_odom) T_loop) against Sigma_drift(L) only, which has no term for the noise
of the loop measurement itself; at low drift it rejected most true loops (LOG M7.3). Here
Sigma = Sigma_drift(L) + Sigma_meas, where Sigma_meas = diag of the per-axis mean squared error
Log(inv(G_cur^-1 G_loop) Z) of the TRUE loop measurements of the VALIDATION seeds against ground
truth (zero-mean assumption). Two operating points: V3m (p = chi2_p, not tuned, as V3) and
V3m-tuned (D13: margin x the smallest Mahalanobis value of a validation false loop). V2+V3m
requires V2 (E6 thresholds) and V3m. Test seeds only for reporting; same 100 true + 100 false
main setting as E6, same-graph tuning.

Usage: python scripts/m8_v3_meas.py configs/m7/e6.yaml results/m8/v3_meas
Writes <out>/{v3m_tuning.csv, v3m_per_seed.csv, v3m_summary.csv}.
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
from geometry.se3 import inv, se3_log  # noqa: E402
from m7_e6 import conf_for, fit_drift, load_graph, load_set, set_dir, subset, tune, write  # noqa: E402
from uncertainty.drift import covariance  # noqa: E402
from verifiers.adaptive import chi2_limit, mahalanobis  # noqa: E402


def meas_errors(cfg, graph, k, seed, G) -> np.ndarray:
    """Per-candidate Log(inv(G_cur^-1 G_loop) Z) for the candidates of one set (rows in id order)."""
    out = []
    for line in open(set_dir(cfg, graph, k, seed) / "cands.txt"):
        p = line.split()
        i, j = int(p[1]), int(p[2])
        Z = np.array([float(x) for x in p[3:19]]).reshape(4, 4)
        out.append(se3_log(inv(inv(G[i]) @ G[j]) @ Z))
    return np.array(out)


def mahal_meas(S, trans, rot, Sm) -> np.ndarray:
    return np.array([mahalanobis(S["r"][q][None], covariance(S["L"][q], trans, rot) + Sm)[0]
                     for q in range(len(S["L"]))])


def main(cfg_path: str, out: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / out
    out.mkdir(parents=True, exist_ok=True)
    npool, nf = int(cfg["candidates"]["n_false_pool"]), int(cfg["main_false_count"])
    p, mg = float(cfg["chi2_p"]), float(cfg["tuning_margin"])
    tun, rows = [], []
    for graph in cfg["graphs"]:
        G, _ = load_graph(cfg, graph)
        for k in cfg["levels"]:
            drift = fit_drift(cfg, graph, k)
            tr, ro = drift["power"]["trans"], drift["power"]["rot"]
            # Sigma_meas from the validation seeds' true loops (the measurements do not depend on k)
            E = []
            for s in cfg["seeds"]["validation"]:
                lab = load_set(cfg, graph, k, s)["label"]
                E.append(meas_errors(cfg, graph, k, s, G)[lab])
            E = np.concatenate(E)
            Sm = np.diag(np.mean(E ** 2, axis=0))
            Sv = [subset(load_set(cfg, graph, k, s), nf, npool) for s in cfg["seeds"]["validation"]]
            Sv = {key: np.concatenate([x[key] for x in Sv]) for key in Sv[0]}
            thr = tune(cfg, Sv, drift)
            mv = mahal_meas(Sv, tr, ro, Sm)
            wrong = ~Sv["label"] & np.isfinite(mv)
            lim_t = float(mg * mv[wrong].min())
            tun.append(dict(graph=graph, k=k, sigma_meas_t_m=float(np.sqrt(np.mean(np.diag(Sm)[:3]))),
                            sigma_meas_r_rad=float(np.sqrt(np.mean(np.diag(Sm)[3:]))), n_true_val=len(E),
                            chi2_limit=chi2_limit(p), v3m_tuned_limit=lim_t,
                            v3m_val_true_accept_at_chi2=float(np.mean(mv[Sv["label"]] <= chi2_limit(p)))))
            for seed in cfg["seeds"]["test"]:
                S = subset(load_set(cfg, graph, k, seed), nf, npool)
                y = S["label"]
                c = conf_for(cfg, S, drift)
                m = mahal_meas(S, tr, ro, Sm)
                cm = -m
                res = {"V3": (c["V3"], thr["V3"]), "V3m": (cm, -chi2_limit(p)), "V3m-tuned": (cm, -lim_t),
                       "V2": (c["V2"], thr["V2"]), "V0-tuned": (c["V0-tuned"], thr["V0-tuned"])}
                a2 = c["V2"] >= thr["V2"]
                for v, (cc, t) in res.items():
                    op = at_threshold(cc, y, t)
                    rows.append(dict(graph=graph, k=k, seed=seed, variant=v,
                                     AP=round(100 * average_precision(cc, y), 3),
                                     MR=round(100 * max_recall_at_full_precision(cc, y), 3),
                                     tp=op["tp"], fp=op["fp"], recall=round(op["recall"], 4)))
                for v, lim in (("V2+V3m", chi2_limit(p)), ("V2+V3m-tuned", lim_t)):
                    acc = a2 & (m <= lim)
                    rows.append(dict(graph=graph, k=k, seed=seed, variant=v, AP="", MR="",
                                     tp=int((acc & y).sum()), fp=int((acc & ~y).sum()),
                                     recall=round(float((acc & y).sum() / y.sum()), 4)))
            print(f"{graph} k={k}: sigma_meas t {tun[-1]['sigma_meas_t_m']:.4f} m, r {tun[-1]['sigma_meas_r_rad']:.4f} rad",
                  flush=True)
    write(out / "v3m_tuning.csv", tun)
    write(out / "v3m_per_seed.csv", rows)
    agg = {}
    for r in rows:
        agg.setdefault((r["graph"], r["k"], r["variant"]), []).append(r)
    summ = []
    for (g, k, v), rs in agg.items():
        d = dict(graph=g, k=k, variant=v, n_seeds=len(rs))
        for a in ("AP", "MR", "tp", "fp", "recall"):
            x = np.array([r[a] for r in rs if r[a] != ""], float)
            d[f"{a}_mean"] = round(float(x.mean()), 3) if len(x) else ""
            d[f"{a}_std"] = round(float(x.std(ddof=1)), 3) if len(x) > 1 else ""
        summ.append(d)
    write(out / "v3m_summary.csv", summ)
    for d in summ:
        print(f"{d['graph']:9s} k={d['k']:<5} {d['variant']:13s} AP {d['AP_mean']!s:>7} MR {d['MR_mean']!s:>7} "
              f"recall {d['recall_mean']:.3f} FP {d['fp_mean']}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
