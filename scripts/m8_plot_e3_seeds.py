"""M8 fix 2: summary and figure for E3 with several noise seeds, from saved results only.

Usage: python scripts/m8_plot_e3_seeds.py results/m8/e3_seeds
Reads <dir>/seed_<i>/e3_summary.csv (written by scripts/m5_e3_noise.py with a `seeds` config) and writes
  <dir>/e3s_per_seed.csv  every (seed, k, set_label, variant) row, with op_precision added
  <dir>/e3s_summary.csv   mean, std (ddof=1), min, max over seeds of AP, MR, op_tp, op_fp, op_recall, op_precision
  <dir>/e3s_gap.csv       paired MR gap V2 - V0 and V1 - V0 per seed, then mean/std/min/max per (k, set_label)
  <dir>/fig_e3_seeds.png  MR vs k (mean +- std, place_revisit) and the per-seed V2 - V0 gap
"""
from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

METRICS = ["AP", "MR", "op_tp", "op_fp", "op_recall", "op_precision"]


def stats(x: list[float]) -> dict:
    a = np.array(x, float)
    return dict(n=len(a), mean=round(a.mean(), 4), std=round(a.std(ddof=1), 4) if len(a) > 1 else "",
                min=round(a.min(), 4), max=round(a.max(), 4))


def main(d: Path) -> None:
    rows = []
    for sd in sorted(d.glob("seed_*"), key=lambda p: int(p.name.split("_")[1])):
        f = sd / "e3_summary.csv"
        if not f.exists():
            continue
        for r in csv.DictReader(open(f)):
            tp, fp = int(r["op_tp"]), int(r["op_fp"])
            r["op_precision"] = round(100 * tp / (tp + fp), 4) if tp + fp else ""
            rows.append(dict(seed=int(sd.name.split("_")[1]), **r))
    if not rows:
        raise SystemExit(f"no seed_*/e3_summary.csv under {d}")
    with open(d / "e3s_per_seed.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    groups = defaultdict(list)
    for r in rows:
        groups[(float(r["k"]), r["set_label"], r["variant"])].append(r)
    summ = []
    for (k, sl, v), R in sorted(groups.items()):
        row = dict(k=k, set_label=sl, variant=v, n_seeds=len(R))
        for m in METRICS:
            vals = [float(r[m]) for r in R if r[m] != ""]
            if vals:
                s = stats(vals)
                row.update({f"{m}_mean": s["mean"], f"{m}_std": s["std"], f"{m}_min": s["min"], f"{m}_max": s["max"]})
        summ.append(row)
    keys = list(dict.fromkeys(k for r in summ for k in r))
    with open(d / "e3s_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator="\n", restval="")
        w.writeheader()
        w.writerows(summ)

    mr = {(int(r["seed"]), float(r["k"]), r["set_label"], r["variant"]): float(r["MR"]) for r in rows}
    gap_rows = []
    for (seed, k, sl, v) in sorted(mr):
        if v != "V0":
            continue
        g = dict(seed=seed, k=k, set_label=sl)
        for a in ("V1", "V2"):
            if (seed, k, sl, a) in mr:
                g[f"gap_{a}_minus_V0"] = round(mr[(seed, k, sl, a)] - mr[(seed, k, sl, "V0")], 4)
        gap_rows.append(g)
    agg = []
    for (k, sl) in sorted({(g["k"], g["set_label"]) for g in gap_rows}):
        G = [g for g in gap_rows if g["k"] == k and g["set_label"] == sl]
        row = dict(seed="all", k=k, set_label=sl)
        for a in ("V1", "V2"):
            s = stats([g[f"gap_{a}_minus_V0"] for g in G])
            row.update({f"gap_{a}_minus_V0": "", f"gap_{a}_mean": s["mean"], f"gap_{a}_std": s["std"],
                        f"gap_{a}_min": s["min"], f"gap_{a}_max": s["max"], "n_seeds": s["n"]})
        agg.append(row)
    keys = list(dict.fromkeys(k for r in gap_rows + agg for k in r))
    with open(d / "e3s_gap.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator="\n", restval="")
        w.writeheader()
        w.writerows(gap_rows + agg)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sl = "retrieval_posed/place_revisit"
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for v, c in (("V0", "#555555"), ("V1", "#1f77b4"), ("V2", "#d62728")):
        S = [r for r in summ if r["set_label"] == sl and r["variant"] == v]
        ks = [r["k"] for r in S]
        ax[0].errorbar(ks, [r["MR_mean"] for r in S], yerr=[r["MR_std"] or 0 for r in S], marker="o",
                       capsize=3, color=c, label=v)
    ax[0].set_xlabel("odometry noise k (m/sqrt(m), per axis)")
    ax[0].set_ylabel("MR (%), mean ± std over seeds")
    ax[0].set_title("E3, Escalator (test), place_revisit")
    ax[0].legend()
    G = [g for g in gap_rows if g["set_label"] == sl]
    ax[1].scatter([g["k"] for g in G], [g["gap_V2_minus_V0"] for g in G], color="#d62728", s=18, label="per seed")
    A = [a for a in agg if a["set_label"] == sl]
    ax[1].errorbar([a["k"] for a in A], [a["gap_V2_mean"] for a in A], yerr=[a["gap_V2_std"] or 0 for a in A],
                   color="k", marker="_", markersize=14, capsize=4, linestyle="none", label="mean ± std")
    ax[1].axhline(0, color="#999999", lw=0.8)
    ax[1].set_xlabel("odometry noise k (m/sqrt(m), per axis)")
    ax[1].set_ylabel("MR(V2) − MR(V0), points")
    ax[1].set_title("Paired gap V2 − V0")
    ax[1].legend()
    fig.tight_layout()
    fig.savefig(d / "fig_e3_seeds.png", dpi=150)
    print("wrote", d / "e3s_summary.csv", d / "e3s_gap.csv", d / "fig_e3_seeds.png")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
