"""M7: E7 figure from results/m7/e7/e7_synthetic.csv (test seeds, mean and std).

Rows: Sphere2500, Manhattan3500. Columns: floor (power model, floor 0.5 vs 0: MR and recall at
the tuned operating point vs k), drift growth (sqrt / linear / power with floor: MR vs k),
confidence p (V3 recall and false positives vs p, one line per k).
Usage: python scripts/m7_plot_e7.py results/m7/e7
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def main(d: str) -> None:
    d = Path(d)
    R = list(csv.DictReader(open(d / "e7_synthetic.csv")))
    get = lambda g, s: sorted([r for r in R if r["graph"] == g and r["setting"] == s], key=lambda r: float(r["k"]))
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    for gi, g in enumerate(["sphere", "manhattan"]):
        a = ax[gi, 0]
        for s, c in (("scaled[power,floor=0.5]", "#c05621"), ("scaled[power,floor=0.0]", "#f6ad55")):
            rs = get(g, s)
            k = [float(r["k"]) for r in rs]
            a.errorbar(k, [float(r["MR_mean"]) for r in rs], [float(r["MR_std"]) for r in rs], color=c, marker="o",
                       capsize=3, label=f"MR, {s}")
            a.plot(k, [100 * float(r["recall_mean"]) for r in rs], color=c, ls="--", marker="s",
                   label=f"recall@op, {s}")
        a.set_title(f"{g}: floor", fontsize=10)
        a = ax[gi, 1]
        for s, c in (("scaled[sqrt,floor=0.5]", "#2b6cb0"), ("scaled[linear,floor=0.5]", "#2f855a"),
                     ("scaled[power,floor=0.5]", "#c05621"), ("scaled[linear,floor=0.0]", "#9ae6b4")):
            rs = get(g, s)
            a.errorbar([float(r["k"]) for r in rs], [float(r["MR_mean"]) for r in rs],
                       [float(r["MR_std"]) for r in rs], color=c, marker="o", capsize=3, label=s)
        a.set_title(f"{g}: drift growth (MR)", fontsize=10)
        a = ax[gi, 2]
        ps = sorted({r["setting"][5:-1] for r in R if r["setting"].startswith("V3[")}, key=float)
        for k, c in zip(["0.01", "0.03", "0.1", "0.3"], ["#bee3f8", "#63b3ed", "#3182ce", "#1a365d"]):
            rs = [[r for r in R if r["graph"] == g and r["k"] == k and r["setting"] == f"V3[p={p}]"][0] for p in ps]
            x = [-__import__("math").log10(1 - float(p)) for p in ps]
            a.plot(x, [100 * float(r["recall_mean"]) for r in rs], color=c, marker="o", label=f"recall, k={k}")
            a.plot(x, [float(r["fp_mean"]) for r in rs], color=c, marker="x", ls=":", label=f"FP per 100, k={k}")
        a.set_xticks([-__import__("math").log10(1 - float(p)) for p in ps], ps)
        a.set_title(f"{g}: V3 confidence p", fontsize=10)
        a.set_xlabel("p")
        for j in (0, 1):
            ax[gi, j].set_xscale("log")
            ax[gi, j].set_xlabel("odometry noise k (m/sqrt(m))")
            ax[gi, j].set_ylabel("%")
        for j in range(3):
            ax[gi, j].grid(alpha=0.3)
            ax[gi, j].legend(fontsize=6)
    fig.suptitle("E7 ablations, synthetic pose graphs (100 true + 100 false, tuned on validation seeds, "
                 "5 test seeds)", fontsize=10)
    fig.tight_layout()
    out = d / "fig_e7.png"
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__":
    main(sys.argv[1])
