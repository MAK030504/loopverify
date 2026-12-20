"""M7: E6 figure from results/m7/e6/e6_summary.csv (test seeds, mean and std).

Rows: Sphere2500, Manhattan3500. Columns: MR vs drift level, recall at the tuned operating
point vs drift level (marker size ~ false positives), AP vs outlier ratio at k = 0.1.
Usage: python scripts/m7_plot_e6.py results/m7/e6
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

COL = {"V0": "#444444", "V0-tuned": "#8a8a8a", "V1": "#2b6cb0", "V2": "#c05621", "V3": "#2f855a", "V2+V3": "#805ad5"}


def main(d: str) -> None:
    d = Path(d)
    R = list(csv.DictReader(open(d / "e6_summary.csv")))
    f = lambda **kw: [r for r in R if all(r[k] == str(v) for k, v in kw.items())]
    graphs = ["sphere", "manhattan"]
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    for gi, g in enumerate(graphs):
        for v, c in COL.items():
            rs = sorted(f(graph=g, tuned_on=g, n_false=100, variant=v), key=lambda r: float(r["k"]))
            k = [float(r["k"]) for r in rs]
            ax[gi, 0].errorbar(k, [float(r["MR_mean"]) for r in rs], [float(r["MR_std"]) for r in rs],
                               color=c, marker="o", capsize=3, label=v)
            ax[gi, 1].errorbar(k, [100 * float(r["recall_mean"]) for r in rs],
                               [100 * float(r["recall_std"]) for r in rs], color=c, marker="o", capsize=3, label=v)
            for kk, r in zip(k, rs):
                if float(r["fp_mean"]) > 0:
                    ax[gi, 1].annotate(f"FP {float(r['fp_mean']):.1f}", (kk, 100 * float(r["recall_mean"])),
                                       fontsize=6, color=c, xytext=(3, 3), textcoords="offset points")
            rs = sorted(f(graph=g, tuned_on=g, k=0.1, variant=v), key=lambda r: int(r["n_false"]))
            ratio = [100 * int(r["n_false"]) / (100 + int(r["n_false"])) for r in rs]
            ax[gi, 2].errorbar(ratio, [float(r["AP_mean"]) for r in rs], [float(r["AP_std"]) for r in rs],
                               color=c, marker="o", capsize=3, label=v)
        for j, (t, yl) in enumerate([("max recall at precision 1", "MR (%)"),
                                     ("recall at tuned operating point", "recall (%)"),
                                     ("AP vs outlier ratio, k = 0.1", "AP (%)")]):
            ax[gi, j].set_title(f"{g}: {t}", fontsize=10)
            ax[gi, j].set_ylabel(yl)
            ax[gi, j].grid(alpha=0.3)
            ax[gi, j].set_xlabel("false candidates (%)" if j == 2 else "odometry noise k (m/sqrt(m))")
            if j < 2:
                ax[gi, j].set_xscale("log")
    ax[0, 0].legend(fontsize=8)
    fig.suptitle("E6, synthetic pose graphs, 100 true + 100 false (outlier panel: 100 true + 10..900 false); "
                 "tuned on validation seeds, 5 test seeds", fontsize=10)
    fig.tight_layout()
    out = d / "fig_e6.png"
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__":
    main(sys.argv[1])
