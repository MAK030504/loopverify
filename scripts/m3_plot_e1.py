"""M3 / E1 figure: precision-recall curves on Escalator from results/m3/e1/pr_curves.csv.

Usage: python scripts/m3_plot_e1.py results/m3/e1
Writes <dir>/fig_e1_escalator_pr.png. Reads only saved results (no recomputation).
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

d = Path(sys.argv[1])
rows = list(csv.DictReader(open(d / "pr_curves.csv")))
summary = yaml.safe_load(open(d / "summary.yaml"))
paper = summary["escalator"]["paper"]["ROVER"]
cfg = yaml.safe_load(open(d / "config.yaml"))
tau = float(cfg["tau"])

panels = [("place", "label: place (same-pass matches count as false)"),
          ("place_revisit", "label: place, same-pass matches left out")]
styles = {"rover": dict(color="#1f5fa8", label="ROVER (ours)"),
          "gv_inliers": dict(color="#b5651d", label="PnP inlier count (ours)")}
fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True)
for ax, (lab, title) in zip(axes, panels):
    for scorer, st in styles.items():
        c = [r for r in rows if r["dataset"] == "escalator" and r["candidate_set"] == "retrieval_posed"
             and r["label"] == lab and r["scorer"] == scorer]
        rec = np.array([float(r["recall"]) for r in c])
        prec = np.array([float(r["precision"]) for r in c])
        ax.step(rec, prec, where="post", lw=1.8, **st)
        if scorer == "rover":
            thr = -np.array([float(r["threshold"]) for r in c])   # back to ROVER score
            k = np.flatnonzero(thr <= tau)
            if len(k):
                ax.plot(rec[k[-1]], prec[k[-1]], "o", color=st["color"], ms=7,
                        label=f"ROVER at tau = {tau:g} (ours)")
    ax.plot(paper["MR"] / 100, 1.0, "s", color="#444444", ms=7, label="ROVER paper: MR at precision 1")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("recall")
    ax.set_xlim(0, 1.02)
    ax.set_ylim(0.85, 1.005)
    ax.grid(alpha=0.3)
axes[0].set_ylabel("precision")
axes[1].legend(loc="lower left", fontsize=8)
fig.suptitle("E1, Escalator: retrieval-stage candidates with a PnP pose, tolerance 2 m / 30 deg", fontsize=11)
fig.tight_layout()
out = d / "fig_e1_escalator_pr.png"
fig.savefig(out, dpi=150)
print(out)
