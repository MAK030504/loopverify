"""M5 / E2 figure: precision-recall per variant on Escalator, from saved results only.

Usage: python scripts/m5_plot_e2.py results/m5/e2   -> <dir>/fig_e2_escalator_pr.png
Markers: each variant's operating point with the parameters tuned on Warehouse (tuning.yaml).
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
summ = yaml.safe_load(open(d / "summary.yaml"))
colors = {"V0": "#444444", "V1": "#1f5fa8", "V2": "#b5651d", "V3": "#2e8b57", "V2+V3": "#8b2e6b"}
panels = [("place", "label: place (same-pass matches count as false)"),
          ("place_revisit", "label: place, same-pass matches left out")]
fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.4), sharey=True)
for ax, (lab, title) in zip(axes, panels):
    s = summ[f"retrieval_posed/{lab}"]
    for var, col in colors.items():
        c = [r for r in rows if r["label"] == lab and r["variant"] == var]
        if not c:
            continue
        rec = np.array([float(r["recall"]) for r in c])
        prec = np.array([float(r["precision"]) for r in c])
        m = s[var]
        ax.step(rec, prec, where="post", color=col, lw=1.6,
                label=f"{var}: AP {m['AP']:.2f}, MR {m['MR']:.2f}")
        tp, fp = m["op_tp"], m["op_fp"]
        if tp + fp:
            ax.plot(m["op_recall"] / 100, tp / (tp + fp), "o", color=col, ms=7)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("recall")
    ax.set_xlim(0, 1.02)
    ax.set_ylim(0.85, 1.005)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7.5, loc="lower left")
axes[0].set_ylabel("precision")
fig.suptitle("E2, Escalator (test), posed retrieval-stage candidates, 2 m / 30 deg. "
             "Dots: operating points tuned on Warehouse", fontsize=10)
fig.tight_layout()
out = d / "fig_e2_escalator_pr.png"
fig.savefig(out, dpi=150)
print(out)
