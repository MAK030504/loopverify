"""M5 / E3 figure from results/m5/e3/e3_summary.csv (saved results only).

Usage: python scripts/m5_plot_e3.py results/m5/e3   -> <dir>/fig_e3_noise.png
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

d = Path(sys.argv[1])
rows = [r for r in csv.DictReader(open(d / "e3_summary.csv")) if r["set_label"] == "retrieval_posed/place_revisit"]
colors = {"V0": "#444444", "V1": "#1f5fa8", "V2": "#b5651d", "V3": "#2e8b57"}
fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
for var, col in colors.items():
    rr = sorted([r for r in rows if r["variant"] == var], key=lambda r: float(r["k"]))
    k = [float(r["k"]) for r in rr]
    axes[0].plot(k, [float(r["AP"]) for r in rr], "o-", color=col, label=var)
    axes[1].plot(k, [float(r["MR"]) for r in rr], "o-", color=col, label=var)
    prec = [int(r["op_tp"]) / max(int(r["op_tp"]) + int(r["op_fp"]), 1) for r in rr]
    axes[2].plot([float(r["op_recall"]) for r in rr], prec, "o-", color=col, label=var)
    for x, y, kk in zip([float(r["op_recall"]) for r in rr], prec, k):
        axes[2].annotate(f"k={kk:g}", (x, y), fontsize=6, xytext=(3, 3), textcoords="offset points")
axes[0].set(xlabel="noise level k (m/sqrt(m))", ylabel="AP (%)", title="AP")
axes[1].set(xlabel="noise level k (m/sqrt(m))", ylabel="MR (%)", title="max recall at precision 1")
axes[2].set(xlabel="recall at operating point (%)", ylabel="precision at operating point",
            title="operating points (tuned on noisy Warehouse)")
for ax in axes:
    ax.grid(alpha=0.3)
axes[0].legend(fontsize=8)
fig.suptitle("E3, Escalator (test), posed candidates, label place_revisit, 2 m / 30 deg", fontsize=10)
fig.tight_layout()
out = d / "fig_e3_noise.png"
fig.savefig(out, dpi=150)
print(out)
