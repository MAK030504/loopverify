"""M8 figures from saved results only.

fig_e4_repeat.png: Escalator ATE (common frames) of every E4 repeat run, per variant, grouped by
whether the variant applies loops. fig_e2c.png: Escalator operating point and ranking of V2 by
tuning source (E2 Warehouse, E2b Warehouse + injected, E2c building_day) against ROVER, at the
validation-chosen label (2 m / 45 deg, revisit gap).

Usage: python scripts/m8_plot_figs.py
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE = "#257de0", "#f47230"
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK, "axes.edgecolor": GRID, "font.family": "DejaVu Sans"})


def rows(p):
    return list(csv.DictReader(open(ROOT / p, newline="")))


def fig_e4():
    R = [r for r in rows("results/m8/e4_repeat/e4r_runs.csv") if r["sequence"] == "escalator"]
    order = ["none", "V1", "V2", "V0", "V3", "V2+V3"]
    applies = {"none", "V1", "V2"}
    names = {"none": "no verifier", "V0": "V0 (ROVER)", "V1": "V1", "V2": "V2", "V3": "V3", "V2+V3": "V2+V3"}
    fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=200)
    for k, v in enumerate(order):
        x = np.array([float(r["ate_rmse_common_m"]) for r in R if r["variant"] == v])
        loops = [int(r["loops_applied"]) for r in R if r["variant"] == v]
        c = BLUE if v in applies else ORANGE
        y = len(order) - 1 - k
        ax.scatter(x, np.full(len(x), y), s=42, color=c, edgecolor="white", linewidth=1.5, zorder=3)
        ax.plot([x.mean()] * 2, [y - 0.28, y + 0.28], color=INK, linewidth=2, zorder=4)
        lp = "no loops" if max(loops) == 0 else f"loops {min(loops)}–{max(loops)}"
        ax.text(4.62, y, f"{x.mean():.2f} m  ·  {lp}", va="center", fontsize=9, color=INK2)
    ax.set_yticks(range(len(order)), [names[v] for v in reversed(order)])
    ax.set_xlim(3.8, 4.95)
    ax.set_xlabel("ATE RMSE on the 8,104 frames all runs tracked (m)")
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.tick_params(axis="y", length=0)
    h = [plt.Line2D([], [], marker="o", ls="", color=BLUE, markersize=7, label="applies true loops"),
         plt.Line2D([], [], marker="o", ls="", color=ORANGE, markersize=7, label="rejects (almost) all loops"),
         plt.Line2D([], [], color=INK, linewidth=2, label="mean of 5 runs")]
    ax.legend(handles=h, loc="upper left", bbox_to_anchor=(0, 1.17), ncol=3, frameon=False, fontsize=9)
    ax.set_title("E4, Escalator, 5 runs each: closing true loops makes ATE slightly worse\n"
                 "(applies vs rejects: 4.33 vs 4.05 m, Mann-Whitney p = 1.6e-5, 15 vs 15 runs)",
                 fontsize=10, loc="left", pad=30)
    fig.tight_layout()
    out = ROOT / "results/m8/e4_repeat/fig_e4_repeat.png"
    fig.savefig(out, facecolor="white")
    print("wrote", out)


def pick(path, variant, prefix=""):
    for r in rows(path):
        lab = r.get("label")
        if lab == "place_revisit" and float(r["dist_tol_m"]) == 2.0 and float(r["angle_tol_deg"]) == 45.0 \
                and r["variant"] == variant and r.get("candidate_set", "retrieval_posed") == "retrieval_posed" \
                and r.get("d_far_m", "10.0") in ("10.0", "10"):
            return r
    raise KeyError((path, variant))


def fig_e2c():
    cases = [("ROVER, fixed τ = 0.5 (untuned)", "results/m5/e2/metrics.csv", "V0"),
             ("V2 tuned on Warehouse (E2)", "results/m5/e2/metrics.csv", "V2"),
             ("V2 tuned on Warehouse + injected\nfalse loops (E2b)", "results/m8/e2b/dfar_10/metrics.csv", "V2"),
             ("V2 tuned on building_day (E2c)", "results/m8/e2c/metrics.csv", "V2")]
    R = [pick(p, v) for _, p, v in cases]
    rec = [100 * int(r["op_tp"]) / int(r["n_pos"]) for r in R]
    fp = [int(r["op_fp"]) for r in R]
    mr = [100 * float(r["MR"]) for r in R]
    n_neg = int(R[0]["n_neg"])
    fig, axs = plt.subplots(1, 3, figsize=(10, 3.4), dpi=200, sharey=True)
    y = np.arange(len(cases))[::-1]
    panels = [(rec, "true loops accepted (%)", 100, "{:.0f}%"),
              (fp, f"false loops accepted (of {n_neg})", n_neg, "{:d}"),
              (mr, "ranking: max recall at\nprecision 1 (%)", 100, "{:.1f}%")]
    for ax, (vals, title, xmax, fmt) in zip(axs, panels):
        ax.barh(y, vals, height=0.55, color=BLUE, zorder=3)
        for yy, v in zip(y, vals):
            ax.text(v + xmax * 0.02, yy, fmt.format(v), va="center", fontsize=9, color=INK)
        ax.set_xlim(0, xmax * 1.22)
        ax.set_title(title, fontsize=10, loc="left", color=INK)
        ax.grid(axis="x", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.tick_params(axis="y", length=0)
        ax.set_xticks([])
    axs[0].set_yticks(y, [c[0] for c in cases])
    fig.suptitle("Escalator test, 980 true / 109 false loops (label 2 m / 45°, chosen on building_day).\n"
                 "V2 always ranks better, but no tuning source gives it a better operating point than ROVER's",
                 fontsize=10, x=0.01, ha="left")
    fig.tight_layout()
    out = ROOT / "results/m8/e2c/fig_e2c.png"
    fig.savefig(out, facecolor="white")
    print("wrote", out)


if __name__ == "__main__":
    fig_e4()
    fig_e2c()
