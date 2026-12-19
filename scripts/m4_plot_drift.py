"""M4 figure: drift versus path length with the fitted models, from saved results only.

Usage: python scripts/m4_plot_drift.py results/m4/drift_warehouse
Writes <dir>/fig_drift_vs_path_length.png.
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from uncertainty.drift import DriftModel  # noqa: E402

d = Path(sys.argv[1])
b = list(csv.DictReader(open(d / "bins.csv")))
fitres = yaml.safe_load(open(d / "fit.yaml"))
L = np.array([float(r["L_center_m"]) for r in b])
used = np.array([r["used_in_fit"] == "1" for r in b])
series = [("rms_trans_m", "translation_m", "RMS translation drift (m)", 1.0),
          ("rms_rot_deg", "rotation_deg", "RMS rotation drift (deg)", 1.0)]
names = {"sqrt": "V1: d0 sqrt(L)", "linear": "linear: c L", "power": "V2a: a L^b"}
colors = {"sqrt": "#1f5fa8", "linear": "#888888", "power": "#b5651d"}
Lf = np.geomspace(L.min(), L.max(), 200)
fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
for ax, (col, key, ylabel, _) in zip(axes, series):
    y = np.array([float(r[col]) for r in b])
    ax.loglog(L[used], y[used], "ko", ms=4, label="Warehouse robot1, per-bin RMS")
    for kind, p in fitres[key].items():
        m = DriftModel.from_dict(p)
        extra = f", b = {m.b:.2f}" if kind == "power" else ""
        ax.loglog(Lf, m.sigma(Lf), color=colors[kind], lw=1.6,
                  label=f"{names[kind]}{extra} (log-RMSE {p['log_rmse']:.2f})")
    ax.set_xlabel("path length L between keyframes (m, estimated)")
    ax.set_ylabel(ylabel)
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=7.5, loc="upper left")
fig.suptitle(f"Odometry drift vs path length, stereo ORB-SLAM2 VO on Warehouse robot1 "
             f"({fitres['n_pairs']:,} keyframe pairs)", fontsize=10.5)
fig.tight_layout()
out = d / "fig_drift_vs_path_length.png"
fig.savefig(out, dpi=150)
print(out)
