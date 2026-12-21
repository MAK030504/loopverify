"""M4: fit drift-versus-path-length models (V1 sqrt, linear, V2a power) on validation data.

Usage: python scripts/m4_fit_drift.py configs/m4/drift_warehouse.yaml
Outputs (out_dir): bins.csv (per-bin RMS drift), fit.yaml (models and fit residuals),
config.yaml. Figure: scripts/m4_plot_drift.py.
"""
from __future__ import annotations

import csv
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.dump_io import gt_at  # noqa: E402
from candidates.retrieval_io import replay_snapshots  # noqa: E402
from datasets.trajectory import load_tum  # noqa: E402
from geometry.se3 import from_pq  # noqa: E402
from uncertainty.drift import bin_rms, fit, log_rmse, pair_indices, path_length, relative_errors  # noqa: E402

GT_TO_CAMERA = {"rx180": np.diag([1.0, -1.0, -1.0, 1.0]), None: np.eye(4)}
# FusionPortable v1 GT (body-IMU frame) -> camera orientation; same definition as m2_build_retrieval_table (LOG M8.10)
_q = [0.500292, 0.490181, -0.508467, 0.500889]   # qw, qx, qy, qz of frame_cam00 quaternion_sensor_bodyimu
_C = np.eye(4)
_C[:3, :3] = Rotation.from_quat([_q[1], _q[2], _q[3], _q[0]]).as_matrix().T
GT_TO_CAMERA["fp_bodyimu_rot"] = _C


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    if cfg["trajectory"] != "final_snapshot":
        raise NotImplementedError(cfg["trajectory"])
    snap = None
    for snap in replay_snapshots(ROOT / cfg["dump_dir"]):
        pass
    fit_trajectory(snap.X, snap.kf_t, cfg, out)


def fit_trajectory(X_all: np.ndarray, kf_t: np.ndarray, cfg: dict, out: Path) -> dict:
    """Fit the drift models for keyframe poses X_all at times kf_t; write bins.csv and fit.yaml."""
    out.mkdir(parents=True, exist_ok=True)
    gt = load_tum(ROOT / cfg["gt_path"])
    C = GT_TO_CAMERA[cfg.get("gt_to_camera")]
    idx = [gt_at(gt, t, float(cfg["gt_max_dt_s"])) for t in kf_t]
    keep = np.array([k is not None for k in idx])
    X = X_all[keep].copy()
    # Optional global scale of the estimate (LOG M8.10, D18): divided out before comparing with GT.
    X[:, :3, 3] /= float(cfg.get("est_scale", 1.0))
    gi = np.array([k for k in idx if k is not None])
    G = from_pq(gt.p[gi], gt.q[gi]) @ C
    Lp = path_length(X[:, :3, 3])
    Lg = path_length(G[:, :3, 3])

    i, j = pair_indices(len(X), int(cfg["pairs"]["stride"]), int(cfg["pairs"]["min_sep"]))
    et, er = relative_errors(X, G, i, j)
    L = Lp[j] - Lp[i]
    edges = np.geomspace(float(cfg["bins"]["first_m"]), L.max() * 1.0001, int(cfg["bins"]["n"]) + 1)
    edges = np.r_[0.0, edges]
    ct, rt, nt = bin_rms(L, et, edges)
    cr, rr, _ = bin_rms(L, er, edges)
    use = nt >= int(cfg["min_count"])

    res = {"n_keyframes": int(len(X)), "n_keyframes_without_gt": int((~keep).sum()),
           "trajectory_length_est_m": float(Lp[-1]), "trajectory_length_gt_m": float(Lg[-1]),
           "n_pairs": int(len(i)), "n_bins_used": int(use.sum()),
           "fit_range_m": [float(ct[use].min()), float(ct[use].max())],
           "translation_m": {}, "rotation_deg": {}}
    for kind in cfg["models"]:
        mt, mr = fit(ct[use], rt[use], kind), fit(cr[use], rr[use], kind)
        res["translation_m"][kind] = {**mt.to_dict(), "log_rmse": log_rmse(mt, ct[use], rt[use])}
        res["rotation_deg"][kind] = {**mr.to_dict(), "log_rmse": log_rmse(mr, cr[use], rr[use])}
    with open(out / "bins.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["L_center_m", "rms_trans_m", "rms_rot_deg", "count", "used_in_fit"])
        for a, b, c, d, u in zip(ct, rt, rr, nt, use):
            w.writerow([f"{a:.6g}", f"{b:.6g}", f"{c:.6g}", d, int(u)])
    (out / "fit.yaml").write_text(yaml.safe_dump(res, sort_keys=False), newline="\n")
    print(yaml.safe_dump(res, sort_keys=False))
    return res


if __name__ == "__main__":
    main(sys.argv[1])
