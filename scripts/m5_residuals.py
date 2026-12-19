"""M5: loop residual r = Log(inv(T_odom) T_loop) per posed retrieval-stage candidate (for V3).

Usage: python scripts/m5_residuals.py <dump_dir> <out_csv>
T_odom = X_cur^-1 X_cand from the keyframe trajectory at the candidate's attempt (replayed from
kf_pose_log.csv), T_loop = the PnP pose T_cm (candidate camera -> current camera). Also writes the
estimated path length L from the same snapshot, so it matches path_len_m in the M2 tables.
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots  # noqa: E402
from geometry.se3 import inv  # noqa: E402
from verifiers.adaptive import residual  # noqa: E402

dump, out = Path(sys.argv[1]), Path(sys.argv[2])
cands = load_retrieval_candidates(dump)
rows, seen = [], 0
for snap in replay_snapshots(dump):
    cs = [c for c in cands.get(snap.attempt_kf_id, []) if c.pose_ok]
    if not cs:
        continue
    P = snap.X[:, :3, 3]
    for c in cs:
        i, j = snap.index(c.cur_kf_id), snap.index(c.cand_kf_id)
        lo, hi = min(i, j), max(i, j)
        L = float(np.sum(np.linalg.norm(np.diff(P[lo:hi + 1], axis=0), axis=1)))
        r = residual((inv(snap.X[i]) @ snap.X[j])[None], c.T_cm[None])[0]
        rows.append([c.cur_kf_id, c.cand_kf_id, f"{L:.9g}", *[f"{v:.9g}" for v in r]])
        seen += 1
n_posed = sum(c.pose_ok for v in cands.values() for c in v)
if seen != n_posed:
    raise SystemExit(f"{n_posed - seen} posed candidates had no snapshot")
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["cur_kf_id", "cand_kf_id", "path_len_m", "r_tx", "r_ty", "r_tz", "r_rx", "r_ry", "r_rz"])
    w.writerows(rows)
print(out, len(rows))
