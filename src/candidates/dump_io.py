"""Read loop-candidate dumps written by the patched ORB-SLAM2
(env/patches/0002-loopverify-candidate-dump.patch) and turn them into a
candidate table: one row per candidate with poses, ROVER score, path length
and ground-truth label.

Dump layout (LOOPVERIFY_DUMP_DIR):
  candidates.csv   event, cur_kf_id, cur_t, loop_kf_id, loop_t, n_sim3_inliers,
                   n_total_matches, s, r00..r22, t0..t2   (S_cm: loop cam -> current cam)
  traj_<event>.txt kf_id t tx ty tz qx qy qz qw  (Twc of every keyframe at that moment)
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from datasets.trajectory import Trajectory
from geometry.se3 import from_pq, inv
from labels.gt_labeller import Tolerance

TABLE_FIELDS = [
    "event", "cur_kf_id", "loop_kf_id", "cur_t", "loop_t", "n_kf_snapshot",
    "n_sim3_inliers", "n_total_matches", "passes_gv40", "sim3_scale",
    "path_len_m", "n_kf_between", "rover_score", "rover_converged", "rover_pgo_iters",
    "gt_dist_m", "gt_angle_deg", "gt_dt_s", "gt_label", "gt_matched",
]


@dataclass
class Candidate:
    event: int
    cur_kf_id: int
    cur_t: float
    loop_kf_id: int
    loop_t: float
    n_sim3_inliers: int
    n_total_matches: int
    S_cm_scale: float
    T_cm: np.ndarray                 # 4x4, loop camera -> current camera (rotation, translation)
    kf_ids: np.ndarray = field(repr=False)   # snapshot keyframe ids, sorted
    kf_t: np.ndarray = field(repr=False)
    X: np.ndarray = field(repr=False)        # (N,4,4) Twc

    @property
    def i_cur(self) -> int:
        return int(np.searchsorted(self.kf_ids, self.cur_kf_id))

    @property
    def j_loop(self) -> int:
        return int(np.searchsorted(self.kf_ids, self.loop_kf_id))

    @property
    def T_loop_cur(self) -> np.ndarray:
        """Measured X_loop^-1 X_cur (camera-to-world convention): inverse of T_cm."""
        return inv(self.T_cm)


def load_dump(dump_dir: str | Path) -> list[Candidate]:
    d = Path(dump_dir)
    path = d / "candidates.csv"
    if not path.exists():
        return []
    out = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            ev = int(row["event"])
            snap = np.loadtxt(d / f"traj_{ev:05d}.txt", comments="#", ndmin=2)
            order = np.argsort(snap[:, 0])
            snap = snap[order]
            T = np.eye(4)
            T[:3, :3] = np.array([float(row[f"r{r}{c}"]) for r in range(3) for c in range(3)]).reshape(3, 3)
            T[:3, 3] = [float(row["t0"]), float(row["t1"]), float(row["t2"])]
            c = Candidate(ev, int(row["cur_kf_id"]), float(row["cur_t"]), int(row["loop_kf_id"]),
                          float(row["loop_t"]), int(row["n_sim3_inliers"]), int(row["n_total_matches"]),
                          float(row["s"]), T, snap[:, 0].astype(int), snap[:, 1], from_pq(snap[:, 2:5], snap[:, 5:9]))
            for kid in (c.cur_kf_id, c.loop_kf_id):
                if kid not in set(c.kf_ids.tolist()):
                    raise ValueError(f"event {ev}: keyframe {kid} missing from its snapshot")
            out.append(c)
    return out


def gt_at(gt: Trajectory, t: float, max_dt: float = 0.02) -> int | None:
    """Index of the GT pose nearest to time t, or None if none within max_dt seconds."""
    k = int(np.searchsorted(gt.t, t))
    best = min((c for c in (k - 1, k) if 0 <= c < len(gt)), key=lambda c: abs(gt.t[c] - t))
    return best if abs(gt.t[best] - t) <= max_dt else None


def candidate_row(c: Candidate, gt: Trajectory | None, tol: Tolerance | None, score_fn,
                  gt_max_dt: float = 0.02) -> dict:
    i, j = c.i_cur, c.j_loop
    lo, hi = min(i, j), max(i, j)
    P = c.X[:, :3, 3]
    path_len = float(np.sum(np.linalg.norm(np.diff(P[lo:hi + 1], axis=0), axis=1)))
    sc = score_fn(c)
    row = dict(event=c.event, cur_kf_id=c.cur_kf_id, loop_kf_id=c.loop_kf_id, cur_t=c.cur_t, loop_t=c.loop_t,
               n_kf_snapshot=len(c.kf_ids), n_sim3_inliers=c.n_sim3_inliers, n_total_matches=c.n_total_matches,
               passes_gv40=int(c.n_total_matches >= 40), sim3_scale=c.S_cm_scale,
               path_len_m=path_len, n_kf_between=hi - lo,
               rover_score=sc.score, rover_converged=int(sc.converged), rover_pgo_iters=sc.pgo.iterations,
               gt_dist_m="", gt_angle_deg="", gt_dt_s="", gt_label="", gt_matched=0)
    if gt is not None and tol is not None:
        a, b = gt_at(gt, c.loop_t, gt_max_dt), gt_at(gt, c.cur_t, gt_max_dt)
        if a is not None and b is not None:
            from labels.gt_labeller import label_pairs, pair_errors
            dp, da, dt = pair_errors(gt, [a], [b])
            row.update(gt_dist_m=float(dp[0]), gt_angle_deg=float(da[0]), gt_dt_s=float(dt[0]),
                       gt_label=int(label_pairs(gt, [a], [b], tol)[0]), gt_matched=1)
    return row


def write_table(rows: list[dict], path: str | Path) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=TABLE_FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def read_table(path: str | Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))
