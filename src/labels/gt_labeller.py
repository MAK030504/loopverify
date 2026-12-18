"""Ground-truth loop labelling.

A pair of poses (i, j), j > i, is a TRUE revisit when, in the ground truth,
    ||p_i - p_j|| <= dist_tol_m          and
    angle(R_i^T R_j) <= angle_tol_deg,
and the pair is not trivially adjacent in time: t_j - t_i >= min_time_gap_s.
(ROVER does not state its tolerances; LOG.md V11. Tolerances are chosen on
validation data, decision D4.)

Two uses:
- label_pairs(): label given candidate pairs (M2 onwards).
- revisit_pairs(): enumerate all GT revisit pairs on a (subsampled)
  trajectory, for the M1 spot check (decision D8).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from datasets.trajectory import Trajectory


@dataclass(frozen=True)
class Tolerance:
    dist_tol_m: float
    angle_tol_deg: float
    min_time_gap_s: float

    def __post_init__(self):
        if self.dist_tol_m < 0 or self.angle_tol_deg < 0 or self.min_time_gap_s < 0:
            raise ValueError("tolerances must be non-negative")


def _quat_angle_deg(qa: np.ndarray, qb: np.ndarray) -> np.ndarray:
    """Rotation angle (deg) of R_a^T R_b for unit quaternions (qx qy qz qw), row-wise."""
    dot = np.abs(np.sum(qa * qb, axis=-1))
    return np.degrees(2.0 * np.arccos(np.clip(dot, 0.0, 1.0)))


def pair_errors(traj: Trajectory, i: np.ndarray, j: np.ndarray):
    """Translation (m), rotation (deg) and time gap (s) between GT poses i and j."""
    i, j = np.asarray(i, dtype=int), np.asarray(j, dtype=int)
    dt = traj.t[j] - traj.t[i]
    dp = np.linalg.norm(traj.p[j] - traj.p[i], axis=-1)
    da = _quat_angle_deg(traj.q[i], traj.q[j])
    return dp, da, dt


def label_pairs(traj: Trajectory, i, j, tol: Tolerance) -> np.ndarray:
    """Boolean label for each candidate pair (indices into traj)."""
    i, j = np.asarray(i, dtype=int), np.asarray(j, dtype=int)
    if i.shape != j.shape:
        raise ValueError("i and j must have the same shape")
    if i.size == 0:
        return np.zeros(0, dtype=bool)
    lo, hi = np.minimum(i, j), np.maximum(i, j)
    dp, da, dt = pair_errors(traj, lo, hi)
    return (dp <= tol.dist_tol_m) & (da <= tol.angle_tol_deg) & (dt >= tol.min_time_gap_s)


def revisit_pairs(traj: Trajectory, tol: Tolerance, block: int = 2048) -> np.ndarray:
    """All (i, j), i < j, that are true revisits under tol. Returns an (M,2) int array."""
    n = len(traj)
    out = []
    for a in range(0, n, block):
        ia = np.arange(a, min(a + block, n))
        d = np.linalg.norm(traj.p[ia, None, :] - traj.p[None, :, :], axis=-1)
        gap = traj.t[None, :] - traj.t[ia, None]
        mask = (d <= tol.dist_tol_m) & (gap >= tol.min_time_gap_s)
        ii, jj = np.nonzero(mask)
        if ii.size:
            ii = ia[ii]
            ok = _quat_angle_deg(traj.q[ii], traj.q[jj]) <= tol.angle_tol_deg
            out.append(np.column_stack([ii[ok], jj[ok]]))
    return np.concatenate(out) if out else np.zeros((0, 2), dtype=int)


def revisit_segments(pairs: np.ndarray, traj: Trajectory, merge_gap_s: float = 5.0):
    """Group revisit pairs by the later pose's time into separate revisit episodes.

    Returns a list of (t_start_s, t_end_s, n_pairs) relative to traj.t[0].
    """
    if len(pairs) == 0:
        return []
    tj = np.sort(np.unique(traj.t[pairs[:, 1]])) - traj.t[0]
    segs, s0, prev = [], tj[0], tj[0]
    for x in tj[1:]:
        if x - prev > merge_gap_s:
            segs.append((s0, prev))
            s0 = x
        prev = x
    segs.append((s0, prev))
    rel_j = traj.t[pairs[:, 1]] - traj.t[0]
    return [(float(a), float(b), int(np.sum((rel_j >= a) & (rel_j <= b)))) for a, b in segs]
