"""Read the retrieval-stage candidate dump (LOG.md M2.9) written by the patched ORB-SLAM2.

Dump layout (LOOPVERIFY_DUMP_DIR):
  retrieval_candidates.csv  one row per consistent DBoW2 candidate of each ComputeSim3 call:
      cur_kf_id, cur_t, cand_kf_id, cand_t, n_bow_matches, n_bf_matches, n_pnp_inliers, pose_ok,
      r00..r22, t0..t2   (T_cm: candidate camera -> current camera, from PnP RANSAC; identity if
                          pose_ok == 0)
  retrieval_selftest.csv    same columns; positive control against the best covisible keyframe
  kf_pose_log.csv           attempt_kf_id, kf_id, t, bad, tx ty tz qx qy qz qw (Twc)
      Written at each ComputeSim3 call (attempt) before the candidate rows of that call: every
      keyframe whose pose changed since it was last logged, and keyframes that became bad.
      Replaying the rows in file order up to the end of an attempt's block gives the exact
      keyframe trajectory the loop-closing thread saw at that attempt.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import numpy as np

from geometry.se3 import from_pq, inv


@dataclass
class RetrievalCandidate:
    cur_kf_id: int
    cur_t: float
    cand_kf_id: int
    cand_t: float
    n_bow_matches: int
    n_bf_matches: int
    n_pnp_inliers: int
    pose_ok: bool
    T_cm: np.ndarray   # 4x4, candidate camera -> current camera

    @property
    def T_loop_cur(self) -> np.ndarray:
        """Measured X_cand^-1 X_cur (camera-to-world convention): inverse of T_cm."""
        return inv(self.T_cm)


@dataclass
class Snapshot:
    attempt_kf_id: int
    kf_ids: np.ndarray   # sorted keyframe ids (non-bad at that attempt)
    kf_t: np.ndarray
    X: np.ndarray        # (N,4,4) Twc

    def index(self, kf_id: int) -> int:
        k = int(np.searchsorted(self.kf_ids, kf_id))
        if k >= len(self.kf_ids) or self.kf_ids[k] != kf_id:
            raise KeyError(f"keyframe {kf_id} not in the snapshot of attempt {self.attempt_kf_id}")
        return k


def load_retrieval_candidates(dump_dir: str | Path, file: str = "retrieval_candidates.csv"
                              ) -> dict[int, list[RetrievalCandidate]]:
    """Candidates grouped by the attempt (current keyframe id), in file order.

    file="retrieval_selftest.csv" reads the positive control instead: the same matching and PnP
    against the current keyframe's best covisible keyframe (n_bow_matches = -1).
    """
    out: dict[int, list[RetrievalCandidate]] = {}
    path = Path(dump_dir) / file
    if not path.exists():
        return out
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            T = np.eye(4)
            T[:3, :3] = np.array([float(row[f"r{r}{c}"]) for r in range(3) for c in range(3)]).reshape(3, 3)
            T[:3, 3] = [float(row["t0"]), float(row["t1"]), float(row["t2"])]
            c = RetrievalCandidate(int(row["cur_kf_id"]), float(row["cur_t"]), int(row["cand_kf_id"]),
                                   float(row["cand_t"]), int(row["n_bow_matches"]), int(row["n_bf_matches"]),
                                   int(row["n_pnp_inliers"]), row["pose_ok"] == "1", T)
            out.setdefault(c.cur_kf_id, []).append(c)
    return out


def replay_snapshots(dump_dir: str | Path) -> Iterator[Snapshot]:
    """Yield the keyframe trajectory as it was at each loop-detection attempt, in order.

    kf_pose_log.csv holds, per attempt, only the keyframes whose pose changed (or that became
    bad) since the previous attempt. An attempt with no changes writes no rows: this happens
    when the loop-closing thread lags behind tracking. Its trajectory is the previous one, so
    when attempts.csv exists, one snapshot is yielded for every attempt listed there (LOG M2.12).
    Without attempts.csv, only attempts that have rows are yielded.
    """
    dump_dir = Path(dump_dir)
    path = dump_dir / "kf_pose_log.csv"
    poses: dict[int, tuple[float, np.ndarray]] = {}

    def snap(attempt: int) -> Snapshot:
        ids = np.array(sorted(poses), dtype=int)
        t = np.array([poses[k][0] for k in ids])
        P = np.array([poses[k][1] for k in ids]).reshape(-1, 7)
        return Snapshot(attempt, ids, t, from_pq(P[:, :3], P[:, 3:7]))

    def apply(row) -> None:
        k = int(row["kf_id"])
        if row["bad"] == "1":
            poses.pop(k, None)
        else:
            poses[k] = (float(row["t"]), np.array([float(row[n]) for n in
                                                   ("tx", "ty", "tz", "qx", "qy", "qz", "qw")]))

    # Group the log rows by attempt, keeping file order.
    blocks: list[tuple[int, list[dict]]] = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            a = int(row["attempt_kf_id"])
            if not blocks or blocks[-1][0] != a:
                blocks.append((a, []))
            blocks[-1][1].append(row)

    att_path = dump_dir / "attempts.csv"
    if not att_path.exists():
        for a, rows in blocks:
            for row in rows:
                apply(row)
            yield snap(a)
        return

    with open(att_path, newline="") as f:
        order = [int(r["cur_kf_id"]) for r in csv.DictReader(f)]
    b = 0
    for a in order:
        if b < len(blocks) and blocks[b][0] == a:
            for row in blocks[b][1]:
                apply(row)
            b += 1
        if poses:
            yield snap(a)
    if b != len(blocks):
        raise ValueError(f"kf_pose_log.csv attempt {blocks[b][0]} is not in attempts.csv order")
