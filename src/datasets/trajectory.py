"""Trajectory I/O. A trajectory is (t [s], p [N,3] metres, q [N,4] as qx qy qz qw)."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from io_utils import savetxt_lf


@dataclass
class Trajectory:
    t: np.ndarray  # (N,) seconds
    p: np.ndarray  # (N,3) positions
    q: np.ndarray  # (N,4) unit quaternions, qx qy qz qw

    def __post_init__(self):
        self.t = np.asarray(self.t, dtype=float)
        self.p = np.asarray(self.p, dtype=float).reshape(-1, 3)
        self.q = np.asarray(self.q, dtype=float).reshape(-1, 4)
        n = len(self.t)
        if len(self.p) != n or len(self.q) != n:
            raise ValueError("t, p and q must have the same length")
        if n > 1 and np.any(np.diff(self.t) <= 0):
            raise ValueError("timestamps must be strictly increasing")
        norms = np.linalg.norm(self.q, axis=1)
        if np.any(np.abs(norms - 1.0) > 1e-3):
            raise ValueError("quaternions must be unit length")
        self.q = self.q / norms[:, None]

    def __len__(self):
        return len(self.t)

    def path_length(self) -> np.ndarray:
        """Cumulative path length (m) at each pose, starting at 0."""
        steps = np.linalg.norm(np.diff(self.p, axis=0), axis=1)
        return np.concatenate([[0.0], np.cumsum(steps)])

    def subsample(self, period_s: float) -> "Trajectory":
        """Keep the first pose and then every pose at least period_s after the last kept one."""
        keep, last = [], -np.inf
        for i, ti in enumerate(self.t):
            if ti - last >= period_s - 1e-9:
                keep.append(i)
                last = ti
        k = np.array(keep)
        return Trajectory(self.t[k], self.p[k], self.q[k])


def load_tum(path: str | Path) -> Trajectory:
    """Read a TUM file: 't x y z qx qy qz qw' per line; '#' lines are comments."""
    d = np.loadtxt(path, comments="#", ndmin=2)
    if d.shape[1] != 8:
        raise ValueError(f"{path}: expected 8 columns, got {d.shape[1]}")
    return Trajectory(d[:, 0], d[:, 1:4], d[:, 4:8])


def save_tum(traj: Trajectory, path: str | Path) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    savetxt_lf(path, np.column_stack([traj.t, traj.p, traj.q]), fmt="%.9f")
