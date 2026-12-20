"""Synthetic loop candidates on pose-graph benchmarks with ground truth (M7 / E6, E7; LOG M7).

Sources (SLAM++ data folder, ground-truth subfolder; LOG V10, M7.1):
  sphere2500_groundtruth_solution.txt       2500 lines: x y z + axis-angle rotation (Twc)
  sphere2500_groundtruth.txt                noise-free EDGE3 i j x y z roll pitch yaw (extrinsic xyz)
  manhattanOlson3500_groundtruth_solution.txt  3500 lines: x y theta (2D, lifted to SE(3), z = 0)
  manhattanOlson3500_groundtruth.txt        noise-free EDGE2 i j dx dy dtheta
The conventions were checked by composing consecutive ground-truth poses against the noise-free
edges (agreement 1e-6, the print precision).

Candidates (D17, user decision):
  true   the dataset's own loop edges (cur - loop >= min_gap), measured as G_c^-1 G_l Exp(nu),
         nu ~ N(0, diag(sigma_t^2 I3, sigma_r^2 I3))
  false  a random pair (cur - loop >= min_gap) whose ground-truth separation exceeds d_far, given
         the measurement of a randomly chosen true loop (same offset distribution: perceptual
         aliasing). Fresh measurement noise is drawn for every false candidate.
All draws come from numpy generators seeded by (seed, purpose tag), so a set is reproducible.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from geometry.se3 import inv, se3_exp

TAG_TRUE, TAG_FALSE, TAG_NOISE = 1, 2, 3


def load_sphere_gt(solution: Path) -> np.ndarray:
    s = np.loadtxt(solution)
    G = np.tile(np.eye(4), (len(s), 1, 1))
    G[:, :3, 3] = s[:, :3]
    G[:, :3, :3] = Rotation.from_rotvec(s[:, 3:6]).as_matrix()
    return G


def load_manhattan_gt(solution: Path) -> np.ndarray:
    s = np.loadtxt(solution)
    G = np.tile(np.eye(4), (len(s), 1, 1))
    G[:, 0, 3], G[:, 1, 3] = s[:, 0], s[:, 1]
    c, n = np.cos(s[:, 2]), np.sin(s[:, 2])
    G[:, 0, 0], G[:, 0, 1], G[:, 1, 0], G[:, 1, 1] = c, -n, n, c
    return G


def load_loop_pairs(edges: Path) -> np.ndarray:
    """(cur, loop) index pairs of all non-consecutive edges, cur > loop, duplicates removed."""
    out = set()
    for line in open(edges):
        p = line.split()
        if p and p[0] in ("EDGE2", "EDGE3"):
            a, b = int(p[1]), int(p[2])
            if abs(a - b) != 1:
                out.add((max(a, b), min(a, b)))
    return np.array(sorted(out), dtype=int).reshape(-1, 2)


def path_length_along(X: np.ndarray) -> np.ndarray:
    """Cumulative path length along the positions of X (N,4,4)."""
    d = np.linalg.norm(np.diff(X[:, :3, 3], axis=0), axis=1)
    return np.r_[0.0, np.cumsum(d)]


@dataclass
class CandidateSet:
    cur: np.ndarray       # (M,) current pose index
    loop: np.ndarray      # (M,) loop pose index, loop < cur
    Z: np.ndarray         # (M,4,4) measured T_cm = pose of loop camera in current camera
    label: np.ndarray     # (M,) True for a true loop


def _meas_noise(g: np.random.Generator, n: int, sigma_t: float, sigma_r: float) -> np.ndarray:
    z = g.standard_normal((n, 6))
    return np.stack([se3_exp(np.r_[sigma_t * v[:3], sigma_r * v[3:]]) for v in z])


def make_candidates(G: np.ndarray, loops: np.ndarray, n_true: int, n_false: int, min_gap: int,
                    d_far: float, sigma_t: float, sigma_r: float, seed: int) -> CandidateSet:
    loops = loops[(loops[:, 0] - loops[:, 1]) >= min_gap]
    if len(loops) < n_true:
        raise ValueError(f"only {len(loops)} loops with gap >= {min_gap}, need {n_true}")
    gt_ = np.random.default_rng([seed, TAG_TRUE])
    tl = loops[gt_.choice(len(loops), n_true, replace=False)]
    gn = np.random.default_rng([seed, TAG_NOISE])
    Zt = inv(G[tl[:, 0]]) @ G[tl[:, 1]] @ _meas_noise(gn, n_true, sigma_t, sigma_r)

    gf = np.random.default_rng([seed, TAG_FALSE])
    n = len(G)
    fc, fl, src = [], [], []
    tries = 0
    while len(fc) < n_false:
        tries += 1
        if tries > 1000 * n_false:
            raise RuntimeError("could not draw enough far-apart pairs")
        c = int(gf.integers(min_gap, n))
        l = int(gf.integers(0, c - min_gap + 1))
        if np.linalg.norm(G[c, :3, 3] - G[l, :3, 3]) <= d_far:
            continue
        fc.append(c)
        fl.append(l)
        src.append(int(gf.integers(0, len(loops))))
    fc, fl, src = np.array(fc), np.array(fl), np.array(src)
    Zf = inv(G[loops[src, 0]]) @ G[loops[src, 1]] @ _meas_noise(gn, n_false, sigma_t, sigma_r)
    return CandidateSet(cur=np.r_[tl[:, 0], fc], loop=np.r_[tl[:, 1], fl], Z=np.concatenate([Zt, Zf]),
                        label=np.r_[np.ones(n_true, bool), np.zeros(n_false, bool)])


def write_trajectory(path: Path, X: np.ndarray) -> None:
    with open(path, "w", newline="\n") as f:
        for T in X:
            f.write(" ".join(f"{v:.17g}" for v in T[:3].ravel()) + "\n")


def write_candidates(path: Path, cs: CandidateSet) -> None:
    with open(path, "w", newline="\n") as f:
        for k in range(len(cs.cur)):
            f.write(f"{k} {cs.cur[k]} {cs.loop[k]} " + " ".join(f"{v:.17g}" for v in cs.Z[k].ravel()) + "\n")
