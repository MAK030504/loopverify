"""Odometry drift as a function of path length (spec 4.3, V1 and V2a).

Drift between keyframes i < j is the relative-pose error
    E_ij = inv(G_i^-1 G_j) @ (X_i^-1 X_j)
with X the estimated and G the ground-truth camera poses. Its translation norm e_t (m) and
rotation angle e_r (deg) are measured for many pairs and grouped by the estimated path length
L between i and j (metres along the estimated trajectory, as available online).

Models of the RMS drift sigma(L), fitted to per-bin RMS values (equal weight per bin, least
squares in log space):
    sqrt    sigma = d0 * sqrt(L)          V1 (random-walk growth; the spec's assumption)
    linear  sigma = c * L                 alternative growth (E7 ablation)
    power   sigma = a * L**b              V2a (free exponent, the empirical model)
The same three are fitted to the rotation drift. covariance() turns the fitted models into the
6x6 Sigma_ij that V3 needs: isotropic translation and rotation blocks, variance sigma^2 / 3 per
axis (so that the expected squared norm is sigma^2). Isotropy is an assumption (LOG M4).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from geometry.se3 import inv, so3_log

KINDS = ("sqrt", "linear", "power")


def path_length(P: np.ndarray) -> np.ndarray:
    """Cumulative path length (m) along positions P (N,3), starting at 0."""
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def pair_indices(n: int, stride: int, min_sep: int = 1) -> tuple[np.ndarray, np.ndarray]:
    """All pairs (i, j) with i a multiple of stride and j >= i + min_sep."""
    ii, jj = [], []
    for i in range(0, n, stride):
        j = np.arange(i + min_sep, n)
        ii.append(np.full(len(j), i))
        jj.append(j)
    if not ii:
        return np.array([], int), np.array([], int)
    return np.concatenate(ii), np.concatenate(jj)


def relative_errors(X: np.ndarray, G: np.ndarray, i: np.ndarray, j: np.ndarray):
    """Translation (m) and rotation (deg) error of the relative pose i -> j, estimated vs GT."""
    Xi, Gi = inv(X[i]), inv(G[i])
    E = inv(Gi @ G[j]) @ (Xi @ X[j])
    et = np.linalg.norm(E[:, :3, 3], axis=1)
    er = np.degrees(np.array([np.linalg.norm(so3_log(R)) for R in E[:, :3, :3]]))
    return et, er


def bin_rms(L: np.ndarray, e: np.ndarray, edges: np.ndarray):
    """Per bin of L: centre (mean L), RMS of e, count. Empty bins are dropped."""
    k = np.digitize(L, edges) - 1
    out = []
    for b in range(len(edges) - 1):
        m = k == b
        if m.any():
            out.append((L[m].mean(), np.sqrt(np.mean(e[m] ** 2)), int(m.sum())))
    a = np.array(out, dtype=float).reshape(-1, 3)
    return a[:, 0], a[:, 1], a[:, 2].astype(int)


@dataclass(frozen=True)
class DriftModel:
    kind: str
    a: float          # d0 for sqrt, c for linear, a for power
    b: float = 1.0    # exponent (power only)

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"unknown drift model kind {self.kind}")

    def sigma(self, L):
        L = np.maximum(np.asarray(L, dtype=float), 0.0)
        if self.kind == "sqrt":
            return self.a * np.sqrt(L)
        if self.kind == "linear":
            return self.a * L
        return self.a * L ** self.b

    def to_dict(self) -> dict:
        d = {"kind": self.kind, "a": float(self.a)}
        if self.kind == "power":
            d["b"] = float(self.b)
        return d

    @staticmethod
    def from_dict(d: dict) -> "DriftModel":
        return DriftModel(d["kind"], float(d["a"]), float(d.get("b", 1.0)))


def fit(Lc: np.ndarray, rms: np.ndarray, kind: str) -> DriftModel:
    """Least squares in log space on bin centres Lc and per-bin RMS (both > 0)."""
    m = (Lc > 0) & (rms > 0)
    if m.sum() < 2:
        raise ValueError("need at least two bins with positive L and RMS")
    x, y = np.log(Lc[m]), np.log(rms[m])
    if kind == "sqrt":
        return DriftModel("sqrt", float(np.exp(np.mean(y - 0.5 * x))))
    if kind == "linear":
        return DriftModel("linear", float(np.exp(np.mean(y - x))))
    if kind == "power":
        b, loga = np.polyfit(x, y, 1)
        return DriftModel("power", float(np.exp(loga)), float(b))
    raise ValueError(kind)


def log_rmse(model: DriftModel, Lc: np.ndarray, rms: np.ndarray) -> float:
    """RMS of log(model) - log(observed) over bins: the fit residual, comparable across kinds."""
    m = (Lc > 0) & (rms > 0)
    return float(np.sqrt(np.mean((np.log(model.sigma(Lc[m])) - np.log(rms[m])) ** 2)))


def covariance(L: float, trans: DriftModel, rot: DriftModel) -> np.ndarray:
    """6x6 covariance of the relative pose over path length L, order (translation m, rotation rad).

    Isotropic blocks with per-axis variance sigma^2 / 3. rot.sigma is in degrees.
    """
    st = float(trans.sigma(L))
    sr = float(np.radians(rot.sigma(L)))
    return np.diag([st ** 2 / 3] * 3 + [sr ** 2 / 3] * 3)
