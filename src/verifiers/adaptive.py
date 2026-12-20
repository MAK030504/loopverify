"""Verifier variants of spec 4.3, applied offline to dumped candidates.

    V0  accept if s <= tau0
    V1  accept if s <= gamma * sigma1(L) + tau_floor      sigma1 = d0 sqrt(L)   (M4, V1)
    V2  accept if s <= gamma * sigma2(L) + tau_floor      sigma2 = a L^b        (M4, V2a)
    V3  accept if r^T Sigma_ij^-1 r <= chi2_6(p),  r = Log(inv(T_odom_ij) T_loop_ij)
    V2+V3  accept only if both pass

s is the ROVER score (rejected if PGO did not converge), L the estimated path length between
the two keyframes. For precision-recall curves each variant needs one confidence per candidate
(higher = more likely true); sweeping its threshold sweeps the variant's free parameter:
    V0: -s (sweeps tau0)      V1/V2: -(s - tau_floor) / sigma(L) (sweeps gamma)
    V3: -m (sweeps the chi-square limit, i.e. p)
    V2+V3: V2's confidence where V3 passes at the fixed p, -inf elsewhere (sweeps gamma).
"""
from __future__ import annotations

import numpy as np
from scipy.stats import chi2

from geometry.se3 import inv, se3_log
from uncertainty.drift import DriftModel

INF = float("inf")
SIGMA_EPS = 1e-9   # sigma(0) = 0 would make the ratio undefined


def ratio(s, L, model: DriftModel, tau_floor: float):
    """(s - tau_floor) / sigma(L): V1/V2 accept exactly when this is <= gamma."""
    return (np.asarray(s, float) - tau_floor) / np.maximum(model.sigma(L), SIGMA_EPS)


def accept_v0(s, converged, tau0: float):
    return np.asarray(converged, bool) & (np.asarray(s, float) <= tau0)


def accept_scaled(s, converged, L, model: DriftModel, gamma: float, tau_floor: float):
    s = np.asarray(s, float)
    return np.asarray(converged, bool) & (s <= gamma * model.sigma(L) + tau_floor)


def residual(T_odom: np.ndarray, T_loop: np.ndarray) -> np.ndarray:
    """r = Log(inv(T_odom) T_loop), order (translation, rotation). Batched over the first axis."""
    return se3_log(inv(T_odom) @ T_loop)


def mahalanobis(r: np.ndarray, Sigma: np.ndarray) -> np.ndarray:
    """r^T Sigma^-1 r for r (N,6) and Sigma (N,6,6) or (6,6).

    A covariance with a non-positive diagonal entry (e.g. path length 0, so sigma(L) = 0) gives
    +inf, i.e. V3 rejects, as the C++ verifier does (division by a zero variance).
    """
    r = np.atleast_2d(np.asarray(r, float))
    S = np.broadcast_to(np.asarray(Sigma, float), (len(r), 6, 6))
    bad = (np.diagonal(S, axis1=1, axis2=2) <= 0).any(axis=1)
    out = np.full(len(r), INF)
    if (~bad).any():
        x = np.linalg.solve(S[~bad], r[~bad][..., None])[..., 0]
        out[~bad] = np.einsum("ni,ni->n", r[~bad], x)
    return out


def chi2_limit(p: float, dof: int = 6) -> float:
    return float(chi2.ppf(p, dof))


def accept_v3(m, p: float):
    m = np.asarray(m, float)
    return np.isfinite(m) & (m <= chi2_limit(p))


def tune_gamma(s, converged, L, wrong, model: DriftModel, tau_floor: float, margin: float):
    """Largest gamma (times margin < 1) that accepts no candidate marked wrong.

    Returns (gamma, info). If a wrong candidate has s <= tau_floor it is accepted at any
    gamma >= 0; then gamma = 0 and info['unavoidable_fp'] counts such candidates.
    """
    conv = np.asarray(converged, bool)
    w = np.asarray(wrong, bool) & conv
    q = ratio(s, L, model, tau_floor)[w]
    info = {"n_wrong_converged": int(w.sum()), "unavoidable_fp": int((q <= 0).sum())}
    if w.sum() == 0:
        raise ValueError("no converged wrong candidate to tune on")
    qpos = q[q > 0]
    info["min_ratio"] = float(qpos.min()) if len(qpos) else None
    gamma = 0.0 if info["unavoidable_fp"] or not len(qpos) else float(margin * qpos.min())
    return gamma, info


def confidences(s, converged, L, m, tau_floor: float, models: dict[str, DriftModel], p: float) -> dict:
    """Confidence per variant (higher = more likely true). m = Mahalanobis value (inf if no pose)."""
    s = np.asarray(s, float)
    conv = np.asarray(converged, bool) & np.isfinite(s)
    m = np.asarray(m, float)
    out = {"V0": np.where(conv, -s, -INF)}
    for name, model in models.items():
        out[name] = np.where(conv, -ratio(s, L, model, tau_floor), -INF)
    out["V3"] = np.where(np.isfinite(m), -m, -INF)
    if "V2" in models:
        out["V2+V3"] = np.where(accept_v3(m, p), out["V2"], -INF)
    return out
