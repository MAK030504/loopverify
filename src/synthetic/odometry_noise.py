"""Controlled odometry noise for the drift stress test E3 (LOG M5.4, D15, DEV17).

Each keyframe-to-keyframe step U_k = X_k^-1 X_{k+1} is perturbed as U'_k = U_k Exp(xi_k),
xi_k ~ N(0, diag(sigma_t^2 I3, sigma_r^2 I3)), sigma_t = k_t sqrt(d_k), sigma_r = k_r sqrt(d_k),
d_k = |translation of U_k|. The trajectory is rebuilt from the first pose. xi_k is drawn from a
generator seeded by (seed, kf_a, kf_b), so any snapshot containing the same consecutive pair
(kf_a, kf_b) gets the same perturbation for that step.
"""
from __future__ import annotations

import numpy as np

from geometry.se3 import inv, se3_exp


def step_noise(seed: int, kf_a: int, kf_b: int, sigma_t: float, sigma_r: float) -> np.ndarray:
    g = np.random.default_rng([int(seed), int(kf_a), int(kf_b)])
    z = g.standard_normal(6)
    return np.r_[sigma_t * z[:3], sigma_r * z[3:]]


def perturb(X: np.ndarray, kf_ids, k_t: float, k_r: float, seed: int) -> np.ndarray:
    """Noisy copy of the keyframe trajectory X (N,4,4) ordered by kf_ids."""
    X = np.asarray(X, float)
    if k_t == 0 and k_r == 0:
        return X.copy()
    U = inv(X[:-1]) @ X[1:]
    d = np.linalg.norm(U[:, :3, 3], axis=1)
    Y = np.empty_like(X)
    Y[0] = X[0]
    for k in range(len(U)):
        xi = step_noise(seed, kf_ids[k], kf_ids[k + 1], k_t * np.sqrt(d[k]), k_r * np.sqrt(d[k]))
        Y[k + 1] = Y[k] @ U[k] @ se3_exp(xi)
    return Y
