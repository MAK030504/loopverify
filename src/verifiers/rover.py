"""ROVER trajectory-prior score, reimplemented from the paper (no code was
released; LOG.md V3). arXiv:2508.13488v2, Sec. III-C/D, Eqs. 3, 5, 6, Alg. 1:

  1. Build the pose graph: odometry edges between consecutive keyframes
     (measured = relative pose in the current estimate X) + the candidate loop edge.
  2. X* = PGO(graph). If PGO does not converge, the candidate is rejected.
  3. Align positions P* to P with Umeyama (SE(3) for stereo, a = 1; Sim(3) for mono).
  4. s = sqrt(1/N sum ||p_i - (a R p*_i + t)||^2).

Choices the paper leaves open (recorded in LOG.md):
  - edge information matrices: identity for odometry and loop (as in ORB-SLAM2's
    essential graph), configurable;
  - graph = all keyframes in the snapshot, chained by id order; gauge fixed by
    holding the first keyframe;
  - solver: Levenberg-Marquardt on SE(3), analytic Jacobians (first-order
    inverse right Jacobian), sparse normal equations; "converged" = relative
    cost decrease < 1e-10, step < 1e-10, or no further descent.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.sparse import csr_matrix, diags
from scipy.sparse.linalg import spsolve

from geometry.se3 import ad, adjoint, inv, se3_exp, se3_log, umeyama


@dataclass
class PGOResult:
    X_opt: np.ndarray       # (N,4,4)
    converged: bool
    iterations: int
    cost_init: float
    cost_final: float


def _linearise(X, edges, Z_inv, sqrt_info):
    """Whitened residuals r (M,6) and Jacobian blocks w.r.t. right perturbations
    X_a <- X_a Exp(d_a), X_b <- X_b Exp(d_b), for r = Log(Z^-1 X_a^-1 X_b).
    J_b = Jr^-1(r), J_a = -Jr^-1(r) Ad(X_b^-1 X_a), with Jr^-1(r) ~ I + ad(r)/2."""
    a, b = edges[:, 0], edges[:, 1]
    r = se3_log(Z_inv @ inv(X[a]) @ X[b])
    Jrinv = np.eye(6) + 0.5 * ad(r)
    Jb = Jrinv
    Ja = -Jrinv @ adjoint(inv(X[b]) @ X[a])
    return (sqrt_info @ r[..., None])[..., 0], sqrt_info @ Ja, sqrt_info @ Jb


def _cost(X, edges, Z_inv, sqrt_info):
    a, b = edges[:, 0], edges[:, 1]
    r = se3_log(Z_inv @ inv(X[a]) @ X[b])
    rw = (sqrt_info @ r[..., None])[..., 0]
    return 0.5 * float(np.sum(rw * rw))


def pgo(X0, edges, Z, info=None, max_iter=100, rel_tol=1e-10, step_tol=1e-10) -> PGOResult:
    """SE(3) pose-graph optimisation (Levenberg-Marquardt on the manifold, sparse
    normal equations). X0 (N,4,4) initial poses world<-body, edges (M,2) ints
    (a,b), Z (M,4,4) measured X_a^-1 X_b, info (M,6,6) or None (identity).
    Pose 0 is held fixed (gauge)."""
    X = np.array(X0, dtype=float)
    n = len(X)
    edges = np.asarray(edges, int)
    m = len(edges)
    if n < 2 or m == 0:
        raise ValueError("need at least 2 poses and 1 edge")
    sqrt_info = (np.tile(np.eye(6), (m, 1, 1)) if info is None
                 else np.linalg.cholesky(np.asarray(info, float)).swapaxes(-1, -2))
    Z_inv = inv(np.asarray(Z, float))
    a, b = edges[:, 0], edges[:, 1]
    # Sparse index pattern: residual rows 6k..6k+5, columns of pose a and pose b.
    rows = np.repeat(np.arange(6 * m).reshape(m, 6), 6, axis=1).reshape(m, 36)
    col_off = np.tile(np.arange(6), 6)

    cost0 = cost = _cost(X, edges, Z_inv, sqrt_info)
    lam, converged, it = 1e-6, False, 0
    for it in range(1, max_iter + 1):
        r, Ja, Jb = _linearise(X, edges, Z_inv, sqrt_info)
        data = np.concatenate([Ja.reshape(m, 36), Jb.reshape(m, 36)], axis=1).ravel()
        rr = np.concatenate([rows, rows], axis=1).ravel()
        cc = np.concatenate([6 * a[:, None] + col_off, 6 * b[:, None] + col_off], axis=1).ravel()
        J = csr_matrix((data, (rr, cc)), shape=(6 * m, 6 * n))[:, 6:]   # drop fixed pose 0
        H = (J.T @ J).tocsc()
        g = J.T @ r.ravel()
        improved = False
        for _ in range(10):
            dx = spsolve(H + lam * diags(H.diagonal() + 1e-12), -g)
            d = np.zeros((n, 6))
            d[1:] = dx.reshape(n - 1, 6)
            X_new = X @ se3_exp(d)
            new_cost = _cost(X_new, edges, Z_inv, sqrt_info)
            if new_cost <= cost:
                improved = True
                break
            lam *= 10
        if not improved:
            converged = True   # no descent direction left: at a (local) minimum
            break
        rel = (cost - new_cost) / max(cost, 1e-300)
        X, cost, lam = X_new, new_cost, max(lam / 10, 1e-12)
        if rel < rel_tol or np.max(np.abs(dx)) < step_tol or cost < 1e-20:
            converged = True
            break
    return PGOResult(X, converged, it, cost0, cost)


@dataclass
class RoverScore:
    score: float            # s_ij (m); np.inf if PGO did not converge
    converged: bool
    pgo: PGOResult
    align_scale: float


def odometry_graph(X):
    """Edges (k, k+1) with measurements equal to the current relative poses."""
    n = len(X)
    edges = np.column_stack([np.arange(n - 1), np.arange(1, n)])
    Z = inv(X[:-1]) @ X[1:]
    return edges, Z


def rover_score(X, i_cur, j_loop, T_loop_cur, with_scale=False, odo_info=None, loop_info=None,
                max_iter=100) -> RoverScore:
    """Score one loop candidate.

    X           (N,4,4) keyframe poses world<-camera, in id order (snapshot at candidate time)
    i_cur       index of the current keyframe in X
    j_loop      index of the matched (loop) keyframe in X
    T_loop_cur  measured relative pose X_loop^-1 X_cur (4x4)
    """
    edges, Z = odometry_graph(X)
    edges = np.vstack([edges, [j_loop, i_cur]])
    Z = np.concatenate([Z, T_loop_cur[None]], axis=0)
    info = None
    if odo_info is not None or loop_info is not None:
        oi = np.eye(6) if odo_info is None else np.asarray(odo_info, float)
        li = np.eye(6) if loop_info is None else np.asarray(loop_info, float)
        info = np.concatenate([np.tile(oi, (len(edges) - 1, 1, 1)), li[None]], axis=0)
    res = pgo(X, edges, Z, info, max_iter=max_iter)
    P, Ps = X[:, :3, 3], res.X_opt[:, :3, 3]
    a, R, t = umeyama(Ps, P, with_scale)
    aligned = (a * (R @ Ps.T)).T + t
    s = float(np.sqrt(np.mean(np.sum((P - aligned) ** 2, axis=1))))
    return RoverScore(s if res.converged else np.inf, res.converged, res, float(a))
