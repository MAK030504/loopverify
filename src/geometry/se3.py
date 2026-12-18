"""Minimal SE(3) / SO(3) helpers (numpy, batched over leading axes).

Tangent vectors are xi = [rho (translation, 3), phi (rotation, 3)].
Poses are 4x4 homogeneous matrices.
"""
from __future__ import annotations

import numpy as np

_EPS = 1e-9


def hat(v):
    v = np.asarray(v, dtype=float)
    O = np.zeros(v.shape[:-1] + (3, 3))
    O[..., 0, 1], O[..., 0, 2] = -v[..., 2], v[..., 1]
    O[..., 1, 0], O[..., 1, 2] = v[..., 2], -v[..., 0]
    O[..., 2, 0], O[..., 2, 1] = -v[..., 1], v[..., 0]
    return O


def so3_exp(phi):
    phi = np.asarray(phi, dtype=float)
    th = np.linalg.norm(phi, axis=-1)[..., None, None]
    K = hat(phi)
    small = th < 1e-6
    ths = np.where(small, 1.0, th)
    A = np.where(small, 1.0 - th**2 / 6.0, np.sin(ths) / ths)
    B = np.where(small, 0.5 - th**2 / 24.0, (1 - np.cos(ths)) / ths**2)
    return np.eye(3) + A * K + B * (K @ K)


def so3_log(R):
    R = np.asarray(R, dtype=float)
    cos = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1.0) / 2.0, -1.0, 1.0)
    th = np.arccos(cos)
    w = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    out = np.empty(R.shape[:-2] + (3,))
    small = th < 1e-6
    near_pi = th > np.pi - 1e-4
    reg = ~small & ~near_pi
    out[small] = 0.5 * w[small]
    out[reg] = (th[reg] / (2 * np.sin(th[reg])))[..., None] * w[reg]
    if np.any(near_pi):
        Rp = R[near_pi]
        # axis from the largest diagonal of (R + I)/2
        M = (Rp + np.eye(3)) / 2.0
        k = np.argmax(np.diagonal(M, axis1=-2, axis2=-1), axis=-1)
        axis = M[np.arange(len(k)), :, k]
        axis /= np.linalg.norm(axis, axis=-1, keepdims=True)
        out[near_pi] = axis * th[near_pi][..., None]
    return out


def _V(phi):
    th = np.linalg.norm(phi, axis=-1)[..., None, None]
    K = hat(phi)
    small = th < 1e-6
    ths = np.where(small, 1.0, th)
    B = np.where(small, 0.5 - th**2 / 24.0, (1 - np.cos(ths)) / ths**2)
    C = np.where(small, 1.0 / 6.0 - th**2 / 120.0, (ths - np.sin(ths)) / ths**3)
    return np.eye(3) + B * K + C * (K @ K)


def se3_exp(xi):
    xi = np.asarray(xi, dtype=float)
    T = np.zeros(xi.shape[:-1] + (4, 4))
    T[..., :3, :3] = so3_exp(xi[..., 3:])
    T[..., :3, 3] = (_V(xi[..., 3:]) @ xi[..., :3, None])[..., 0]
    T[..., 3, 3] = 1.0
    return T


def se3_log(T):
    T = np.asarray(T, dtype=float)
    phi = so3_log(T[..., :3, :3])
    rho = np.linalg.solve(_V(phi), T[..., :3, 3:4])[..., 0]
    return np.concatenate([rho, phi], axis=-1)


def inv(T):
    T = np.asarray(T, dtype=float)
    Ti = np.zeros_like(T)
    Rt = np.swapaxes(T[..., :3, :3], -1, -2)
    Ti[..., :3, :3] = Rt
    Ti[..., :3, 3] = -(Rt @ T[..., :3, 3:4])[..., 0]
    Ti[..., 3, 3] = 1.0
    return Ti


def from_pq(p, q):
    """Poses from positions (N,3) and quaternions (N,4) as qx qy qz qw."""
    p, q = np.atleast_2d(p).astype(float), np.atleast_2d(q).astype(float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], -2)
    T = np.tile(np.eye(4), (len(p), 1, 1))
    T[:, :3, :3] = R
    T[:, :3, 3] = p
    return T


def umeyama(src, dst, with_scale: bool):
    """Least-squares (s, R, t) minimising sum ||dst - (s R src + t)||^2 (Umeyama 1991)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    n = len(src)
    if n < 3:
        raise ValueError("need at least 3 points")
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / n
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    s = (np.trace(np.diag(D) @ S) / (xs**2).sum() * n) if with_scale else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def adjoint(T):
    """Adjoint of T for xi = [rho, phi]: Ad(T) = [[R, hat(t) R], [0, R]]."""
    T = np.asarray(T, dtype=float)
    R, t = T[..., :3, :3], T[..., :3, 3]
    A = np.zeros(T.shape[:-2] + (6, 6))
    A[..., :3, :3] = R
    A[..., :3, 3:] = hat(t) @ R
    A[..., 3:, 3:] = R
    return A


def ad(xi):
    """se(3) adjoint matrix for xi = [rho, phi]: [[hat(phi), hat(rho)], [0, hat(phi)]]."""
    xi = np.asarray(xi, dtype=float)
    A = np.zeros(xi.shape[:-1] + (6, 6))
    A[..., :3, :3] = hat(xi[..., 3:])
    A[..., :3, 3:] = hat(xi[..., :3])
    A[..., 3:, 3:] = hat(xi[..., 3:])
    return A
