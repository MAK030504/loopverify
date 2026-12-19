import numpy as np
import pytest

from geometry.se3 import from_pq, inv
from synthetic.odometry_noise import perturb


def _line(n, step=0.5):
    p = np.c_[np.arange(n) * step, np.zeros(n), np.zeros(n)]
    return from_pq(p, np.tile([0, 0, 0, 1.0], (n, 1)))


def test_zero_noise_is_identity():
    X = _line(20)
    assert np.array_equal(perturb(X, list(range(20)), 0.0, 0.0, 1), X)


def test_deterministic_and_first_pose_fixed():
    X = _line(30)
    ids = list(range(100, 130))
    a = perturb(X, ids, 0.05, 0.001, 7)
    b = perturb(X, ids, 0.05, 0.001, 7)
    assert np.array_equal(a, b)
    assert np.array_equal(a[0], X[0])
    assert not np.allclose(perturb(X, ids, 0.05, 0.001, 8), a)


def test_shared_steps_get_the_same_noise_in_another_snapshot():
    # a later snapshot with more keyframes: the steps they share are perturbed identically
    X = _line(30)
    ids = list(range(30))
    short = perturb(X[:20], ids[:20], 0.05, 0.001, 3)
    long = perturb(X, ids, 0.05, 0.001, 3)
    Us, Ul = inv(short[:-1]) @ short[1:], inv(long[:19]) @ long[1:20]
    assert np.allclose(Us, Ul)


def test_translation_drift_scales_with_k():
    # rotation noise off: endpoint drift std over path L ~ k sqrt(L) per axis
    n, step = 401, 0.5
    X = _line(n, step)
    L = (n - 1) * step
    errs = []
    for seed in range(200):
        Y = perturb(X, list(range(n)), 0.02, 0.0, seed)
        errs.append(Y[-1, :3, 3] - X[-1, :3, 3])
    std = np.std(np.array(errs), axis=0).mean()
    assert std == pytest.approx(0.02 * np.sqrt(L), rel=0.15)
