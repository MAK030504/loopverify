import numpy as np
import pytest

from geometry.se3 import from_pq, so3_exp
from uncertainty.drift import (DriftModel, bin_rms, covariance, fit, log_rmse, pair_indices,
                               path_length, relative_errors)


def _straight_gt(n, step=0.1):
    p = np.c_[np.arange(n) * step, np.zeros(n), np.zeros(n)]
    q = np.tile([0, 0, 0, 1.0], (n, 1))
    return from_pq(p, q)


def test_relative_error_zero_when_estimate_equals_gt():
    G = _straight_gt(50)
    i, j = pair_indices(50, 5)
    et, er = relative_errors(G, G, i, j)
    assert np.allclose(et, 0) and np.allclose(er, 0, atol=1e-6)


def test_relative_error_ignores_global_frame():
    # a global rigid transform of the estimate does not change relative errors
    G = _straight_gt(30)
    T = np.eye(4)
    T[:3, :3] = so3_exp(np.array([0.3, -0.2, 0.5]))
    T[:3, 3] = [4, -1, 2]
    i, j = pair_indices(30, 3)
    et, er = relative_errors(T @ G, G, i, j)
    assert np.allclose(et, 0, atol=1e-9) and np.allclose(er, 0, atol=1e-6)


def test_relative_error_known_offset():
    G = _straight_gt(10)
    X = G.copy()
    X[5:, 1, 3] += 0.3          # estimate jumps 0.3 m sideways from pose 5 on
    et, _ = relative_errors(X, G, np.array([0, 0, 6]), np.array([4, 7, 9]))
    assert et == pytest.approx([0.0, 0.3, 0.0])


def test_pair_indices_and_path_length():
    i, j = pair_indices(6, 2, min_sep=2)
    assert list(zip(i.tolist(), j.tolist())) == [(0, 2), (0, 3), (0, 4), (0, 5), (2, 4), (2, 5)]
    assert path_length(np.array([[0, 0, 0], [3, 4, 0], [3, 4, 1.0]])).tolist() == [0, 5, 6]


def test_bin_rms():
    L = np.array([0.5, 1.5, 1.6, 3.0])
    e = np.array([1.0, 3.0, 4.0, 2.0])
    c, r, n = bin_rms(L, e, np.array([0, 1, 2, 4]))
    assert c == pytest.approx([0.5, 1.55, 3.0])
    assert r == pytest.approx([1.0, np.sqrt(12.5), 2.0])
    assert n.tolist() == [1, 2, 1]


def test_fit_recovers_random_walk():
    rng = np.random.default_rng(0)
    n, step, s = 4000, 0.1, 0.004
    G = _straight_gt(n, step)
    X = G.copy()
    X[:, :3, 3] += np.cumsum(rng.normal(0, s, (n, 3)), axis=0)
    i, j = pair_indices(n, 80, min_sep=10)
    et, _ = relative_errors(X, G, i, j)
    Lp = path_length(X[:, :3, 3])
    L = Lp[j] - Lp[i]
    c, r, _ = bin_rms(L, et, np.geomspace(1, 300, 15))
    d0_true = s * np.sqrt(3 / step)
    sq = fit(c, r, "sqrt")
    pw = fit(c, r, "power")
    assert sq.a == pytest.approx(d0_true, rel=0.15)
    assert pw.b == pytest.approx(0.5, abs=0.1)
    # the sqrt model fits random-walk drift better than the linear one
    assert log_rmse(sq, c, r) < log_rmse(fit(c, r, "linear"), c, r)


def test_fit_exact_curves():
    L = np.array([1.0, 4.0, 9.0, 16.0])
    assert fit(L, 0.2 * np.sqrt(L), "sqrt").a == pytest.approx(0.2)
    assert fit(L, 0.05 * L, "linear").a == pytest.approx(0.05)
    m = fit(L, 0.3 * L ** 0.7, "power")
    assert (m.a, m.b) == (pytest.approx(0.3), pytest.approx(0.7))
    with pytest.raises(ValueError):
        fit(np.array([1.0]), np.array([1.0]), "sqrt")


def test_model_roundtrip_and_covariance():
    t = DriftModel("power", 0.1, 0.6)
    assert DriftModel.from_dict(t.to_dict()) == t
    r = DriftModel("sqrt", 0.5)
    C = covariance(25.0, t, r)
    assert C.shape == (6, 6)
    assert np.trace(C[:3, :3]) == pytest.approx(t.sigma(25.0) ** 2)
    assert np.trace(C[3:, 3:]) == pytest.approx(np.radians(r.sigma(25.0)) ** 2)
    with pytest.raises(ValueError):
        DriftModel("cubic", 1.0)
