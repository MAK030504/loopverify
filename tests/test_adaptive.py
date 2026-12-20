import numpy as np
import pytest

from geometry.se3 import se3_exp
from uncertainty.drift import DriftModel
from verifiers.adaptive import (accept_scaled, accept_v0, accept_v3, chi2_limit, confidences,
                                mahalanobis, ratio, residual, tune_gamma)

SQ = DriftModel("sqrt", 0.1)   # sigma = 0.1 sqrt(L)


def test_v0_and_scaled_rules():
    s = np.array([0.4, 0.6, 1.2, 0.3])
    conv = np.array([True, True, True, False])
    L = np.array([100.0, 100.0, 100.0, 100.0])   # sigma = 1
    assert accept_v0(s, conv, 0.5).tolist() == [True, False, False, False]
    # threshold = 0.5 * 1 + 0.5 = 1.0
    assert accept_scaled(s, conv, L, SQ, 0.5, 0.5).tolist() == [True, True, False, False]
    # gamma = 0 reduces V1/V2 to V0 with tau0 = tau_floor
    assert (accept_scaled(s, conv, L, SQ, 0.0, 0.5) == accept_v0(s, conv, 0.5)).all()


def test_ratio_equivalence_with_rule():
    rng = np.random.default_rng(1)
    s, L = rng.uniform(0, 3, 200), rng.uniform(1, 300, 200)
    conv = np.ones(200, bool)
    for g in (0.3, 1.0, 2.5):
        assert ((ratio(s, L, SQ, 0.5) <= g) == accept_scaled(s, conv, L, SQ, g, 0.5)).all()


def test_residual_and_mahalanobis():
    xi = np.array([0.1, -0.2, 0.05, 0.01, 0.02, -0.03])
    T_odom = se3_exp(np.array([1.0, 2, 0, 0.1, 0, 0.2]))
    T_loop = T_odom @ se3_exp(xi)
    assert residual(T_odom[None], T_loop[None])[0] == pytest.approx(xi, abs=1e-9)
    Sigma = np.diag([0.01] * 3 + [0.001] * 3)
    m = mahalanobis(xi[None], Sigma)[0]
    assert m == pytest.approx(np.sum(xi[:3] ** 2) / 0.01 + np.sum(xi[3:] ** 2) / 0.001)


def test_chi2_and_v3():
    assert chi2_limit(0.99) == pytest.approx(16.8119, abs=1e-3)
    assert accept_v3([1.0, 20.0, np.inf], 0.99).tolist() == [True, False, False]


def test_tune_gamma():
    L = np.full(4, 100.0)                  # sigma = 1
    s = np.array([0.1, 1.5, 3.0, 0.9])
    conv = np.array([True, True, True, False])
    wrong = np.array([False, True, True, True])   # the non-converged one is rejected anyway
    g, info = tune_gamma(s, conv, L, wrong, SQ, 0.5, margin=0.99)
    assert g == pytest.approx(0.99 * 1.0)  # smallest wrong ratio (1.5 - 0.5) / 1
    assert info["unavoidable_fp"] == 0
    assert not accept_scaled(s, conv, L, SQ, g, 0.5)[wrong].any()
    # a wrong candidate below the floor cannot be rejected by any gamma >= 0
    g2, info2 = tune_gamma(np.array([0.2, 2.0]), [True, True], [100, 100], [True, True], SQ, 0.5, 0.99)
    assert g2 == 0.0 and info2["unavoidable_fp"] == 1


def test_confidences_order_matches_rules():
    s = np.array([0.2, 1.0, 2.0, np.nan])
    conv = np.array([True, True, True, False])
    L = np.array([100.0, 400.0, 100.0, 100.0])
    m = np.array([1.0, 30.0, 2.0, np.inf])
    c = confidences(s, conv, L, m, 0.5, {"V1": SQ, "V2": SQ}, p=0.99)
    assert c["V0"][3] == -np.inf and c["V1"][3] == -np.inf and c["V3"][3] == -np.inf
    assert c["V1"].tolist()[:3] == pytest.approx([0.3, -0.25, -1.5])
    # V2+V3 drops candidate 1 (m = 30 > chi2 limit)
    assert c["V2+V3"][1] == -np.inf and c["V2+V3"][0] == c["V2"][0]


def test_mahalanobis_zero_path_length_rejects():
    # spec §8 edge case: L = 0 gives sigma = 0; V3 must reject (+inf), not raise (C++ does the same)
    from uncertainty.drift import DriftModel, covariance
    C0 = covariance(0.0, DriftModel("power", 0.006, 0.76), DriftModel("power", 0.2, 0.17))
    C1 = covariance(10.0, DriftModel("power", 0.006, 0.76), DriftModel("power", 0.2, 0.17))
    r = np.ones((2, 6)) * 1e-3
    m = mahalanobis(r, np.stack([C0, C1]))
    assert np.isinf(m[0]) and np.isfinite(m[1]) and m[1] > 0
    assert not accept_v3(m, 0.99)[0]
    assert np.isinf(mahalanobis(np.zeros(6), C0)[0])
