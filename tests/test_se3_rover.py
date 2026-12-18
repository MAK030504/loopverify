import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from geometry.se3 import from_pq, inv, se3_exp, se3_log, so3_exp, so3_log, umeyama
from verifiers.rover import odometry_graph, pgo, rover_score

RNG = np.random.default_rng(0)


def test_so3_se3_roundtrip_and_scipy_agreement():
    for _ in range(50):
        xi = RNG.normal(size=6) * [2, 2, 2, 1, 1, 1]
        xi[3:] *= min(1.0, 3.0 / np.linalg.norm(xi[3:]))  # log returns angles <= pi
        np.testing.assert_allclose(se3_log(se3_exp(xi)), xi, atol=1e-8)
        phi = xi[3:]
        np.testing.assert_allclose(so3_exp(phi), Rot.from_rotvec(phi).as_matrix(), atol=1e-10)
    # near pi and near zero
    for phi in ([np.pi - 1e-6, 0, 0], [0, 1e-9, 0], [0, 0, 0]):
        np.testing.assert_allclose(so3_log(so3_exp(np.array(phi))), phi, atol=1e-5)


def test_from_pq_matches_scipy():
    q = Rot.random(5, random_state=1).as_quat()  # scipy: x y z w
    T = from_pq(np.zeros((5, 3)), q)
    np.testing.assert_allclose(T[:, :3, :3], Rot.from_quat(q).as_matrix(), atol=1e-12)


@pytest.mark.parametrize("with_scale", [False, True])
def test_umeyama_recovers_transform(with_scale):
    src = RNG.normal(size=(30, 3))
    R = Rot.random(random_state=2).as_matrix()
    s = 1.7 if with_scale else 1.0
    t = np.array([1.0, -2.0, 0.5])
    dst = (s * (R @ src.T)).T + t
    s2, R2, t2 = umeyama(src, dst, with_scale)
    assert s2 == pytest.approx(s)
    np.testing.assert_allclose(R2, R, atol=1e-10)
    np.testing.assert_allclose(t2, t, atol=1e-10)


def square_poses(n_per_side=10, side=10.0, laps=1):
    poses = []
    for lap in range(laps):
        for k in range(4):
            yaw = np.pi / 2 * k
            start = np.array([[0, 0], [side, 0], [side, side], [0, side]][k], float)
            d = np.array([np.cos(yaw), np.sin(yaw)])
            for s in range(n_per_side):
                T = np.eye(4)
                T[:3, :3] = so3_exp([0, 0, yaw])
                T[:2, 3] = start + d * side * s / n_per_side
                poses.append(T)
    return np.array(poses)


def test_pgo_leaves_consistent_graph_unchanged():
    X = square_poses()
    edges, Z = odometry_graph(X)
    res = pgo(X, edges, Z)
    assert res.converged
    np.testing.assert_allclose(res.X_opt, X, atol=1e-8)


def drifted(X, yaw_drift_per_step=0.01):
    """Odometry with a constant heading error per step (deterministic drift)."""
    rel = inv(X[:-1]) @ X[1:]
    D = np.eye(4)
    D[:3, :3] = so3_exp([0, 0, yaw_drift_per_step])
    out = [X[0]]
    for T in rel:
        out.append(out[-1] @ D @ T)
    return np.array(out)


def test_true_loop_scores_lower_than_false_loop():
    gt = square_poses(laps=2)            # 80 poses, lap 2 retraces lap 1
    X = drifted(gt)
    i_cur = 75
    # True loop: same place as pose 35 (one lap earlier); measurement from ground truth.
    j_true = 35
    T_true = inv(gt[j_true]) @ gt[i_cur]
    # False loop: claims pose 75 is at pose 15 (other side of the square).
    j_false = 15
    T_false = np.eye(4)
    s_true = rover_score(X, i_cur, j_true, T_true)
    s_false = rover_score(X, i_cur, j_false, T_false)
    assert s_true.converged and s_false.converged
    assert s_true.score < s_false.score
    # A true loop on drift-free odometry changes nothing.
    s_zero = rover_score(gt, i_cur, j_true, T_true)
    assert s_zero.score == pytest.approx(0.0, abs=1e-6)


def test_pgo_input_validation():
    with pytest.raises(ValueError):
        pgo(np.eye(4)[None], np.zeros((0, 2), int), np.zeros((0, 4, 4)))


def test_jacobian_matches_finite_differences():
    from geometry.se3 import se3_exp as E
    from verifiers.rover import _linearise
    X = np.array([E(RNG.normal(size=6) * 0.5) for _ in range(2)])
    Z = E(RNG.normal(size=6) * 0.3)[None]
    edges = np.array([[0, 1]])
    Zi, W = inv(Z), np.eye(6)[None]
    r, Ja, Jb = _linearise(X, edges, Zi, W)
    h = 1e-6
    for which, Jan in ((0, Ja[0]), (1, Jb[0])):
        num = np.zeros((6, 6))
        for k in range(6):
            dX = X.copy()
            e = np.zeros(6); e[k] = h
            dX[which] = dX[which] @ E(e)
            num[:, k] = (_linearise(dX, edges, Zi, W)[0][0] - r[0]) / h
        # first-order Jr^-1: exact at r -> 0, small error for moderate r
        np.testing.assert_allclose(Jan, num, atol=0.05 * (1 + np.linalg.norm(r)))
