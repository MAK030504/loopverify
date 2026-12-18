import numpy as np
import pytest

from datasets.trajectory import Trajectory, load_tum, save_tum
from labels.gt_labeller import Tolerance, label_pairs, pair_errors, revisit_pairs, revisit_segments


def yaw_quat(deg):
    h = np.radians(deg) / 2
    return np.array([0.0, 0.0, np.sin(h), np.cos(h)])


def square_loop(n_laps=2, side=10.0, step=1.0, dt=1.0):
    """Robot drives a square twice, heading along the direction of travel."""
    pts, yaws = [], []
    corners = [(0, 0), (side, 0), (side, side), (0, side)]
    for _ in range(n_laps):
        for k in range(4):
            a, b = np.array(corners[k]), np.array(corners[(k + 1) % 4])
            m = int(side / step)
            for s in range(m):
                pts.append(a + (b - a) * s / m)
                yaws.append(90.0 * k)
    p = np.column_stack([np.array(pts), np.zeros(len(pts))])
    q = np.array([yaw_quat(y) for y in yaws])
    t = np.arange(len(p)) * dt
    return Trajectory(t, p, q)


def test_tum_roundtrip(tmp_path):
    tr = square_loop()
    save_tum(tr, tmp_path / "a.tum")
    back = load_tum(tmp_path / "a.tum")
    np.testing.assert_allclose(back.p, tr.p, atol=1e-9)
    np.testing.assert_allclose(back.t, tr.t, atol=1e-9)


def test_trajectory_validation():
    with pytest.raises(ValueError):
        Trajectory([0, 0], np.zeros((2, 3)), np.tile([0, 0, 0, 1.0], (2, 1)))  # not increasing
    with pytest.raises(ValueError):
        Trajectory([0], np.zeros((1, 3)), [[0, 0, 0, 2.0]])  # not unit


def test_path_length_and_subsample():
    tr = square_loop(n_laps=1, side=10, step=1)
    assert tr.path_length()[-1] == pytest.approx(39.0)
    sub = tr.subsample(5.0)
    assert np.all(np.diff(sub.t) >= 5.0 - 1e-9)


def test_revisits_found_on_second_lap_only():
    tr = square_loop(n_laps=2)  # 40 poses per lap, 1 s apart
    tol = Tolerance(dist_tol_m=0.5, angle_tol_deg=10, min_time_gap_s=10)
    pairs = revisit_pairs(tr, tol)
    # Each pose of lap 1 matches exactly the same pose of lap 2 (40 s later).
    assert len(pairs) == 40
    assert np.all(pairs[:, 1] - pairs[:, 0] == 40)
    segs = revisit_segments(pairs, tr)
    assert len(segs) == 1 and segs[0][2] == 40


def test_time_gap_excludes_adjacent_poses():
    # Straight line, 1 m per second: no revisits, only temporally adjacent neighbours.
    n = 30
    tr = Trajectory(np.arange(n, dtype=float), np.column_stack([np.arange(n), np.zeros(n), np.zeros(n)]),
                    np.tile([0, 0, 0, 1.0], (n, 1)))
    tol = Tolerance(dist_tol_m=1.5, angle_tol_deg=180, min_time_gap_s=5)
    assert len(revisit_pairs(tr, tol)) == 0  # neighbours are close but too recent
    assert len(revisit_pairs(tr, Tolerance(1.5, 180, 0))) > 0  # without the gap they would count
    # A closed square returns to its start: that IS a revisit (poses 0 and 39).
    sq = square_loop(n_laps=1)
    assert [0, 39] in revisit_pairs(sq, tol).tolist()


def test_orientation_tolerance_rejects_opposite_heading():
    p = np.zeros((2, 3))
    tr = Trajectory([0.0, 100.0], p, [yaw_quat(0), yaw_quat(180)])
    assert not label_pairs(tr, [0], [1], Tolerance(1.0, 30, 10))[0]
    assert label_pairs(tr, [0], [1], Tolerance(1.0, 180, 10))[0]
    _, da, _ = pair_errors(tr, [0], [1])
    assert da[0] == pytest.approx(180.0)


def test_quaternion_sign_does_not_matter():
    q = yaw_quat(20)
    tr = Trajectory([0.0, 50.0], np.zeros((2, 3)), [q, -q])
    _, da, _ = pair_errors(tr, [0], [1])
    assert da[0] == pytest.approx(0.0, abs=1e-6)


def test_label_pairs_order_and_edge_cases():
    tr = square_loop(n_laps=2)
    tol = Tolerance(0.5, 10, 10)
    assert label_pairs(tr, [40], [0], tol)[0]  # swapped order is fine
    assert label_pairs(tr, [], [], tol).shape == (0,)
    # zero tolerances: only identical poses far apart in time count
    assert label_pairs(tr, [0], [40], Tolerance(0.0, 0.0, 10))[0]
    with pytest.raises(ValueError):
        Tolerance(-1, 10, 10)
    with pytest.raises(ValueError):
        label_pairs(tr, [0, 1], [2], tol)
