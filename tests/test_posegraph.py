import numpy as np
import pytest

from geometry.se3 import inv
from synthetic.posegraph import (load_loop_pairs, load_manhattan_gt, make_candidates, path_length_along,
                                 write_candidates, write_trajectory)


def circle(n=200, laps=2, r=10.0):
    a = np.linspace(0, 2 * np.pi * laps, n, endpoint=False)
    G = np.tile(np.eye(4), (n, 1, 1))
    G[:, 0, 3], G[:, 1, 3] = r * np.cos(a), r * np.sin(a)
    c, s = np.cos(a + np.pi / 2), np.sin(a + np.pi / 2)
    G[:, 0, 0], G[:, 0, 1], G[:, 1, 0], G[:, 1, 1] = c, -s, s, c
    per = n // laps
    loops = np.array([[k + per, k] for k in range(n - per)])
    return G, loops


def test_true_measurements_exact_without_noise():
    G, loops = circle()
    cs = make_candidates(G, loops, 20, 30, min_gap=20, d_far=5.0, sigma_t=0, sigma_r=0, seed=4)
    t = cs.label
    assert t.sum() == 20 and (~t).sum() == 30
    rel = inv(G[cs.cur[t]]) @ G[cs.loop[t]]
    assert np.allclose(rel, cs.Z[t], atol=1e-12)


def test_false_pairs_far_and_look_like_true_loops():
    G, loops = circle()
    cs = make_candidates(G, loops, 20, 50, min_gap=20, d_far=5.0, sigma_t=0, sigma_r=0, seed=4)
    f = ~cs.label
    d = np.linalg.norm(G[cs.cur[f], :3, 3] - G[cs.loop[f], :3, 3], axis=1)
    assert (d > 5.0).all()
    assert ((cs.cur - cs.loop) >= 20).all()
    # every false measurement equals some true loop's ground-truth relative pose (noise off)
    allrel = inv(G[loops[:, 0]]) @ G[loops[:, 1]]
    for Z in cs.Z[f]:
        assert np.min(np.abs(allrel - Z).reshape(len(allrel), -1).max(axis=1)) < 1e-12


def test_deterministic_and_seed_dependent():
    G, loops = circle()
    a = make_candidates(G, loops, 10, 10, 20, 5.0, 0.05, 0.01, seed=1)
    b = make_candidates(G, loops, 10, 10, 20, 5.0, 0.05, 0.01, seed=1)
    c = make_candidates(G, loops, 10, 10, 20, 5.0, 0.05, 0.01, seed=2)
    assert np.array_equal(a.cur, b.cur) and np.allclose(a.Z, b.Z)
    assert not (np.array_equal(a.cur, c.cur) and np.allclose(a.Z, c.Z))


def test_not_enough_loops():
    G, loops = circle()
    with pytest.raises(ValueError):
        make_candidates(G, loops, 10_000, 1, 20, 5.0, 0, 0, seed=0)


def test_loaders_and_writers(tmp_path):
    (tmp_path / "m.txt").write_text("0 0 0\n1 0 1.5707963267948966\n")
    G = load_manhattan_gt(tmp_path / "m.txt")
    assert np.allclose(G[1][:3, 3], [1, 0, 0]) and np.allclose(G[1][:2, :2], [[0, -1], [1, 0]])
    (tmp_path / "e.txt").write_text("EDGE2 0 1 1 0 0\nEDGE2 1 5 0 0 0\nEDGE2 5 1 0 0 0\nVERTEX2 1 0 0 0\n")
    assert load_loop_pairs(tmp_path / "e.txt").tolist() == [[5, 1]]
    assert np.allclose(path_length_along(G), [0, 1])
    write_trajectory(tmp_path / "t.txt", G)
    rows = np.loadtxt(tmp_path / "t.txt")
    assert rows.shape == (2, 12)
    G2, loops = circle()
    cs = make_candidates(G2, loops, 3, 2, 20, 5.0, 0, 0, seed=0)
    write_candidates(tmp_path / "c.txt", cs)
    lines = (tmp_path / "c.txt").read_text().splitlines()
    assert len(lines) == 5 and len(lines[0].split()) == 19
