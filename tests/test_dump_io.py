"""Round trip: write a dump in the patched ORB-SLAM2's format, reload, score, label, reload table."""
import numpy as np
import pytest

from candidates.dump_io import TABLE_FIELDS, candidate_row, load_dump, read_table, write_table
from datasets.trajectory import Trajectory
from geometry.se3 import inv
from labels.gt_labeller import Tolerance
from verifiers.rover import rover_score
from scipy.spatial.transform import Rotation as Rot


def write_fake_dump(d, X, ids, ts, cur, loop, T_cm, ninl=50, ntot=60):
    d.mkdir(parents=True, exist_ok=True)
    R, t = T_cm[:3, :3], T_cm[:3, 3]
    hdr = "event,cur_kf_id,cur_t,loop_kf_id,loop_t,n_sim3_inliers,n_total_matches,s," + \
          ",".join(f"r{r}{c}" for r in range(3) for c in range(3)) + ",t0,t1,t2\n"
    ints = [0, int(ids[cur])]
    vals = ints + [float(ts[cur]), int(ids[loop]), float(ts[loop]), ninl, ntot, 1.0, *map(float, R.ravel()), *map(float, t)]
    (d / "candidates.csv").write_text(hdr + ",".join(repr(v) for v in vals) + "\n")
    q = Rot.from_matrix(X[:, :3, :3]).as_quat()
    with open(d / "traj_00000.txt", "w") as f:
        f.write("# kf_id t tx ty tz qx qy qz qw (Twc, camera-to-world)\n")
        for k in np.random.default_rng(0).permutation(len(X)):  # unsorted on purpose
            f.write(" ".join(repr(v) for v in [int(ids[k]), float(ts[k]), *map(float, X[k, :3, 3]), *map(float, q[k])]) + "\n")


def test_dump_roundtrip_score_and_label(tmp_path):
    # Straight out-and-back path: pose 19 returns to pose 0's place.
    n = 20
    X = np.tile(np.eye(4), (n, 1, 1))
    X[:10, 0, 3] = np.arange(10)
    X[10:, 0, 3] = np.arange(9, -1, -1)
    ids = np.arange(n) * 3 + 5            # keyframe ids need not be contiguous
    ts = 100.0 + np.arange(n) * 2.0
    cur, loop = 19, 0
    T_cm = inv(X[cur]) @ X[loop]          # loop cam -> current cam
    write_fake_dump(tmp_path / "dump", X, ids, ts, cur, loop, T_cm)

    cands = load_dump(tmp_path / "dump")
    assert len(cands) == 1
    c = cands[0]
    assert (c.i_cur, c.j_loop) == (cur, loop)
    np.testing.assert_allclose(c.X[:, :3, 3], X[:, :3, 3], atol=1e-12)
    np.testing.assert_allclose(c.T_loop_cur, inv(X[loop]) @ X[cur], atol=1e-12)

    gt = Trajectory(ts, X[:, :3, 3], np.tile([0, 0, 0, 1.0], (n, 1)))
    row = candidate_row(c, gt, Tolerance(1.0, 30, 10), lambda cc: rover_score(cc.X, cc.i_cur, cc.j_loop, cc.T_loop_cur))
    assert row["gt_label"] == 1 and row["gt_matched"] == 1
    assert row["rover_score"] == pytest.approx(0.0, abs=1e-6)  # consistent loop: no change
    assert row["path_len_m"] == pytest.approx(18.0)
    write_table([row], tmp_path / "table.csv")
    back = read_table(tmp_path / "table.csv")
    assert list(back[0]) == TABLE_FIELDS and int(back[0]["gt_label"]) == 1


def test_missing_snapshot_keyframe_raises(tmp_path):
    X = np.tile(np.eye(4), (5, 1, 1))
    X[:, 0, 3] = np.arange(5)
    write_fake_dump(tmp_path / "d", X, np.arange(5), np.arange(5.0), 4, 0, np.eye(4))
    txt = (tmp_path / "d" / "traj_00000.txt").read_text().splitlines()
    (tmp_path / "d" / "traj_00000.txt").write_text("\n".join(l for l in txt if not l.startswith("0 ")) + "\n")
    with pytest.raises(ValueError, match="missing"):
        load_dump(tmp_path / "d")


def test_empty_dump_dir(tmp_path):
    assert load_dump(tmp_path) == []
