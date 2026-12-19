"""Replay of kf_pose_log.csv and parsing of retrieval_candidates.csv (LOG.md M2.9)."""
import numpy as np

from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots

LOG = """attempt_kf_id,kf_id,t,bad,tx,ty,tz,qx,qy,qz,qw
10,0,0.0,0,0,0,0,0,0,0,1
10,1,0.1,0,1,0,0,0,0,0,1
10,2,0.2,0,2,0,0,0,0,0,1
14,1,0.1,0,1.5,0,0,0,0,0,1
14,4,0.4,0,4,0,0,0,0,0,1
20,2,0.2,1,0,0,0,0,0,0,1
20,7,0.7,0,7,0,0,0,0,0,1
"""

CANDS = """cur_kf_id,cur_t,cand_kf_id,cand_t,n_bow_matches,n_bf_matches,n_pnp_inliers,pose_ok,r00,r01,r02,r10,r11,r12,r20,r21,r22,t0,t1,t2
14,1.4,0,0.0,3,25,12,1,1,0,0,0,1,0,0,0,1,0.5,0,0
14,1.4,1,0.1,2,4,0,0,1,0,0,0,1,0,0,0,1,0,0,0
"""


def test_replay(tmp_path):
    (tmp_path / "kf_pose_log.csv").write_text(LOG, newline="\n")
    snaps = list(replay_snapshots(tmp_path))
    assert [s.attempt_kf_id for s in snaps] == [10, 14, 20]
    assert snaps[0].kf_ids.tolist() == [0, 1, 2]
    # attempt 14: keyframe 1 moved, keyframe 4 added
    assert snaps[1].kf_ids.tolist() == [0, 1, 2, 4]
    assert np.allclose(snaps[1].X[1][:3, 3], [1.5, 0, 0])
    # earlier snapshot is not changed by later rows
    assert np.allclose(snaps[0].X[1][:3, 3], [1, 0, 0])
    # attempt 20: keyframe 2 became bad
    assert snaps[2].kf_ids.tolist() == [0, 1, 4, 7]
    assert snaps[2].index(7) == 3


def test_candidates(tmp_path):
    (tmp_path / "retrieval_candidates.csv").write_text(CANDS, newline="\n")
    c = load_retrieval_candidates(tmp_path)
    assert list(c) == [14] and len(c[14]) == 2
    a, b = c[14]
    assert a.pose_ok and a.n_pnp_inliers == 12 and not b.pose_ok
    # T_loop_cur is the inverse of T_cm (candidate camera -> current camera)
    assert np.allclose(a.T_loop_cur[:3, 3], [-0.5, 0, 0])


def test_replay_attempt_without_rows_reuses_previous_trajectory(tmp_path):
    (tmp_path / "kf_pose_log.csv").write_text(LOG, newline="\n")
    # attempt 12 changed no pose, so it has no rows in the log
    (tmp_path / "attempts.csv").write_text(
        "cur_kf_id,cur_t,n_consistent_candidates,candidate_kf_ids,sim3_match,matched_kf_id\n"
        "10,1.0,1,0,0,-1\n12,1.2,1,0,0,-1\n14,1.4,1,0,0,-1\n20,2.0,1,0,0,-1\n", newline="\n")
    snaps = list(replay_snapshots(tmp_path))
    assert [s.attempt_kf_id for s in snaps] == [10, 12, 14, 20]
    assert snaps[1].kf_ids.tolist() == snaps[0].kf_ids.tolist()
    assert np.allclose(snaps[1].X, snaps[0].X)
    assert snaps[2].kf_ids.tolist() == [0, 1, 2, 4]


def test_replay_rejects_log_out_of_attempt_order(tmp_path):
    (tmp_path / "kf_pose_log.csv").write_text(LOG, newline="\n")
    (tmp_path / "attempts.csv").write_text(
        "cur_kf_id,cur_t,n_consistent_candidates,candidate_kf_ids,sim3_match,matched_kf_id\n"
        "10,1.0,1,0,0,-1\n20,2.0,1,0,0,-1\n14,1.4,1,0,0,-1\n", newline="\n")
    import pytest
    with pytest.raises(ValueError):
        list(replay_snapshots(tmp_path))
