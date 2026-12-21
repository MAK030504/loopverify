"""Build the retrieval-stage candidate table (LOG.md M2.9): one row per consistent DBoW2
candidate, with its PnP pose statistics, ROVER score on the exact keyframe trajectory of its
attempt, path length and ground-truth label.

Usage: python scripts/m2_build_retrieval_table.py configs/m2/<experiment>.yaml
Writes cfg.out_dir/{config.yaml, retrieval_table.csv, summary.yaml}.
Candidates without a PnP pose (pose_ok == 0, or fewer than rover.min_inliers inliers) are kept in
the table with an empty ROVER score: no verifier can accept them, because there is no relative pose.
"""
import csv
import os
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.dump_io import gt_at  # noqa: E402
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots  # noqa: E402
from geometry.se3 import from_pq, inv, so3_log  # noqa: E402
from datasets.trajectory import load_tum  # noqa: E402
from labels.gt_labeller import Tolerance, label_pairs, pair_errors  # noqa: E402

FIELDS = [
    "cur_kf_id", "cand_kf_id", "cur_t", "cand_t", "n_kf_snapshot",
    "n_bow_matches", "n_bf_matches", "n_pnp_inliers", "pose_ok",
    "meas_dist_m", "est_dist_m", "path_len_m", "n_kf_between",
    "rover_score", "rover_converged", "rover_pgo_iters", "rover_time_ms",
    "gt_dist_m", "gt_angle_deg", "gt_dt_s", "gt_label", "gt_matched",
    "gt_rel_err_t_m", "gt_rel_err_r_deg",
]

# Fixed rotation from the GT pose frame to the ORB-SLAM2 camera frame (x right, y down, z forward).
# rx180: GT camera frame with y up and z backward (CSE / Isaac Sim), checked in LOG.md M2.9.
GT_TO_CAMERA = {"rx180": np.diag([1.0, -1.0, -1.0, 1.0])}
# fp_bodyimu_rot: FusionPortable v1 GT is in the body-IMU frame; camera orientation = R^T of frame_cam00's
# quaternion_sensor_bodyimu (20220209_calib). Checked on building_day (validation), LOG M8.10: relative
# rotations agree to 0.68 deg median (8.2 deg without it). The ~0.1 m lever arm is not detectable and is left out.
_q = [0.500292, 0.490181, -0.508467, 0.500889]   # qw, qx, qy, qz
_C = np.eye(4)
_C[:3, :3] = Rotation.from_quat([_q[1], _q[2], _q[3], _q[0]]).as_matrix().T
GT_TO_CAMERA["fp_bodyimu_rot"] = _C


def _score(args):
    X, i, j, T_loop_cur, with_scale, max_iter = args
    sys.path.insert(0, str(ROOT / "src"))
    from verifiers.rover import rover_score
    t0 = time.perf_counter()
    s = rover_score(X, i, j, T_loop_cur, with_scale=with_scale, max_iter=max_iter)
    return float(s.score), bool(s.converged), int(s.pgo.iterations), (time.perf_counter() - t0) * 1e3


def main(cfg_path):
    cfg = yaml.safe_load(Path(cfg_path).read_text())
    np.random.seed(cfg.get("seed", 0))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    dump = ROOT / cfg["dump_dir"]
    gt = load_tum(ROOT / cfg["gt_path"]) if cfg.get("gt_path") else None
    tol = Tolerance(**cfg["tolerance"])
    rv = cfg.get("rover", {})
    if rv.get("odo_info", "identity") != "identity" or rv.get("loop_info", "identity") != "identity":
        raise NotImplementedError("only identity information matrices are implemented")
    min_inl = int(rv.get("min_inliers", 0))
    workers = int(cfg.get("workers", max(1, (os.cpu_count() or 2) - 2)))
    C = GT_TO_CAMERA[cfg["gt_to_camera"]] if cfg.get("gt_to_camera") else None
    limit = cfg.get("max_attempts")   # optional, for quick development runs
    gt_dt = float(cfg.get("gt_max_dt_s", 0.02))   # largest |t_kf - t_GT| for a GT match
    # Optional global scale of the estimate vs GT, divided out of the measured translation before the GT
    # comparison only (gt_rel_err_*); ROVER scores are unaffected. LOG M8.10 (building_day, D18).
    est_scale = float(cfg.get("est_scale", 1.0))

    cands = load_retrieval_candidates(dump)
    selftest = load_retrieval_candidates(dump, "retrieval_selftest.csv")
    st_rows = []
    n_skip_selftest = n_skip_cand = 0
    rows, jobs = [], []
    n_att = 0
    seen = set()
    for snap in replay_snapshots(dump):
        seen.add(snap.attempt_kf_id)
        # Positive control: PnP pose vs the relative pose from tracking (same snapshot).
        for c in selftest.get(snap.attempt_kf_id, []):
            try:
                i, j = snap.index(c.cur_kf_id), snap.index(c.cand_kf_id)
            except KeyError:   # keyframe inserted by local mapping after the pose log was written
                n_skip_selftest += 1
                continue
            T_odo = inv(snap.X[i]) @ snap.X[j]          # candidate camera -> current camera
            st = dict(cur_kf_id=c.cur_kf_id, cand_kf_id=c.cand_kf_id, n_bf_matches=c.n_bf_matches,
                      n_pnp_inliers=c.n_pnp_inliers, pose_ok=int(c.pose_ok),
                      odo_dist_m=float(np.linalg.norm(T_odo[:3, 3])), err_t_m="", err_r_deg="")
            if c.pose_ok:
                E = inv(T_odo) @ c.T_cm
                st.update(err_t_m=float(np.linalg.norm(E[:3, 3])),
                          err_r_deg=float(np.degrees(np.linalg.norm(so3_log(E[:3, :3])))))
            st_rows.append(st)
        if snap.attempt_kf_id not in cands:
            continue
        n_att += 1
        if limit is not None and n_att > int(limit):
            break
        P = snap.X[:, :3, 3]
        for c in cands[snap.attempt_kf_id]:
            try:
                i, j = snap.index(c.cur_kf_id), snap.index(c.cand_kf_id)
            except KeyError:
                n_skip_cand += 1
                continue
            lo, hi = min(i, j), max(i, j)
            row = dict(cur_kf_id=c.cur_kf_id, cand_kf_id=c.cand_kf_id, cur_t=c.cur_t, cand_t=c.cand_t,
                       n_kf_snapshot=len(snap.kf_ids), n_bow_matches=c.n_bow_matches,
                       n_bf_matches=c.n_bf_matches, n_pnp_inliers=c.n_pnp_inliers, pose_ok=int(c.pose_ok),
                       meas_dist_m=float(np.linalg.norm(c.T_cm[:3, 3])) if c.pose_ok else "",
                       est_dist_m=float(np.linalg.norm(P[i] - P[j])),
                       path_len_m=float(np.sum(np.linalg.norm(np.diff(P[lo:hi + 1], axis=0), axis=1))),
                       n_kf_between=hi - lo, rover_score="", rover_converged="", rover_pgo_iters="",
                       rover_time_ms="", gt_dist_m="", gt_angle_deg="", gt_dt_s="", gt_label="", gt_matched=0,
                       gt_rel_err_t_m="", gt_rel_err_r_deg="")
            if gt is not None:
                a, b = gt_at(gt, c.cand_t, gt_dt), gt_at(gt, c.cur_t, gt_dt)
                if a is not None and b is not None:
                    dp, da, dt = pair_errors(gt, [a], [b])
                    row.update(gt_dist_m=float(dp[0]), gt_angle_deg=float(da[0]), gt_dt_s=float(dt[0]),
                               gt_label=int(label_pairs(gt, [a], [b], tol)[0]), gt_matched=1)
                    if C is not None and c.pose_ok:
                        Ga = from_pq(gt.p[a:a + 1], gt.q[a:a + 1])[0] @ C
                        Gb = from_pq(gt.p[b:b + 1], gt.q[b:b + 1])[0] @ C
                        Tm = c.T_cm.copy()
                        Tm[:3, 3] /= est_scale
                        E = inv(inv(Gb) @ Ga) @ Tm      # GT vs measured cand -> cur
                        row.update(gt_rel_err_t_m=float(np.linalg.norm(E[:3, 3])),
                                   gt_rel_err_r_deg=float(np.degrees(np.linalg.norm(so3_log(E[:3, :3])))))
            if c.pose_ok and c.n_pnp_inliers >= min_inl:
                jobs.append((len(rows), (snap.X, i, j, c.T_loop_cur, rv.get("with_scale", False),
                                         int(rv.get("max_iter", 100)))))
            rows.append(row)

    t0 = time.perf_counter()
    with ProcessPoolExecutor(max_workers=workers) as ex:
        for (k, _), res in zip(jobs, ex.map(_score, [a for _, a in jobs], chunksize=4)):
            rows[k].update(rover_score=res[0], rover_converged=int(res[1]), rover_pgo_iters=res[2],
                           rover_time_ms=res[3])
    wall = time.perf_counter() - t0

    with open(out / "retrieval_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    if st_rows:
        with open(out / "selftest.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(st_rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(st_rows)
    ok = [r for r in st_rows if r["pose_ok"] and r["n_pnp_inliers"] >= min_inl]
    selftest_summary = dict(
        n=len(st_rows), n_not_in_snapshot=n_skip_selftest, n_pose_ok_min_inliers=len(ok),
        inliers_median=float(np.median([r["n_pnp_inliers"] for r in st_rows])) if st_rows else None,
        odo_dist_m_median=float(np.median([r["odo_dist_m"] for r in st_rows])) if st_rows else None,
        err_t_m_median=float(np.median([r["err_t_m"] for r in ok])) if ok else None,
        err_t_m_p90=float(np.quantile([r["err_t_m"] for r in ok], 0.9)) if ok else None,
        err_r_deg_median=float(np.median([r["err_r_deg"] for r in ok])) if ok else None,
        err_r_deg_p90=float(np.quantile([r["err_r_deg"] for r in ok], 0.9)) if ok else None,
    )
    lab = [r for r in rows if r["gt_matched"]]
    scored = [r for r in rows if r["rover_score"] != ""]
    def cnt(rs, v): return int(sum(r["gt_label"] == v for r in rs))
    summary = dict(
        n_attempts=n_att, n_candidates=len(rows), n_candidates_not_in_snapshot=n_skip_cand,
        n_candidates_no_snapshot=(0 if limit is not None else
                                  sum(len(v) for k, v in cands.items() if k not in seen)),
        n_candidates_in_dump=sum(len(v) for v in cands.values()), n_gt_matched=len(lab),
        n_true=cnt(lab, 1), n_false=cnt(lab, 0),
        n_pose_ok=int(sum(r["pose_ok"] for r in rows)),
        n_scored=len(scored), n_scored_true=cnt(scored, 1), n_scored_false=cnt(scored, 0),
        n_rover_not_converged=int(sum(r["rover_converged"] == 0 for r in scored)),
        pnp_inliers_quantiles={q: float(np.quantile([r["n_pnp_inliers"] for r in rows], q / 100))
                               for q in (50, 90, 99, 100)} if rows else None,
        rover_time_ms_median=float(np.median([r["rover_time_ms"] for r in scored])) if scored else None,
        rover_wall_s=round(wall, 1), workers=workers,
        selftest_covisible_kf=selftest_summary,
        note="python offline scorer timing; not comparable with C++ runtime (E5)",
    )
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summary, sort_keys=False))


if __name__ == "__main__":
    main(sys.argv[1])
