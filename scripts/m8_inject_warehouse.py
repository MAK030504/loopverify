"""M8 fix 4a: injected false loops on the Warehouse validation sequence (same rule as E6, D17).

E2 tuned gamma on Warehouse's own wrong constraints, which are all far off, so the tuned threshold
was very loose on Escalator (108 of 109 false loops accepted). This adds harder negatives to the
validation set without touching the test set: a loop-detection attempt of the Warehouse VO run is
drawn uniformly among those with an eligible earlier keyframe (more than d_far apart by ground truth,
at least min_kf_gap keyframes and min_time_gap_s earlier), then that keyframe uniformly; the false
loop joins the attempt's current keyframe to it, and carries the measured relative pose (T_cm) of a randomly chosen real posed
Warehouse retrieval candidate (what a real aliased match measured). Each is scored with ROVER
(Python, same settings as the M2 tables) on the trajectory snapshot of its attempt.

Usage: python scripts/m8_inject_warehouse.py configs/m8/inject_warehouse.yaml [workers]
Writes, per d_far setting, <out_dir>/dfar_<d>/{injected_table.csv, injected_residuals.csv} in the
column layout of the M2 retrieval table and of scripts/m5_residuals.py, so E2's loader reads them.
"""
from __future__ import annotations

import csv
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots  # noqa: E402
from datasets.trajectory import load_tum  # noqa: E402
from geometry.se3 import from_pq, inv, so3_log  # noqa: E402
from labels.gt_labeller import pair_errors  # noqa: E402
from verifiers.adaptive import residual  # noqa: E402

GT_TO_CAMERA = {"rx180": np.diag([1.0, -1.0, -1.0, 1.0])}


def _score(args):
    X, i, j, T_loop_cur, max_iter = args
    from verifiers.rover import rover_score
    t0 = time.perf_counter()
    s = rover_score(X, i, j, T_loop_cur, with_scale=False, max_iter=max_iter)
    return float(s.score), bool(s.converged), int(s.pgo.iterations), (time.perf_counter() - t0) * 1e3


def main(cfg_path: str, workers: int | None) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out_root = ROOT / cfg["out_dir"]
    out_root.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out_root / "config.yaml")
    dump = ROOT / cfg["dump_dir"]
    gt = load_tum(ROOT / cfg["gt_path"])
    C = GT_TO_CAMERA[cfg["gt_to_camera"]]
    gdt = float(cfg["gt_max_dt_s"])
    cands = load_retrieval_candidates(dump)
    # measured offsets to copy: real posed candidates with a usable pose (as in the M2 table)
    offsets = [c for v in cands.values() for c in v if c.pose_ok and c.n_pnp_inliers >= int(cfg["min_inliers"])]
    # Pass 1: per attempt, the eligible earlier keyframes (GT distance > d_far, keyframe and time gap).
    def gt_idx(t):
        k = np.clip(np.searchsorted(gt.t, t), 1, len(gt.t) - 1)
        k = np.where(np.abs(gt.t[k - 1] - t) < np.abs(gt.t[k] - t), k - 1, k)
        return np.where(np.abs(gt.t[k] - t) <= gdt, k, -1)
    elig = {d: [] for d in cfg["d_far_m"]}     # (attempt order, i, eligible j array)
    for si, sn in enumerate(replay_snapshots(dump)):
        ids = sn.kf_ids.tolist()
        if sn.attempt_kf_id not in ids:
            continue
        i = ids.index(sn.attempt_kf_id)
        g = gt_idx(sn.kf_t[: i + 1])
        if g[i] < 0:
            continue
        j = np.arange(0, max(0, i - int(cfg["min_kf_gap"]) + 1))
        j = j[(sn.kf_t[i] - sn.kf_t[j] >= float(cfg["min_time_gap_s"])) & (g[j] >= 0)]
        if not len(j):
            continue
        dist = np.linalg.norm(gt.p[g[j]] - gt.p[g[i]], axis=1)
        for d in cfg["d_far_m"]:
            jj = j[dist > float(d)]
            if len(jj):
                elig[d].append((si, i, jj))
    # Sample: attempt uniformly among those with an eligible keyframe, then the keyframe uniformly.
    plan = {}
    for d in cfg["d_far_m"]:
        rng = np.random.default_rng([int(cfg["seed"]), int(round(1000 * float(d)))])
        picks = []
        for _ in range(int(cfg["n_inject"])):
            si, i, jj = elig[d][int(rng.integers(len(elig[d])))]
            picks.append((si, i, int(jj[int(rng.integers(len(jj)))]), int(rng.integers(len(offsets)))))
        plan[d] = (picks, sum(len(e[2]) for e in elig[d]), len(elig[d]))
    need = {si for d in plan for si, *_ in plan[d][0]}
    # Pass 2: keep only the snapshots that were picked.
    snaps = {si: sn for si, sn in enumerate(replay_snapshots(dump)) if si in need}
    for d_far in cfg["d_far_m"]:
        picks, n_pairs, n_att = plan[d_far]
        rows, res_rows, jobs = [], [], []
        for q, (si, i, j, oi) in enumerate(picks):
            sn = snaps[si]
            src = offsets[oi]
            gi, gj = (int(x) for x in gt_idx(np.array([sn.kf_t[i], sn.kf_t[j]])))
            T_cm = src.T_cm
            P = sn.X[:, :3, 3]
            L = float(np.sum(np.linalg.norm(np.diff(P[j:i + 1], axis=0), axis=1)))
            dp, da, dt = pair_errors(gt, [gj], [gi])
            Ga = from_pq(gt.p[gj:gj + 1], gt.q[gj:gj + 1])[0] @ C
            Gb = from_pq(gt.p[gi:gi + 1], gt.q[gi:gi + 1])[0] @ C
            E = inv(inv(Gb) @ Ga) @ T_cm
            rows.append(dict(cur_kf_id=int(sn.kf_ids[i]), cand_kf_id=int(sn.kf_ids[j]), cur_t=sn.kf_t[i],
                             cand_t=sn.kf_t[j], n_kf_snapshot=len(sn.kf_ids), n_pnp_inliers=src.n_pnp_inliers,
                             pose_ok=1, source_cur_kf_id=src.cur_kf_id, source_cand_kf_id=src.cand_kf_id,
                             meas_dist_m=float(np.linalg.norm(T_cm[:3, 3])),
                             est_dist_m=float(np.linalg.norm(P[i] - P[j])), path_len_m=L, n_kf_between=i - j,
                             rover_score="", rover_converged="", rover_pgo_iters="", rover_time_ms="",
                             gt_dist_m=float(dp[0]), gt_angle_deg=float(da[0]), gt_dt_s=float(dt[0]),
                             gt_label=0, gt_matched=1, gt_rel_err_t_m=float(np.linalg.norm(E[:3, 3])),
                             gt_rel_err_r_deg=float(np.degrees(np.linalg.norm(so3_log(E[:3, :3]))))))
            r = residual((inv(sn.X[i]) @ sn.X[j])[None], T_cm[None])[0]
            res_rows.append([rows[-1]["cur_kf_id"], rows[-1]["cand_kf_id"], f"{L:.9g}", *[f"{v:.9g}" for v in r]])
            jobs.append((q, (sn.X, i, j, inv(T_cm), int(cfg["max_iter"]))))
        with ProcessPoolExecutor(workers or int(cfg["workers"])) as ex:
            for (q, _), (s, conv, it, ms) in zip(jobs, ex.map(_score, [a for _, a in jobs], chunksize=2)):
                rows[q].update(rover_score=s, rover_converged=int(conv), rover_pgo_iters=it,
                               rover_time_ms=round(ms, 1))
        od = out_root / f"dfar_{d_far:g}"
        od.mkdir(parents=True, exist_ok=True)
        with open(od / "injected_table.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(rows)
        with open(od / "injected_residuals.csv", "w", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(["cur_kf_id", "cand_kf_id", "path_len_m", "r_tx", "r_ty", "r_tz", "r_rx", "r_ry", "r_rz"])
            w.writerows(res_rows)
        sc = np.array([r["rover_score"] for r in rows], float)
        cv = np.array([r["rover_converged"] for r in rows], bool)
        print(f"d_far {d_far}: eligible pairs {n_pairs} over {n_att} attempts, injected {len(rows)}, converged {cv.sum()}, "
              f"score min/median {np.nanmin(sc[cv]):.3f}/{np.nanmedian(sc[cv]):.3f}", flush=True)


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else None)
