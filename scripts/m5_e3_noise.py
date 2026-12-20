"""M5 / E3: drift stress test (LOG M5.4, D15).

Usage: python scripts/m5_e3_noise.py configs/m5/e3.yaml [k ...]
Several seeds (M8 fix 2): if the config has `seeds: [base0, base1, ...]` the levels are run once per
base seed (seed = base*100 + level index, as E3), into out_dir/seed_<i>/k_<k>/; k = 0 (no noise) only
for seed index 0. Optional `only_seeds: [i, ...]` restricts the seed indices. Without `seeds` the
behaviour is unchanged (single `seed`, out_dir/k_<k>/).
For each noise level k (default: all in the config):
  1. replay both sequences, perturb each snapshot's odometry (src/synthetic/odometry_noise.py),
     recompute path length, V3 residual and ROVER score of every posed candidate;
  2. refit the drift model on the noisy final Warehouse trajectory (same settings as M4);
  3. run the unchanged E2 script on these inputs (gamma retuned on noisy Warehouse).
Outputs: out_dir/k_<k>/{<dataset>_table.csv, <dataset>_residuals.csv, drift/, e2/}, and
out_dir/e3_summary.csv over all levels. k = 0 must reproduce E2 (checked).
"""
from __future__ import annotations

import csv
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots  # noqa: E402
from geometry.se3 import inv  # noqa: E402
from synthetic.odometry_noise import perturb  # noqa: E402
from verifiers.adaptive import residual  # noqa: E402


def _score(args):
    X, i, j, T, with_scale, max_iter = args
    sys.path.insert(0, str(ROOT / "src"))
    from verifiers.rover import rover_score
    s = rover_score(X, i, j, T, with_scale=with_scale, max_iter=max_iter)
    return float(s.score), bool(s.converged), int(s.pgo.iterations)


def noisy_inputs(dcfg: dict, k: float, k_r: float, seed: int, cfg: dict, outdir: Path, name: str):
    """Write <name>_table.csv and <name>_residuals.csv for noise level k; return the final noisy snapshot."""
    dump = ROOT / dcfg["dump_dir"]
    cands = load_retrieval_candidates(dump)
    rows = list(csv.DictReader(open(ROOT / dcfg["retrieval_table"], newline="")))
    index = {(r["cur_kf_id"], r["cand_kf_id"]): n for n, r in enumerate(rows)}
    res_rows, jobs, last = [], [], None
    min_inl = int(cfg["min_inliers"])
    for snap in replay_snapshots(dump):
        last = snap
        cs = [c for c in cands.get(snap.attempt_kf_id, []) if c.pose_ok]
        if not cs:
            continue
        Y = perturb(snap.X, snap.kf_ids, k, k_r, seed)
        P = Y[:, :3, 3]
        for c in cs:
            i, j = snap.index(c.cur_kf_id), snap.index(c.cand_kf_id)
            lo, hi = min(i, j), max(i, j)
            L = float(np.sum(np.linalg.norm(np.diff(P[lo:hi + 1], axis=0), axis=1)))
            r = residual((inv(Y[i]) @ Y[j])[None], c.T_cm[None])[0]
            n = index[(str(c.cur_kf_id), str(c.cand_kf_id))]
            rows[n]["path_len_m"] = f"{L:.9g}"
            res_rows.append([c.cur_kf_id, c.cand_kf_id, f"{L:.9g}", *[f"{v:.9g}" for v in r]])
            if c.n_pnp_inliers >= min_inl:
                jobs.append((n, (Y, i, j, c.T_loop_cur, cfg["rover"]["with_scale"], int(cfg["rover"]["max_iter"]))))
    with ProcessPoolExecutor(int(cfg["workers"])) as ex:
        for (n, _), (s, cv, it) in zip(jobs, ex.map(_score, [a for _, a in jobs], chunksize=4)):
            rows[n].update(rover_score=f"{s:.9g}", rover_converged=int(cv), rover_pgo_iters=it, rover_time_ms="")
    with open(outdir / f"{name}_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    with open(outdir / f"{name}_residuals.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["cur_kf_id", "cand_kf_id", "path_len_m", "r_tx", "r_ty", "r_tz", "r_rx", "r_ry", "r_rz"])
        w.writerows(res_rows)
    return last, len(jobs)


def main(cfg_path: str, only: list[float]) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    (ROOT / cfg["out_dir"]).mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, ROOT / cfg["out_dir"] / "config.yaml")
    if "seeds" not in cfg:
        run_levels(cfg, only)
        return
    for si, base in enumerate(cfg["seeds"]):
        if "only_seeds" in cfg and si not in cfg["only_seeds"]:
            continue
        c = dict(cfg, seed=int(base), out_dir=f"{cfg['out_dir']}/seed_{si}")
        if si > 0:
            c["levels_k_m_per_sqrt_m"] = [k for k in cfg["levels_k_m_per_sqrt_m"] if k != 0]
        # keep the level index of the full list, so seed index 0 is exactly E3's seed derivation
        c["_level_index"] = {k: li for li, k in enumerate(cfg["levels_k_m_per_sqrt_m"])}
        (ROOT / c["out_dir"]).mkdir(parents=True, exist_ok=True)
        run_levels(c, only)


def run_levels(cfg: dict, only: list[float]) -> None:
    import m4_fit_drift
    import m5_e2_variants
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    dcfg = yaml.safe_load(open(ROOT / cfg["drift_config"]))
    e2cfg = yaml.safe_load(open(ROOT / cfg["e2_config"]))
    levels = cfg["levels_k_m_per_sqrt_m"]
    for li, k in enumerate(levels):
        if only and k not in only:
            continue
        k_r = k / float(cfg["rotation_k_divisor_m"])
        seed = int(cfg["seed"]) * 100 + cfg.get("_level_index", {}).get(k, li)
        lev = out / f"k_{k:g}"
        lev.mkdir(parents=True, exist_ok=True)
        print(f"== level k = {k} (rotation {k_r:g} rad/sqrt(m)), seed {seed}", flush=True)
        final, nw = noisy_inputs(cfg["datasets"]["warehouse_robot1"], k, k_r, seed, cfg, lev, "warehouse_robot1")
        _, ne = noisy_inputs(cfg["datasets"]["escalator"], k, k_r, seed, cfg, lev, "escalator")
        print(f"   scored warehouse {nw}, escalator {ne}", flush=True)
        Yf = perturb(final.X, final.kf_ids, k, k_r, seed)
        m4_fit_drift.fit_trajectory(Yf, final.kf_t, dcfg, lev / "drift")
        e2 = dict(e2cfg)
        e2["drift_fit"] = str((lev / "drift" / "fit.yaml").relative_to(ROOT)).replace("\\", "/")
        e2["tuning"] = dict(e2cfg["tuning"], retrieval_table=f"{cfg['out_dir']}/k_{k:g}/warehouse_robot1_table.csv",
                            residuals=f"{cfg['out_dir']}/k_{k:g}/warehouse_robot1_residuals.csv")
        e2["test"] = dict(e2cfg["test"], retrieval_table=f"{cfg['out_dir']}/k_{k:g}/escalator_table.csv",
                          residuals=f"{cfg['out_dir']}/k_{k:g}/escalator_residuals.csv")
        e2["out_dir"] = f"{cfg['out_dir']}/k_{k:g}/e2"
        e2["experiment"] = f"m5_e3_k_{k:g}"
        (lev / "e2_config.yaml").write_text(yaml.safe_dump(e2, sort_keys=False), newline="\n")
        m5_e2_variants.main(str(lev / "e2_config.yaml"))
    # summary over all levels present on disk
    rows = []
    for k in levels:
        lev = out / f"k_{k:g}"
        if not (lev / "e2" / "summary.yaml").exists():
            continue
        summ = yaml.safe_load(open(lev / "e2" / "summary.yaml"))
        tun = yaml.safe_load(open(lev / "e2" / "tuning.yaml"))
        fit = yaml.safe_load(open(lev / "drift" / "fit.yaml"))
        for setlab, vs in summ.items():
            if "/" not in setlab:
                continue
            for var, m in vs.items():
                rows.append(dict(k=k, set_label=setlab, variant=var, AP=m["AP"], MR=m["MR"], op_tp=m["op_tp"],
                                 op_fp=m["op_fp"], op_recall=m["op_recall"],
                                 gamma=tun["gamma"].get(var, {}).get("gamma", ""),
                                 drift_b=fit["translation_m"]["power"]["b"],
                                 drift_at_100m=float(fit["translation_m"]["power"]["a"]) * 100 ** float(fit["translation_m"]["power"]["b"])))
    with open(out / "e3_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(out / "e3_summary.csv")


if __name__ == "__main__":
    main(sys.argv[1], [float(a) for a in sys.argv[2:]])
