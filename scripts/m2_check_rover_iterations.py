"""M2.9 check: re-score the candidates whose ROVER PGO did not converge in 100 iterations, with 1000.

Usage: python scripts/m2_check_rover_iterations.py <repo root> [<run dir>]
  run dir: relative to the repo root, default results/m2/warehouse_robot1_vo
"""
import csv, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
ROOT = Path(sys.argv[1]); sys.path.insert(0, str(ROOT / "src"))
import numpy as np
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots

def run(a):
    sys.path.insert(0, str(ROOT / "src"))
    from verifiers.rover import rover_score
    X, i, j, T = a
    s = rover_score(X, i, j, T, with_scale=False, max_iter=1000)
    return float(s.score), bool(s.converged), int(s.pgo.iterations)

if __name__ == "__main__":
    run_dir = ROOT / (sys.argv[2] if len(sys.argv) > 2 else "results/m2/warehouse_robot1_vo")
    tab = run_dir / "retrieval_table/retrieval_table.csv"
    nc = {(int(x["cur_kf_id"]), int(x["cand_kf_id"])) for x in csv.DictReader(open(tab)) if x["rover_converged"] == "0"}
    dump = run_dir / "candidates"
    cands = load_retrieval_candidates(dump); jobs = []
    for snap in replay_snapshots(dump):
        for c in cands.get(snap.attempt_kf_id, []):
            if (c.cur_kf_id, c.cand_kf_id) in nc:
                jobs.append((snap.X, snap.index(c.cur_kf_id), snap.index(c.cand_kf_id), c.T_loop_cur))
    with ProcessPoolExecutor(6) as ex:
        res = list(ex.map(run, jobs))
    sc = np.array([r[0] for r in res]); cv = np.array([r[1] for r in res]); it = np.array([r[2] for r in res])
    print(f"{len(res)} re-run with max_iter=1000: converged {cv.sum()}, iterations median {np.median(it):.0f} max {it.max()}")
    if cv.any():
        print(f"scores of converged: min {sc[cv].min():.3f} median {np.median(sc[cv]):.3f}; accepted at 0.5: {(sc[cv] <= 0.5).sum()}")
