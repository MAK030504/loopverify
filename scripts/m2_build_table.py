"""Build the candidate table from a dump: ROVER score, path length, GT label.

Usage: python scripts/m2_build_table.py configs/m2/<experiment>.yaml
Writes cfg.out_dir/{config.yaml, candidates_table.csv, summary.yaml}.
"""
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.dump_io import candidate_row, load_dump, write_table  # noqa: E402
from datasets.trajectory import load_tum  # noqa: E402
from labels.gt_labeller import Tolerance  # noqa: E402
from verifiers.rover import rover_score  # noqa: E402


def main(cfg_path):
    cfg = yaml.safe_load(Path(cfg_path).read_text())
    np.random.seed(cfg.get("seed", 0))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(cfg_path, out / "config.yaml")
    cands = load_dump(ROOT / cfg["dump_dir"])
    gt = load_tum(ROOT / cfg["gt_path"]) if cfg.get("gt_path") else None
    tol = Tolerance(**cfg["tolerance"]) if cfg.get("tolerance") else None
    rv = cfg.get("rover", {})
    if rv.get("odo_info", "identity") != "identity" or rv.get("loop_info", "identity") != "identity":
        raise NotImplementedError("only identity information matrices are implemented")

    times = []
    def score(c):
        t0 = time.perf_counter()
        s = rover_score(c.X, c.i_cur, c.j_loop, c.T_loop_cur, with_scale=rv.get("with_scale", False))
        times.append(time.perf_counter() - t0)
        return s

    # gt_max_dt_s: largest |t_keyframe - t_GT| for a GT match; default 0.02 s (120 Hz Warehouse GT).
    gt_dt = float(cfg.get("gt_max_dt_s", 0.02))
    rows = [candidate_row(c, gt, tol, score, gt_dt) for c in cands]
    write_table(rows, out / "candidates_table.csv")
    lab = [r for r in rows if r["gt_matched"]]
    summary = dict(
        n_candidates=len(rows),
        n_passes_gv40=int(sum(r["passes_gv40"] for r in rows)),
        n_gt_matched=len(lab),
        n_true=int(sum(r["gt_label"] == 1 for r in lab)),
        n_false=int(sum(r["gt_label"] == 0 for r in lab)),
        n_true_gv40=int(sum(r["gt_label"] == 1 and r["passes_gv40"] for r in lab)),
        n_false_gv40=int(sum(r["gt_label"] == 0 and r["passes_gv40"] for r in lab)),
        n_rover_not_converged=int(sum(not r["rover_converged"] for r in rows)),
        rover_time_ms_median=float(np.median(times) * 1e3) if times else None,
        note="python offline scorer timing; not comparable with C++ runtime (E5)",
    )
    (out / "summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summary, sort_keys=False))


if __name__ == "__main__":
    main(sys.argv[1])
