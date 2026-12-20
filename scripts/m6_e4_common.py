"""M6 / E4: ATE on the frames that every variant of a sequence tracked.

ORB-SLAM2 writes no pose for frames where tracking is lost, and the variants lose
different frames, so per-run ATE is computed over different frame sets. This script
restricts every run to the common timestamps and aligns each one (SE(3), evo) on them.

Usage: python scripts/m6_e4_common.py configs/m6/e4.yaml
Writes <out_dir>/e4_common.csv.
"""
from __future__ import annotations

import copy
import csv
import sys
from pathlib import Path

import numpy as np
import yaml
from evo.core import metrics, sync
from evo.tools import file_interface

ROOT = Path(__file__).resolve().parents[1]


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    rows = []
    n_frames_total = {}
    for seq, s in cfg["sequences"].items():
        runs = sorted(d.parent for d in (ROOT / cfg["out_dir"] / seq).glob("*/ape.zip"))
        if not runs:
            continue
        gt = file_interface.read_tum_trajectory_file(str(ROOT / s["gt"]))
        n_frames = sum(1 for _ in open(ROOT / s["seq_dir"] / "times.txt"))
        est = {d.name.replace("_", "+"): file_interface.read_tum_trajectory_file(str(d / "CameraTrajectory.txt"))
               for d in runs}
        # timestamps are copied from the same times.txt, so exact match (rounded to 1 us)
        keys = {v: set(np.round(t.timestamps, 6)) for v, t in est.items()}
        common = set.intersection(*keys.values())
        for v, t in est.items():
            m = np.isin(np.round(t.timestamps, 6), sorted(common))
            tc = copy.deepcopy(t)
            tc.reduce_to_ids(np.flatnonzero(m))
            g, e = sync.associate_trajectories(gt, tc, max_diff=float(s["t_max_diff_s"]))
            e.align(g, correct_scale=False)
            ape = metrics.APE(metrics.PoseRelation.translation_part)
            ape.process_data((g, e))
            st = ape.get_all_statistics()
            rows.append(dict(sequence=seq, variant=v, n_frames=n_frames, tracked=len(t.timestamps),
                             tracked_pct=round(100 * len(t.timestamps) / n_frames, 1),
                             n_common=len(common), n_matched_gt=e.num_poses,
                             ate_rmse_common_m=round(st["rmse"], 4), ate_max_common_m=round(st["max"], 4)))
    out = ROOT / cfg["out_dir"] / "e4_common.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main(sys.argv[1])
