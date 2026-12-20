"""M7: check loopverify_batch (C++) against the Python ROVER reference on E6 candidates.

Takes, per graph, the candidates with the smallest current index (small snapshots, so the Python
solver is fast) from one test set at each drift level, and compares the ROVER score.
Usage: python scripts/m7_batch_check.py configs/m7/e6.yaml [n_per_set]
Writes <out_dir>/batch_check.csv.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from geometry.se3 import inv  # noqa: E402
from m7_e6 import set_dir  # noqa: E402
from verifiers.rover import rover_score  # noqa: E402


def main(cfg_path: str, n: int) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    seed = cfg["seeds"]["test"][0]
    rows = []
    for graph in cfg["graphs"]:
        for k in cfg["levels"]:
            d = set_dir(cfg, graph, k, seed)
            X = np.loadtxt(d / "traj.txt").reshape(-1, 3, 4)
            X = np.concatenate([X, np.tile([[[0, 0, 0, 1.0]]], (len(X), 1, 1))], axis=1)
            cands = [l.split() for l in open(d / "cands.txt")]
            cpp = {int(p[0]): p for p in (l.split() for l in open(d / "scores.txt"))}
            order = sorted(cands, key=lambda p: int(p[1]))
            picked = [p for p in order if int(p[0]) < 100][:n // 2] + [p for p in order if int(p[0]) >= 100][:n - n // 2]
            for p in picked:
                q, i, j = int(p[0]), int(p[1]), int(p[2])
                Tcm = np.array(list(map(float, p[3:19]))).reshape(4, 4)
                r = rover_score(X[: i + 1], i, j, inv(Tcm), max_iter=int(cfg["max_iter"]))
                c = cpp[q]
                rows.append(dict(graph=graph, k=k, seed=seed, id=q, cur=i, loop=j, label=int(q < 100),
                                 py_score=r.score, py_conv=int(r.converged), cpp_score=float(c[1]),
                                 cpp_conv=int(c[2]), abs_diff=abs(r.score - float(c[1]))))
                print(rows[-1], flush=True)
    out = ROOT / cfg["out_dir"] / "batch_check.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    d = np.array([r["abs_diff"] for r in rows if r["py_conv"] and r["cpp_conv"]])
    print(f"n={len(rows)} converged both={len(d)} conv agree={sum(r['py_conv'] == r['cpp_conv'] for r in rows)} "
          f"max |diff|={d.max():.3g} median={np.median(d):.3g}")


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 4)
