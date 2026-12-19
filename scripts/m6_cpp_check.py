"""M6: compare the C++ verifier with the Python reference on sampled real candidates.

Usage: python scripts/m6_cpp_check.py configs/m6/cpp_check.yaml
Samples posed candidates (seeded) from the M2 retrieval tables, writes one case file each
(snapshot poses, indices, T_cm), runs Examples/Tools/loopverify_score in the Docker image twice
(V0: ROVER score; V3: Mahalanobis distance with the M4 power models) and compares with the
scores in the tables and with the Python residual. Writes comparison.csv and summary.yaml.
"""
from __future__ import annotations

import csv
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from candidates.retrieval_io import load_retrieval_candidates, replay_snapshots  # noqa: E402
from geometry.se3 import inv  # noqa: E402
from uncertainty.drift import DriftModel, covariance  # noqa: E402
from verifiers.adaptive import mahalanobis, residual  # noqa: E402


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    cases = out / "cases"
    if cases.exists():
        shutil.rmtree(cases)
    cases.mkdir(parents=True)
    shutil.copy(cfg_path, out / "config.yaml")
    fit = yaml.safe_load(open(ROOT / cfg["drift_fit"]))
    tr = DriftModel.from_dict(fit["translation_m"]["power"])
    ro = DriftModel.from_dict(fit["rotation_deg"]["power"])
    rng = np.random.default_rng(int(cfg["seed"]))
    ref = {}
    for name, d in cfg["datasets"].items():
        rows = [r for r in csv.DictReader(open(ROOT / d["retrieval_table"], newline=""))
                if r["pose_ok"] == "1" and int(r["n_pnp_inliers"]) >= int(cfg["min_inliers"])]
        pick = rng.choice(len(rows), size=min(int(cfg["n_per_dataset"][name]), len(rows)), replace=False)
        want = {(int(rows[k]["cur_kf_id"]), int(rows[k]["cand_kf_id"])): rows[k] for k in pick}
        cands = load_retrieval_candidates(ROOT / d["dump_dir"])
        for snap in replay_snapshots(ROOT / d["dump_dir"]):
            for c in cands.get(snap.attempt_kf_id, []):
                key = (c.cur_kf_id, c.cand_kf_id)
                if key not in want or not c.pose_ok:
                    continue
                i, j = snap.index(c.cur_kf_id), snap.index(c.cand_kf_id)
                f = cases / f"{name}_{c.cur_kf_id}_{c.cand_kf_id}.txt"
                with open(f, "w", newline="\n") as h:
                    h.write(f"{i} {j} {len(snap.X)}\n")
                    h.write(" ".join(f"{v:.17g}" for v in c.T_cm.ravel()) + "\n")
                    for X in snap.X:
                        h.write(" ".join(f"{v:.17g}" for v in X[:3].ravel()) + "\n")
                L = float(want[key]["path_len_m"])
                r = residual((inv(snap.X[i]) @ snap.X[j])[None], c.T_cm[None])[0]
                m = float(mahalanobis(r[None], covariance(L, tr, ro))[0])
                ref[f.name] = dict(dataset=name, n_kf=len(snap.X), py_score=float(want[key]["rover_score"]),
                                   py_converged=int(want[key]["rover_converged"]), py_path_len=L, py_mahalanobis=m)
    env = {"V0": ["-e", "LOOPVERIFY_VERIFIER=V0"],
           "V3": ["-e", "LOOPVERIFY_VERIFIER=V3", "-e", "LOOPVERIFY_TRANS_KIND=power",
                  "-e", f"LOOPVERIFY_TRANS_A={tr.a!r}", "-e", f"LOOPVERIFY_TRANS_B={tr.b!r}",
                  "-e", "LOOPVERIFY_ROT_KIND=power", "-e", f"LOOPVERIFY_ROT_A={ro.a!r}",
                  "-e", f"LOOPVERIFY_ROT_B={ro.b!r}"]}
    names = sorted(ref)
    for var, e in env.items():
        cmd = ["docker", "run", "--rm", "-v", f"{cases.as_posix()}:/cases:ro", *e, cfg["image"],
               "/opt/ORB_SLAM2/Examples/Tools/loopverify_score", *[f"/cases/{n}" for n in names]]
        txt = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
        for line in txt.strip().splitlines():
            f, s, cv, it, L, m, acc, ms = line.split()
            q = ref[Path(f).name]
            if var == "V0":
                q.update(cpp_score=float(s), cpp_converged=int(cv), cpp_iters=int(it), cpp_path_len=float(L),
                         cpp_time_ms=float(ms))
            else:
                q.update(cpp_mahalanobis=float(m))
    rows = [dict(case=n, **ref[n]) for n in names]
    with open(out / "comparison.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    both = [r for r in rows if r["py_converged"] and r["cpp_converged"]]
    ds = np.array([abs(r["cpp_score"] - r["py_score"]) for r in both])
    summ = {
        "n_cases": len(rows),
        "convergence_agree": int(sum(r["py_converged"] == r["cpp_converged"] for r in rows)),
        "score_abs_diff_max_m": float(ds.max()) if len(ds) else None,
        "score_abs_diff_median_m": float(np.median(ds)) if len(ds) else None,
        "path_len_abs_diff_max_m": float(max(abs(r["cpp_path_len"] - r["py_path_len"]) for r in rows)),
        "mahalanobis_rel_diff_max": float(max(abs(r["cpp_mahalanobis"] - r["py_mahalanobis"])
                                              / max(abs(r["py_mahalanobis"]), 1e-12) for r in rows)),
        "decision_v0_agree_at_0.5": int(sum(((r["py_converged"] and r["py_score"] <= 0.5)
                                            == (r["cpp_converged"] and r["cpp_score"] <= 0.5)) for r in rows)),
        "cpp_time_ms_median": float(np.median([r["cpp_time_ms"] for r in rows])),
        "cpp_time_ms_max": float(max(r["cpp_time_ms"] for r in rows)),
        "n_kf_max": int(max(r["n_kf"] for r in rows)),
    }
    (out / "summary.yaml").write_text(yaml.safe_dump(summ, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summ, sort_keys=False))


if __name__ == "__main__":
    main(sys.argv[1])
