"""M7: sensitivity of E6 to the PGO iteration cap (review finding A2).

Re-scores, with a higher iteration limit, every E6 candidate whose PGO hit the 100-iteration cap,
then counts how many decisions of V0, V0-tuned, V1 and V2 at their tuned E6 operating points would
change on the test seeds (main setting, 100 true + 100 false, same-graph tuning; thresholds and
drift models exactly as in E6, which keeps the cap at 100 for tuning).
Usage: python scripts/m7_e6_itercheck.py configs/m7/e6.yaml prepare
       LOOPVERIFY_REMOTE=user@host python scripts/m7_e6_itercheck.py configs/m7/e6.yaml score
       python scripts/m7_e6_itercheck.py configs/m7/e6.yaml evaluate [n_false, default main_false_count]
Writes <out_dir>/itercheck/{sets/.../capped.txt, sets/.../scores_1000.txt, itercheck_<n>.csv, summary_<n>.yaml}.
"""
from __future__ import annotations

import csv
import os
import subprocess
import sys
import tarfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from m7_e6 import all_seeds, conf_for, fit_drift, load_set, set_dir, subset, tune  # noqa: E402

SSH = ["ssh", "-o", "BatchMode=yes"]
MAX_ITER = 1000


def rel(cfg, graph, k, seed) -> str:
    return f"sets/{graph}/k_{k}/s{seed}"


def prepare(cfg):
    base = ROOT / cfg["out_dir"] / "itercheck"
    n = 0
    for graph in cfg["graphs"]:
        for k in cfg["levels"]:
            for seed in all_seeds(cfg):
                d = set_dir(cfg, graph, k, seed)
                capped = {int(p[0]) for p in (l.split() for l in open(d / "scores.txt")) if p[2] == "0"}
                o = base / rel(cfg, graph, k, seed)
                o.mkdir(parents=True, exist_ok=True)
                lines = [l for l in open(d / "cands.txt") if int(l.split()[0]) in capped]
                (o / "capped.txt").write_text("".join(lines), newline="\n")
                n += len(lines)
    print("capped candidates:", n)


def score(cfg):
    host = os.environ.get("LOOPVERIFY_REMOTE")
    if not host:
        raise SystemExit("set LOOPVERIFY_REMOTE=user@host")
    base = ROOT / cfg["out_dir"] / "itercheck"
    rd = cfg["remote"]["dir"]          # the E6 remote dir: binary and trajectories are already there
    jobs = int(cfg["remote"]["jobs"])
    tgz = base / "capped.tgz"
    with tarfile.open(tgz, "w:gz") as t:
        for p in sorted(base.glob("sets/*/*/*/capped.txt")):
            t.add(p, arcname=p.relative_to(base).as_posix())
    script = (f"cd ~/{rd} && tar xzf ~/{rd}_capped.tgz && export LOOPVERIFY_MAX_ITER={MAX_ITER} && "
              f"for d in $(find sets -name capped.txt -printf '%h\\n' | sort); do for s in $(seq 0 {jobs - 1}); do "
              f"echo \"$d $s\"; done; done | xargs -P {jobs} -n 2 sh -c "
              f"'./loopverify_batch \"$0/traj.txt\" \"$0/capped.txt\" \"$1\" {jobs} > \"$0/cpart_$1.txt\"' && "
              f"for d in $(find sets -name capped.txt -printf '%h\\n'); do cat $d/cpart_*.txt | sort -n > $d/scores_{MAX_ITER}.txt; "
              f"rm $d/cpart_*.txt; done && tar czf ~/{rd}_capped_scores.tgz $(find sets -name scores_{MAX_ITER}.txt)")
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", str(tgz), f"{host}:{rd}_capped.tgz"], check=True)
    subprocess.run(SSH + [host, script], check=True)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", f"{host}:{rd}_capped_scores.tgz", str(base / "scores.tgz")],
                   check=True)
    with tarfile.open(base / "scores.tgz") as t:
        t.extractall(base, filter="data")


def evaluate(cfg):
    base = ROOT / cfg["out_dir"] / "itercheck"
    npool = int(cfg["candidates"]["n_false_pool"])
    nf = int(sys.argv[3]) if len(sys.argv) > 3 else int(cfg["main_false_count"])
    rows = []
    tot = {"capped": 0, "converged_at_1000": 0}
    for graph in cfg["graphs"]:
        for k in cfg["levels"]:
            drift = fit_drift(cfg, graph, k)
            Sv = [subset(load_set(cfg, graph, k, s), nf, npool) for s in cfg["seeds"]["validation"]]
            Sv = {key: np.concatenate([x[key] for x in Sv]) for key in Sv[0]}
            thr = tune(cfg, Sv, drift)
            for seed in cfg["seeds"]["test"]:
                S0 = load_set(cfg, graph, k, seed)
                S1 = {key: v.copy() for key, v in S0.items()}
                for line in open(base / rel(cfg, graph, k, seed) / f"scores_{MAX_ITER}.txt"):
                    p = line.split()
                    q, s, conv = int(p[0]), float(p[1]), p[2] == "1"
                    tot["capped"] += 1
                    tot["converged_at_1000"] += int(conv)
                    S1["s"][q], S1["conv"][q] = s, conv and np.isfinite(s)
                A, B = subset(S0, nf, npool), subset(S1, nf, npool)
                c0, c1 = conf_for(cfg, A, drift), conf_for(cfg, B, drift)
                for v in ("V0", "V0-tuned", "V1", "V2", "V2+V3"):
                    a0, a1 = c0[v] >= thr[v], c1[v] >= thr[v]
                    y = A["label"]
                    rows.append(dict(graph=graph, k=k, seed=seed, variant=v,
                                     changed=int((a0 != a1).sum()),
                                     fp_cap100=int((a0 & ~y).sum()), fp_cap1000=int((a1 & ~y).sum()),
                                     tp_cap100=int((a0 & y).sum()), tp_cap1000=int((a1 & y).sum())))
    with open(base / f"itercheck_{nf}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    summ = {**tot, "decisions_changed": int(sum(r["changed"] for r in rows)),
            "settings_with_change": [f"{r['graph']} k={r['k']} s{r['seed']} {r['variant']}: {r['changed']}"
                                     for r in rows if r["changed"]]}
    summ["n_false"] = nf
    (base / f"summary_{nf}.yaml").write_text(yaml.safe_dump(summ, sort_keys=False), newline="\n")
    print(yaml.safe_dump(summ, sort_keys=False))


if __name__ == "__main__":
    cfg = yaml.safe_load(open(sys.argv[1]))
    {"prepare": prepare, "score": score, "evaluate": evaluate}[sys.argv[2]](cfg)
