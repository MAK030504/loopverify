"""M7 / E6: synthetic pose-graph experiments with injected false loops and varied drift.

Steps (all from one config):
  generate  per graph, drift level k and seed: noisy odometry (random walk on the ground-truth
            steps, E3 model) and 100 true + 900 false loop candidates (src/synthetic/posegraph.py);
            path length and loop residual per candidate.
  score     ROVER score of every candidate on the remote machine (loopverify_batch, built natively
            with the same source and flags as ORB-SLAM2's verifier), in parallel.
  evaluate  per graph and level: fit drift models on the validation seeds, tune tau (V0-tuned) and
            gamma (V1, V2) on them (D13 rule), report on the test seeds (mean and spread); outlier-
            ratio sweep; cross-graph transfer (tune on one graph, test on the other).

Usage: python scripts/m7_e6.py configs/m7/e6.yaml [generate|score|evaluate|all]
       (score needs LOOPVERIFY_REMOTE=user@host)
"""
from __future__ import annotations

import csv
import os
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eval.metrics import at_threshold, average_precision, max_recall_at_full_precision  # noqa: E402
from geometry.se3 import inv  # noqa: E402
from synthetic.odometry_noise import perturb  # noqa: E402
from synthetic.posegraph import (load_loop_pairs, load_manhattan_gt, load_sphere_gt, make_candidates,  # noqa: E402
                                 path_length_along, write_candidates, write_trajectory)
from uncertainty.drift import DriftModel, bin_rms, covariance, fit, log_rmse, pair_indices, relative_errors  # noqa: E402
from verifiers.adaptive import chi2_limit, confidences, residual  # noqa: E402

ORB = ROOT / "third_party" / "ORB_SLAM2"
SSH = ["ssh", "-o", "BatchMode=yes"]
LOADERS = {"sphere": load_sphere_gt, "manhattan": load_manhattan_gt}
VARIANTS = ["V0", "V0-tuned", "V1", "V2", "V3", "V2+V3"]


def all_seeds(cfg):
    return cfg["seeds"]["validation"] + cfg["seeds"]["test"]


def set_dir(cfg, graph, k, seed) -> Path:
    return ROOT / cfg["out_dir"] / "sets" / graph / f"k_{k}" / f"s{seed}"


def load_graph(cfg, graph):
    g = cfg["graphs"][graph]
    return LOADERS[g["loader"]](ROOT / g["solution"]), load_loop_pairs(ROOT / g["edges"])


# ---------------------------------------------------------------- generate
def generate(cfg):
    c = cfg["candidates"]
    for graph in cfg["graphs"]:
        G, loops = load_graph(cfg, graph)
        ids = np.arange(len(G))
        for seed in all_seeds(cfg):
            cs = make_candidates(G, loops, c["n_true"], c["n_false_pool"], c["min_gap"], c["d_far_m"],
                                 c["meas_sigma_t_m"], c["meas_sigma_r_rad"], seed)
            for k in cfg["levels"]:
                d = set_dir(cfg, graph, k, seed)
                d.mkdir(parents=True, exist_ok=True)
                X = perturb(G, ids, k, k / cfg["rotation_k_divisor_m"], seed)
                write_trajectory(d / "traj.txt", X)
                write_candidates(d / "cands.txt", cs)
                Lc = path_length_along(X)
                r = residual(inv(X[cs.cur]) @ X[cs.loop], cs.Z)
                with open(d / "cands.csv", "w", newline="") as f:
                    w = csv.writer(f, lineterminator="\n")
                    w.writerow(["id", "cur", "loop", "label", "path_len_m", *[f"r{q}" for q in range(6)]])
                    for q in range(len(cs.cur)):
                        w.writerow([q, cs.cur[q], cs.loop[q], int(cs.label[q]),
                                    f"{Lc[cs.cur[q]] - Lc[cs.loop[q]]:.9g}", *[f"{v:.9g}" for v in r[q]]])
            print(f"generated {graph} seed {seed}", flush=True)


# ---------------------------------------------------------------- score (remote)
def score(cfg):
    host = os.environ.get("LOOPVERIFY_REMOTE")
    if not host:
        raise SystemExit("set LOOPVERIFY_REMOTE=user@host")
    out = ROOT / cfg["out_dir"]
    st = out / "stage"
    if st.exists():
        shutil.rmtree(st)
    (st / "include").mkdir(parents=True)
    (st / "src").mkdir()
    shutil.copy(ORB / "include" / "LoopVerifier.h", st / "include")
    shutil.copy(ORB / "src" / "LoopVerifier.cc", st / "src")
    shutil.copy(ORB / "Examples" / "Tools" / "loopverify_batch.cc", st / "src")
    cid = subprocess.run(["docker", "create", cfg["image"]], check=True, capture_output=True, text=True).stdout.strip()
    try:
        subprocess.run(["docker", "cp", f"{cid}:/usr/include/eigen3", str(st / "eigen3")], check=True)
    finally:
        subprocess.run(["docker", "rm", cid], check=True, capture_output=True)
    shutil.copytree(out / "sets", st / "sets", ignore=shutil.ignore_patterns("cands.csv", "scores.txt"))
    jobs = int(cfg["remote"]["jobs"])
    lines = ["#!/bin/bash", "set -euo pipefail", 'cd "$(dirname "$0")"',
             f'g++ {cfg["cxxflags"]} -Iinclude -Ieigen3 src/LoopVerifier.cc src/loopverify_batch.cc -o loopverify_batch',
             "{ date -Is; hostname; uptime; lscpu | grep -E 'Model name|^CPU\\(s\\)'; g++ --version | head -1; } > machine.txt",
             f"export LOOPVERIFY_MAX_ITER={int(cfg['max_iter'])}",
             f"for d in $(find sets -name traj.txt -printf '%h\\n' | sort); do for s in $(seq 0 {jobs - 1}); do "
             f"echo \"$d $s\"; done; done | xargs -P {jobs} -n 2 sh -c "
             f"'./loopverify_batch \"$0/traj.txt\" \"$0/cands.txt\" \"$1\" {jobs} > \"$0/part_$1.txt\"'",
             "for d in $(find sets -name traj.txt -printf '%h\\n'); do cat $d/part_*.txt | sort -n > $d/scores.txt; "
             "rm $d/part_*.txt; done",
             "uptime >> machine.txt"]
    (st / "run_e6.sh").write_text("\n".join(lines) + "\n", newline="\n")
    tgz = out / "stage.tgz"
    with tarfile.open(tgz, "w:gz") as t:
        t.add(st, arcname=cfg["remote"]["dir"])
    rd = cfg["remote"]["dir"]
    subprocess.run(SSH + [host, f"rm -rf ~/{rd} ~/{rd}.tgz ~/{rd}_scores.tgz"], check=True)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", str(tgz), f"{host}:{rd}.tgz"], check=True)
    subprocess.run(SSH + [host, f"tar xzf ~/{rd}.tgz -C ~ && bash ~/{rd}/run_e6.sh && "
                                f"cd ~/{rd} && tar czf ~/{rd}_scores.tgz machine.txt $(find sets -name scores.txt)"],
                   check=True)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", f"{host}:{rd}_scores.tgz", str(out / "scores.tgz")], check=True)
    with tarfile.open(out / "scores.tgz") as t:
        t.extractall(out, filter="data")
    print((out / "machine.txt").read_text())


# ---------------------------------------------------------------- evaluate
def load_set(cfg, graph, k, seed) -> dict:
    d = set_dir(cfg, graph, k, seed)
    rows = list(csv.DictReader(open(d / "cands.csv")))
    sc = {}
    for line in open(d / "scores.txt"):
        p = line.split()
        sc[int(p[0])] = (float(p[1]), p[2] == "1")
    n = len(rows)
    s = np.array([sc[q][0] for q in range(n)])
    conv = np.array([sc[q][1] for q in range(n)]) & np.isfinite(s)
    return dict(label=np.array([r["label"] == "1" for r in rows]), s=s, conv=conv,
                L=np.array([float(r["path_len_m"]) for r in rows]),
                r=np.array([[float(r[f"r{q}"]) for q in range(6)] for r in rows]))


def fit_drift(cfg, graph, k) -> dict:
    G, _ = load_graph(cfg, graph)
    df = cfg["drift_fit"]
    Ls, ets, ers = [], [], []
    for seed in cfg["seeds"]["validation"]:
        X = perturb(G, np.arange(len(G)), k, k / cfg["rotation_k_divisor_m"], seed)
        i, j = pair_indices(len(X), int(df["stride"]), int(df["min_sep"]))
        et, er = relative_errors(X, G, i, j)
        Lp = path_length_along(X)
        Ls.append(Lp[j] - Lp[i])
        ets.append(et)
        ers.append(er)
    L, et, er = np.concatenate(Ls), np.concatenate(ets), np.concatenate(ers)
    edges = np.r_[0.0, np.geomspace(float(df["first_m"]), L.max() * 1.0001, int(df["n_bins"]) + 1)]
    ct, rt, nt = bin_rms(L, et, edges)
    cr, rr, _ = bin_rms(L, er, edges)
    use = nt >= int(df["min_count"])
    res = {}
    for kind in ("sqrt", "linear", "power"):
        mt, mr = fit(ct[use], rt[use], kind), fit(cr[use], rr[use], kind)
        res[kind] = {"trans": mt, "rot": mr, "log_rmse_trans": log_rmse(mt, ct[use], rt[use])}
    return res


def mahal(S: dict, trans: DriftModel, rot: DriftModel) -> np.ndarray:
    m = np.empty(len(S["L"]))
    for q in range(len(m)):
        C = covariance(S["L"][q], trans, rot)
        m[q] = S["r"][q] @ np.linalg.solve(C, S["r"][q])
    return m


def subset(S: dict, n_false: int, n_pool: int) -> dict:
    """100 true + the first n_false of the false pool (drawn in random order)."""
    keep = np.r_[np.flatnonzero(S["label"]), np.flatnonzero(~S["label"])[:n_false]]
    assert (~S["label"]).sum() == n_pool
    return {k: v[keep] for k, v in S.items()}


def conf_for(cfg, S, drift) -> dict:
    tf = float(cfg["tau_floor"])
    m = mahal(S, drift["power"]["trans"], drift["power"]["rot"])
    models = {"V1": drift["sqrt"]["trans"], "V2": drift["power"]["trans"]}
    c = confidences(S["s"], S["conv"], S["L"], m, tf, models, float(cfg["chi2_p"]))
    c["V0-tuned"] = c["V0"]
    return c


def tune(cfg, Sv: dict, drift) -> dict:
    """Operating thresholds on the confidence scale, from the validation false candidates (D13)."""
    c = conf_for(cfg, Sv, drift)
    wrong = ~Sv["label"]
    mg = float(cfg["tuning_margin"])
    thr = {"V0": -float(cfg["tau0"]), "V3": -chi2_limit(float(cfg["chi2_p"]))}
    for v in ("V0-tuned", "V1", "V2"):
        # accept if confidence >= thr; largest scale value (tau or gamma) with no wrong accepted:
        # the scale value is -confidence; choose margin x (smallest wrong scale value).
        sv = -c[v][wrong & np.isfinite(c[v])]
        pos = sv[sv > 0]
        thr[v] = -(mg * pos.min()) if len(pos) and not (sv <= 0).any() else 0.0
    thr["V2+V3"] = thr["V2"]
    return thr


def metrics_row(cfg, S, drift, thr) -> dict:
    c = conf_for(cfg, S, drift)
    y = S["label"]
    out = {}
    for v in VARIANTS:
        op = at_threshold(c[v], y, thr[v])
        out[v] = dict(AP=100 * average_precision(c[v], y), MR=100 * max_recall_at_full_precision(c[v], y),
                      tp=op["tp"], fp=op["fp"], precision=op["precision"], recall=op["recall"])
    return out


def evaluate(cfg):
    out = ROOT / cfg["out_dir"]
    npool = int(cfg["candidates"]["n_false_pool"])
    mainf = int(cfg["main_false_count"])
    rows, tun_rows = [], []
    drifts, thrs = {}, {}
    for graph in cfg["graphs"]:
        for k in cfg["levels"]:
            drift = fit_drift(cfg, graph, k)
            drifts[(graph, k)] = drift
            Sv = [subset(load_set(cfg, graph, k, s), mainf, npool) for s in cfg["seeds"]["validation"]]
            Sv = {key: np.concatenate([x[key] for x in Sv]) for key in Sv[0]}
            thr = tune(cfg, Sv, drift)
            thrs[(graph, k)] = thr
            tun_rows.append(dict(graph=graph, k=k, tau0_tuned=-thr["V0-tuned"], gamma_V1=-thr["V1"],
                                 gamma_V2=-thr["V2"], drift_power_a=drift["power"]["trans"].a,
                                 drift_power_b=drift["power"]["trans"].b, drift_sqrt_d0=drift["sqrt"]["trans"].a,
                                 log_rmse_power=drift["power"]["log_rmse_trans"],
                                 log_rmse_sqrt=drift["sqrt"]["log_rmse_trans"]))
    for graph in cfg["graphs"]:
        for k in cfg["levels"]:
            for seed in cfg["seeds"]["test"]:
                full = load_set(cfg, graph, k, seed)
                for tune_graph in cfg["graphs"]:
                    for nf in (cfg["false_counts"] if tune_graph == graph else [mainf]):
                        S = subset(full, nf, npool)
                        res = metrics_row(cfg, S, drifts[(tune_graph, k)], thrs[(tune_graph, k)])
                        for v, m in res.items():
                            rows.append(dict(graph=graph, tuned_on=tune_graph, k=k, seed=seed, n_false=nf,
                                             variant=v, **{a: round(float(b), 4) for a, b in m.items()}))
    write(out / "e6_per_seed.csv", rows)
    write(out / "e6_tuning.csv", tun_rows)
    # mean and spread over test seeds
    agg = {}
    for r in rows:
        agg.setdefault((r["graph"], r["tuned_on"], r["k"], r["n_false"], r["variant"]), []).append(r)
    summ = []
    for (g, tg, k, nf, v), rs in agg.items():
        d = dict(graph=g, tuned_on=tg, k=k, n_false=nf, variant=v, n_seeds=len(rs))
        for a in ("AP", "MR", "precision", "recall", "fp"):
            x = np.array([r[a] for r in rs], float)
            d[f"{a}_mean"], d[f"{a}_std"] = round(float(x.mean()), 3), round(float(x.std(ddof=1)), 3)
        summ.append(d)
    write(out / "e6_summary.csv", summ)
    print("wrote", out / "e6_summary.csv")


def write(p: Path, rows: list[dict]) -> None:
    with open(p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main(cfg_path: str, step: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.yaml").write_text(open(cfg_path).read(), newline="\n")
    if step in ("generate", "all"):
        generate(cfg)
    if step in ("score", "all"):
        score(cfg)
    if step in ("evaluate", "all"):
        evaluate(cfg)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "all")
