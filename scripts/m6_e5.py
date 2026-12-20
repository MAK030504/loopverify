"""M6 / E5: verifier runtime per candidate on an otherwise idle remote machine.

Builds src/LoopVerifier.cc + Examples/Tools/loopverify_score.cc natively on the remote
host (Eigen headers copied from the Docker image, so the Eigen version matches the
ORB-SLAM2 build), runs every variant on the M6.1 check cases `repeats` times pinned to
one core, copies the raw outputs back and summarises them. Also totals the verifier
time per E4 run from the E4 verifier logs (laptop).

Usage: LOOPVERIFY_REMOTE=user@host python scripts/m6_e5.py configs/m6/e5.yaml
Writes <out_dir>/{raw/, machine.txt, per_case.csv, summary.csv, overhead.csv, e4_totals.csv}.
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
sys.path.insert(0, str(ROOT / "scripts"))
from m6_e4 import verifier_env  # noqa: E402

ORB = ROOT / "third_party" / "ORB_SLAM2"
SSH = ["ssh", "-o", "BatchMode=yes"]


def sh(cmd: list[str], **kw) -> str:
    return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout


def stage(cfg: dict, out: Path) -> Path:
    st = out / "stage"
    if st.exists():
        shutil.rmtree(st)
    (st / "include").mkdir(parents=True)
    (st / "src").mkdir()
    shutil.copy(ORB / "include" / "LoopVerifier.h", st / "include")
    shutil.copy(ORB / "src" / "LoopVerifier.cc", st / "src")
    shutil.copy(ORB / "Examples" / "Tools" / "loopverify_score.cc", st / "src")
    shutil.copytree(ROOT / cfg["cases_dir"], st / "cases")
    cid = sh(["docker", "create", cfg["image"]]).strip()
    try:
        subprocess.run(["docker", "cp", f"{cid}:/usr/include/eigen3", str(st / "eigen3")], check=True)
    finally:
        subprocess.run(["docker", "rm", cid], check=True, capture_output=True)
    e4 = yaml.safe_load(open(ROOT / cfg["e4_config"]))
    lines = ["#!/bin/bash", "set -euo pipefail", 'cd "$(dirname "$0")"',
             f'g++ {cfg["cxxflags"]} -Iinclude -Ieigen3 src/LoopVerifier.cc src/loopverify_score.cc -o loopverify_score',
             "mkdir -p raw",
             "{ date -Is; hostname; uptime; lscpu | grep -E 'Model name|^CPU\\(s\\)|MHz'; g++ --version | head -1;",
             "  grep -m1 '#define EIGEN_MINOR_VERSION' eigen3/Eigen/src/Core/util/Macros.h; } > raw/machine.txt",
             "cases=$(ls cases/*.txt | sort)"]
    for r in range(1, int(cfg["repeats"]) + 1):
        for v in cfg["variants"]:
            env = " ".join(f"{k}={val}" for k, val in verifier_env(e4, v).items())
            tag = v.replace("+", "_")
            lines.append(f"env {env} taskset -c {cfg['cpu_core']} ./loopverify_score $cases > raw/{tag}_rep{r}.txt")
    lines.append("uptime >> raw/machine.txt")
    (st / "run_e5.sh").write_text("\n".join(lines) + "\n", newline="\n")
    return st


def run_remote(cfg: dict, st: Path, out: Path, host: str) -> None:
    tgz = out / "stage.tgz"
    with tarfile.open(tgz, "w:gz") as t:
        t.add(st, arcname=cfg["remote_dir"])
    rd = cfg["remote_dir"]
    subprocess.run(SSH + [host, f"rm -rf ~/{rd} ~/{rd}.tgz"], check=True)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", str(tgz), f"{host}:{rd}.tgz"], check=True)
    subprocess.run(SSH + [host, f"tar xzf ~/{rd}.tgz -C ~ && bash ~/{rd}/run_e5.sh && tar czf ~/{rd}_raw.tgz -C ~/{rd} raw"],
                   check=True)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", f"{host}:{rd}_raw.tgz", str(out / "raw.tgz")], check=True)
    if (out / "raw").exists():
        shutil.rmtree(out / "raw")
    with tarfile.open(out / "raw.tgz") as t:
        t.extractall(out, filter="data")


def summarise(cfg: dict, out: Path) -> None:
    meta = {r["case"]: r for r in csv.DictReader(open(ROOT / cfg["cases_table"]))}
    times: dict[tuple[str, str], list[float]] = {}
    dec: dict[tuple[str, str], str] = {}
    for f in sorted((out / "raw").glob("*_rep*.txt")):
        v = f.name.rsplit("_rep", 1)[0].replace("_", "+")
        for line in open(f):
            p = line.split()
            case = Path(p[0]).name
            times.setdefault((v, case), []).append(float(p[7]))
            dec[(v, case)] = p[6]
    rows = []
    for (v, case), ts in sorted(times.items()):
        rows.append(dict(variant=v, case=case, dataset=meta[case]["dataset"], n_kf=int(meta[case]["n_kf"]),
                         accept=dec[(v, case)], n_rep=len(ts), median_ms=round(float(np.median(ts)), 4),
                         min_ms=round(min(ts), 4), max_ms=round(max(ts), 4)))
    write(out / "per_case.csv", rows)
    summ = []
    for v in cfg["variants"]:
        m = np.array([r["median_ms"] for r in rows if r["variant"] == v])
        summ.append(dict(variant=v, n_cases=len(m), median_ms=round(float(np.median(m)), 3),
                         mean_ms=round(float(m.mean()), 3), p90_ms=round(float(np.percentile(m, 90)), 3),
                         max_ms=round(float(m.max()), 3)))
    write(out / "summary.csv", summ)
    # paired per-case overhead of each adaptive variant against V0 (H3)
    v0 = {r["case"]: r["median_ms"] for r in rows if r["variant"] == "V0"}
    ov = []
    for v in cfg["variants"]:
        if v == "V0":
            continue
        d = np.array([r["median_ms"] - v0[r["case"]] for r in rows if r["variant"] == v])
        rel = np.array([(r["median_ms"] - v0[r["case"]]) / v0[r["case"]] for r in rows if r["variant"] == v])
        ov.append(dict(variant=v, median_diff_ms=round(float(np.median(d)), 4),
                       p90_abs_diff_ms=round(float(np.percentile(abs(d), 90)), 4),
                       median_rel_diff_pct=round(100 * float(np.median(rel)), 3)))
    write(out / "overhead.csv", ov)
    # total verifier time per E4 run (laptop, from the E4 logs)
    e4 = yaml.safe_load(open(ROOT / cfg["e4_config"]))
    tot = []
    for seq in e4["sequences"]:
        for lg in sorted((ROOT / e4["out_dir"] / seq).glob("*/verifier_log.csv")):
            r = list(csv.DictReader(open(lg)))
            t = np.array([float(x["time_ms"]) for x in r])
            tot.append(dict(sequence=seq, variant=lg.parent.name.replace("_", "+"), calls=len(r),
                            total_s=round(float(t.sum()) / 1000, 3), median_ms=round(float(np.median(t)), 3),
                            max_ms=round(float(t.max()), 3)))
    if tot:
        write(out / "e4_totals.csv", tot)
    for name in ("summary.csv", "overhead.csv", "e4_totals.csv"):
        if (out / name).exists():
            print(f"== {name}\n" + (out / name).read_text())


def write(p: Path, rows: list[dict]) -> None:
    with open(p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main(cfg_path: str) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    out = ROOT / cfg["out_dir"]
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.yaml").write_text(open(cfg_path).read(), newline="\n")
    host = os.environ.get("LOOPVERIFY_REMOTE")
    if host:
        st = stage(cfg, out)
        run_remote(cfg, st, out, host)
    summarise(cfg, out)


if __name__ == "__main__":
    main(sys.argv[1])
