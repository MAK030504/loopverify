"""M8 fix 1: E4 repeated N times per variant on a remote Linux machine, with mean and spread.

E4 ran each variant once on the laptop; ORB-SLAM2 is not deterministic (threads), so single-run
ATE differences could not be ranked (DEV22). This repeats every (sequence, variant) `repeats` times,
`parallel` runs at a time, with the same image, settings and verifier parameters as E4.

Usage: python scripts/m8_e4_repeat.py configs/m8/e4_repeat.yaml launch     (needs LOOPVERIFY_REMOTE)
       python scripts/m8_e4_repeat.py configs/m8/e4_repeat.yaml status
       python scripts/m8_e4_repeat.py configs/m8/e4_repeat.yaml fetch
       python scripts/m8_e4_repeat.py configs/m8/e4_repeat.yaml evaluate
Remote layout: ~/<remote_repo> is a clone of this repository at the same commit, with the sequence
folders of the E4 config present (copied or linked) under data/. Outputs per run:
<out_dir>/<sequence>/<variant>/r<k>/ (CameraTrajectory.txt, orbslam2.log, verifier_log.csv, run.out, exit).
evaluate writes <out_dir>/{e4r_runs.csv, e4r_summary.csv}.
"""
from __future__ import annotations

import copy
import csv
import os
import re
import subprocess
import sys
import tarfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from m6_e4 import verifier_env  # noqa: E402

SSH = ["ssh", "-o", "BatchMode=yes"]


def host() -> str:
    h = os.environ.get("LOOPVERIFY_REMOTE")
    if not h:
        raise SystemExit("set LOOPVERIFY_REMOTE=user@host")
    return h


def jobs(cfg: dict, e4: dict) -> list[tuple[str, str, int]]:
    out = []
    for k in range(int(cfg["repeats"])):          # repeat-major order mixes heavy and light variants
        for seq, s in e4["sequences"].items():
            for v in (e4["variants"] if s["variants"] == "all" else s["variants"]):
                out.append((seq, v, k))
    return out


def launch(cfg: dict) -> None:
    e4 = yaml.safe_load(open(ROOT / cfg["e4_config"]))
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True,
                            check=True).stdout.strip()
    stage = ROOT / cfg["out_dir"] / "_stage"
    stage.mkdir(parents=True, exist_ok=True)
    lines = []
    for seq, v, k in jobs(cfg, e4):
        s = e4["sequences"][seq]
        rel = f"{cfg['out_dir']}/{seq}/{v.replace('+', '_')}/r{k}"
        env = {"IMAGE": e4["image"], "VIEWER": "0", "VOLUME": "0", "EXT": s["ext"], **verifier_env(e4, v)}
        name = f"{seq}__{v.replace('+', '_')}__r{k}.env"
        (stage / name).write_text("".join(f"{a}={b}\n" for a, b in env.items()), newline="\n")
        lines.append(f"{name} {s['seq_dir']} {s['settings']} {rel}\n")
        out = ROOT / rel
        out.mkdir(parents=True, exist_ok=True)
        (out / "verifier_env.yaml").write_text(yaml.safe_dump(verifier_env(e4, v)), newline="\n")
    (stage / "jobs.txt").write_text("".join(lines), newline="\n")
    (stage / "run_one.sh").write_text(
        "#!/bin/bash\n# one E4 repeat: env file, sequence dir, settings, output dir (relative to the repo)\n"
        "cd \"$(dirname \"$0\")/../../../..\" || exit 1\n"
        "E=\"$1\"; SEQ=\"$2\"; SET=\"$3\"; OUT=\"$4\"\n"
        "[ -f \"$OUT/exit\" ] && [ \"$(cat \"$OUT/exit\")\" = 0 ] && exit 0\n"
        "mkdir -p \"$OUT\"\n"
        "env $(cat \"" + cfg["out_dir"] + "/_stage/$E\") bash scripts/run_orbslam2_stereo.sh \"$SEQ\" \"$SET\" \"$OUT\" "
        "> \"$OUT/run.out\" 2>&1\n"
        "echo $? > \"$OUT/exit\"\n", newline="\n")
    (ROOT / cfg["out_dir"] / "config.yaml").write_text(open(cfg["_path"]).read(), newline="\n")
    rr = cfg["remote_repo"]
    tgz = ROOT / cfg["out_dir"] / "_stage.tgz"
    with tarfile.open(tgz, "w:gz") as t:
        t.add(stage, arcname=f"{cfg['out_dir']}/_stage")
        for seq, v, k in jobs(cfg, e4):
            rel = f"{cfg['out_dir']}/{seq}/{v.replace('+', '_')}/r{k}/verifier_env.yaml"
            t.add(ROOT / rel, arcname=rel)
    h = host()
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", str(tgz), f"{h}:{rr}/_e4r_stage.tgz"], check=True)
    remote = (f"set -e; cd ~/{rr}; [ \"$(git rev-parse HEAD)\" = {commit} ] || "
              f"{{ echo 'remote repo not at {commit}'; exit 1; }}; tar xzf _e4r_stage.tgz; "
              f"chmod +x {cfg['out_dir']}/_stage/run_one.sh; "
              f"nohup sh -c 'xargs -P {int(cfg['parallel'])} -L 1 {cfg['out_dir']}/_stage/run_one.sh "
              f"< {cfg['out_dir']}/_stage/jobs.txt; date > {cfg['out_dir']}/_stage/ALL_DONE' "
              f"> {cfg['out_dir']}/_stage/xargs.log 2>&1 < /dev/null & echo launched")
    subprocess.run(SSH + [h, remote], check=True)


def status(cfg: dict) -> None:
    rr, od = cfg["remote_repo"], cfg["out_dir"]
    subprocess.run(SSH + [host(), f"cd ~/{rr}; date +%T; echo done: $(find {od} -name exit | wc -l) of "
                   f"$(wc -l < {od}/_stage/jobs.txt); echo failed: $(grep -L '^0$' $(find {od} -name exit) "
                   f"2>/dev/null | wc -l); ls {od}/_stage/ALL_DONE 2>/dev/null; free -g | sed -n 2p"], check=True)


def fetch(cfg: dict) -> None:
    rr, od = cfg["remote_repo"], cfg["out_dir"]
    tgz = ROOT / od / "_results.tgz"
    with open(tgz, "wb") as f:
        subprocess.run(SSH + [host(), f"cd ~/{rr} && tar czf - --exclude=_stage {od}"], stdout=f, check=True)
    with tarfile.open(tgz) as t:
        t.extractall(ROOT, filter="data")


def ate(gt, t, max_diff: float) -> tuple[float, int]:
    from evo.core import metrics, sync
    g, e = sync.associate_trajectories(gt, copy.deepcopy(t), max_diff=max_diff)
    e.align(g, correct_scale=False)
    a = metrics.APE(metrics.PoseRelation.translation_part)
    a.process_data((g, e))
    return float(a.get_all_statistics()["rmse"]), e.num_poses


def evaluate(cfg: dict) -> None:
    from evo.tools import file_interface
    e4 = yaml.safe_load(open(ROOT / cfg["e4_config"]))
    runs = []
    for seq, s in e4["sequences"].items():
        gt = file_interface.read_tum_trajectory_file(str(ROOT / s["gt"]))
        n_frames = sum(1 for _ in open(ROOT / s["seq_dir"] / "times.txt"))
        est = {}
        for d in sorted((ROOT / cfg["out_dir"] / seq).glob("*/r*")):
            if not (d / "exit").exists() or (d / "exit").read_text().strip() != "0":
                runs.append(dict(sequence=seq, variant=d.parent.name.replace("_", "+"), run=d.name, ok=0))
                continue
            est[(d.parent.name.replace("_", "+"), d.name)] = (d, file_interface.read_tum_trajectory_file(
                str(d / "CameraTrajectory.txt")))
        common = set.intersection(*[set(np.round(t.timestamps, 6)) for _, t in est.values()]) if est else set()
        for (v, r), (d, t) in est.items():
            own, n_own = ate(gt, t, float(s["t_max_diff_s"]))
            tc = copy.deepcopy(t)
            tc.reduce_to_ids(np.flatnonzero(np.isin(np.round(t.timestamps, 6), sorted(common))))
            com, n_com = ate(gt, tc, float(s["t_max_diff_s"]))
            log = (d / "orbslam2.log").read_text(errors="replace")
            vl = list(csv.DictReader(open(d / "verifier_log.csv"))) if (d / "verifier_log.csv").exists() else []
            runs.append(dict(sequence=seq, variant=v, run=r, ok=1, tracked_pct=round(100 * len(t.timestamps) / n_frames, 1),
                             ate_rmse_m=round(own, 4), n_common=len(common), ate_rmse_common_m=round(com, 4),
                             loops_applied=len(re.findall(r"^Loop detected!", log, re.M)),
                             verifier_calls=len(vl), verifier_accepts=sum(x["accept"] == "1" for x in vl)))
    keys = list(dict.fromkeys(k for r in runs for k in r))
    with open(ROOT / cfg["out_dir"] / "e4r_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator="\n")
        w.writeheader()
        w.writerows(runs)
    summ = []
    for seq in e4["sequences"]:
        for v in dict.fromkeys(r["variant"] for r in runs if r["sequence"] == seq):
            R = [r for r in runs if r["sequence"] == seq and r["variant"] == v and r["ok"]]
            row = dict(sequence=seq, variant=v, n_ok=len(R),
                       n_failed=sum(1 for r in runs if r["sequence"] == seq and r["variant"] == v and not r["ok"]))
            for key in ("ate_rmse_common_m", "ate_rmse_m", "tracked_pct", "loops_applied"):
                x = np.array([r[key] for r in R], float)
                row.update({f"{key}_mean": round(x.mean(), 4) if len(x) else "",
                            f"{key}_std": round(x.std(ddof=1), 4) if len(x) > 1 else "",
                            f"{key}_min": round(x.min(), 4) if len(x) else "",
                            f"{key}_max": round(x.max(), 4) if len(x) else ""})
            summ.append(row)
    with open(ROOT / cfg["out_dir"] / "e4r_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(summ)
    for r in summ:
        print(r["sequence"], r["variant"], "n", r["n_ok"], "ATE common %s ± %s" % (r["ate_rmse_common_m_mean"],
              r["ate_rmse_common_m_std"]), "loops", r["loops_applied_mean"])


if __name__ == "__main__":
    c = yaml.safe_load(open(sys.argv[1]))
    c["_path"] = sys.argv[1]
    {"launch": launch, "status": status, "fetch": fetch, "evaluate": evaluate}[sys.argv[2]](c)
