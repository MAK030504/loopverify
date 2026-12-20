"""M6 / E4: run ORB-SLAM2 end-to-end per verifier variant and compute ATE.

Usage: python scripts/m6_e4.py configs/m6/e4.yaml [sequence[/variant] ...]
Each run: out_dir/<sequence>/<variant>/ (CameraTrajectory.txt, orbslam2.log, verifier_log.csv,
ape.zip). Then out_dir/e4_summary.csv over every finished run. A finished run is not repeated.
"""
from __future__ import annotations

import csv
import os
import re
import shutil
import subprocess
import sys
import zipfile
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from verifiers.adaptive import chi2_limit  # noqa: E402

# Resolve bash through PATH (Git Bash); a bare "bash" makes Windows pick WSL bash from System32 first.
BASH = os.environ.get("LOOPVERIFY_BASH") or shutil.which("bash") or "bash"

EVO = ROOT / ".venv" / "Scripts" / "evo_ape"


def verifier_env(cfg: dict, variant: str) -> dict:
    if variant == "none":
        return {}
    tun = yaml.safe_load(open(ROOT / cfg["tuning"]))
    fit = yaml.safe_load(open(ROOT / cfg["drift_fit"]))
    e = {"LOOPVERIFY_VERIFIER": variant, "LOOPVERIFY_TAU0": repr(float(cfg["tau0"])),
         "LOOPVERIFY_TAU_FLOOR": repr(float(cfg["tau_floor"])),
         "LOOPVERIFY_CHI2": repr(chi2_limit(float(cfg["chi2_p"])))}
    scaled = {"V1": "V1", "V2": "V2", "V2+V3": "V2"}.get(variant)
    if scaled:
        g = tun["gamma"][scaled]
        e.update(LOOPVERIFY_GAMMA=repr(float(g["gamma"])), LOOPVERIFY_SCALED_KIND=g["model"]["kind"],
                 LOOPVERIFY_SCALED_A=repr(float(g["model"]["a"])),
                 LOOPVERIFY_SCALED_B=repr(float(g["model"].get("b", 1.0))))
    if variant in ("V3", "V2+V3"):
        t, r = fit["translation_m"]["power"], fit["rotation_deg"]["power"]
        e.update(LOOPVERIFY_TRANS_KIND="power", LOOPVERIFY_TRANS_A=repr(float(t["a"])),
                 LOOPVERIFY_TRANS_B=repr(float(t["b"])), LOOPVERIFY_ROT_KIND="power",
                 LOOPVERIFY_ROT_A=repr(float(r["a"])), LOOPVERIFY_ROT_B=repr(float(r["b"])))
    return e


def run(cfg: dict, seq: str, variant: str) -> Path:
    s = cfg["sequences"][seq]
    rel = f"{cfg['out_dir']}/{seq}/{variant.replace('+', '_')}"
    out = ROOT / rel
    if (out / "ape.zip").exists():
        print(f"skip {rel} (done)")
        return out
    env = dict(os.environ, IMAGE=cfg["image"], VIEWER="0", VOLUME="1", EXT=s["ext"])
    env = {k: v for k, v in env.items() if not k.startswith("LOOPVERIFY_")}
    env.update(verifier_env(cfg, variant))
    out.mkdir(parents=True, exist_ok=True)
    (out / "verifier_env.yaml").write_text(yaml.safe_dump(verifier_env(cfg, variant)), newline="\n")
    print(f"run {rel}", flush=True)
    with open(out / "run.out", "w") as log:
        subprocess.run([BASH, "scripts/run_orbslam2_stereo.sh", s["seq_dir"], s["settings"], rel],
                       cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    subprocess.run([str(EVO), "tum", str(ROOT / s["gt"]), str(out / "CameraTrajectory.txt"), "-a",
                    "--t_max_diff", str(s["t_max_diff_s"]), "--save_results", str(out / "ape.zip"),
                    "--no_warnings"], check=True, stdout=open(out / "ape.txt", "w"))
    return out


def summarise(cfg: dict) -> None:
    rows = []
    for seq in cfg["sequences"]:
        for d in sorted((ROOT / cfg["out_dir"] / seq).glob("*/ape.zip")):
            out = d.parent
            with zipfile.ZipFile(d) as z:
                st = json.loads(z.read("stats.json"))
            logtxt = (out / "orbslam2.log").read_text(errors="replace")
            vl = list(csv.DictReader(open(out / "verifier_log.csv"))) if (out / "verifier_log.csv").exists() else []
            n_traj = sum(1 for line in open(out / "CameraTrajectory.txt") if line.strip() and not line.startswith("#"))
            rows.append(dict(sequence=seq, variant=out.name.replace("_", "+"), ate_rmse_m=st["rmse"],
                             ate_max_m=st["max"], n_poses=n_traj,
                             loops_applied=len(re.findall(r"^Loop detected!", logtxt, re.M)),
                             verifier_calls=len(vl), verifier_accepts=sum(r["accept"] == "1" for r in vl),
                             gba_runs=len(re.findall(r"^Starting Global Bundle Adjustment", logtxt, re.M))))
    if not rows:
        print("no finished runs (no ape.zip) to summarise")
        return
    with open(ROOT / cfg["out_dir"] / "e4_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


def main(cfg_path: str, only: list[str]) -> None:
    cfg = yaml.safe_load(open(cfg_path))
    (ROOT / cfg["out_dir"]).mkdir(parents=True, exist_ok=True)
    (ROOT / cfg["out_dir"] / "config.yaml").write_text(open(cfg_path).read(), newline="\n")
    for seq, s in cfg["sequences"].items():
        vs = cfg["variants"] if s["variants"] == "all" else s["variants"]
        for v in vs:
            if only and seq not in only and f"{seq}/{v}" not in only:
                continue
            run(cfg, seq, v)
    summarise(cfg)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
