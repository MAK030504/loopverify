# loopverify

Uncertainty-aware loop-closure verification for visual graph SLAM in repetitive environments.
Research project following `Project_Specification_Uncertainty_Aware_Loop_Closure.pdf` (Draft v1).

- **Results summary:** [RESULTS.md](RESULTS.md) (what was found, including negative results).
- **Full record:** [LOG.md](LOG.md): every [VERIFY] outcome, decision (D1–D18), deviation from the
  specification (DEV1–DEV19) and result, with the commands that produced it.

The baseline (V0) is ROVER (Yu et al., arXiv:2508.13488): add the loop edge, optimise the pose graph,
and accept the loop if the trajectory moves by at most τ0. The adaptive variants scale that threshold
by the drift expected over the loop's path length (V1: d0·√L, V2: fitted a·L^b), test the loop
residual with a Mahalanobis gate (V3), or combine V2 and V3. Implementations: Python
(`src/verifiers/`) for offline experiments, C++ inside ORB-SLAM2 (`env/patches/`) for end-to-end runs.
The two agree to 1e-8 m on 90 real candidates and to 7e-10 on 32 synthetic ones.

## Layout

```
configs/      one YAML per experiment (paths, parameters, seeds); configs/orbslam2/ camera settings
env/          Dockerfile, ORB-SLAM2 build script and patches, pinned Python packages, build notes
scripts/      one driver per experiment step (mN_*.py) and one plot script per figure
src/          library code: datasets, labels, candidates, geometry, uncertainty, verifiers, eval, synthetic
tests/        pytest suite (58 tests)
third_party/  ORB_SLAM2 and ROVER, cloned at the commits in LOG.md (not committed)
data/         datasets (not committed, licences in LOG.md)
results/      raw outputs, tables and figures (not committed; every file is produced by a script)
```

## Setup

- Python 3.13, then `python -m venv .venv` and `.venv/Scripts/pip install -r env/requirements.lock.txt`
  (all pinned; evo 1.38.3 is the ATE tool). Tests: `.venv/Scripts/python -m pytest -q`.
- Docker Desktop. ORB-SLAM2 image (Ubuntu 18.04 pinned by digest, ORB-SLAM2, ROVER-related patch):
  `docker build -f env/Dockerfile.orbslam2 --build-arg BASE_IMAGE=ubuntu:18.04@sha256:152dc042452c496007f07ca9127571cb9c29697f42acbfad72324b2bb2e43c98 -t loopverify/orbslam2:m6 env`
  (the M2 runs used tag `m2`, built from an earlier state of the same patch; `m6` adds the verifier
  and the batch tool and is otherwise the same). Full Escalator runs with loop closure need more than
  6 GB in the Docker VM (LOG M6.3).
- Remote steps (E5, E6) take `LOOPVERIFY_REMOTE=user@host` (key-based SSH, g++ ≥ 7); the host is not
  stored in the repository.

## Data

| Dataset | Use | Source and extraction |
|---|---|---|
| CSE `static_warehouse_robot1` (simulated, NVIDIA Isaac Sim) | validation (fit and tune), false-loop rejection | ROS bag from the CSE dataset (github.com/vision3d-lab/CSE_Dataset); `PYTHONPATH=src python -m datasets.rosbag_extract --config configs/datasets/cse_static_warehouse_robot1.yaml --out data/cse/static_warehouse_robot1` |
| FusionPortable `20220216_escalator_day` | test | `.bag.7z` from fusionportable.github.io; unpack, then the same extractor with `configs/datasets/fusionportable_20220216_escalator_day.yaml` → `data/fusionportable/20220216_escalator_day` |
| SLAM++ `sphere2500`, `manhattanOlson3500` with ground truth | synthetic E6/E7 | `bash scripts/fetch_posegraphs.sh` (SLAM++ data on SourceForge, `ground truth/` subfolder; checks the sha256 sums) → `data/posegraphs/raw/gt/` |
| EuRoC `MH_01_easy` | M0 smoke test only | `python scripts/fetch_euroc_seq.py --member MH_01_easy --only MH_01_easy.zip --out data/euroc` |

## Reproduce, in order

Each step names its config; outputs go to the `out_dir` given there. Steps marked (Docker) run
ORB-SLAM2; the others are Python and take seconds to minutes unless noted.

| Step | Command | Output |
|---|---|---|
| M1 label check | `python scripts/m1_spotcheck_labels.py configs/m1/spotcheck_{warehouse,escalator}_gt.yaml` | `results/m1_spotcheck/` |
| M2 candidate dumps (Docker, ~40 min each) | the `run:` line in `configs/m2/warehouse_robot1_vo.yaml` and `configs/m2/escalator_vo.yaml` | `results/m2/<seq>_vo/candidates/` |
| M2 candidate tables | `python scripts/m2_build_table.py configs/m2/escalator_vo.yaml` (candidates after ORB-SLAM2's own check; none on Warehouse, LOG M2.8), `python scripts/m2_build_retrieval_table.py configs/m2/<seq>_retrieval.yaml` (ROVER in Python: ~1 h for Escalator) | `results/m2/<seq>_vo/{table,retrieval_table}/` |
| M3 / E1 baseline | `python scripts/m3_e1_baseline.py configs/m3/e1_v0.yaml`; figure `python scripts/m3_plot_e1.py results/m3/e1` | **fig_e1_escalator_pr.png** |
| M4 drift models | `python scripts/m4_fit_drift.py configs/m4/drift_warehouse.yaml`; figure `python scripts/m4_plot_drift.py results/m4/drift_warehouse` | **fig_drift_vs_path_length.png** |
| M5 residuals | `python scripts/m5_residuals.py results/m2/<seq>_vo/candidates results/m5/residuals/<seq>_vo.csv` | `results/m5/residuals/` |
| M5 / E2 variants | `python scripts/m5_e2_variants.py configs/m5/e2.yaml`; figure `python scripts/m5_plot_e2.py results/m5/e2` | **fig_e2_escalator_pr.png** |
| M5 / E3 drift stress | `python scripts/m5_e3_noise.py configs/m5/e3.yaml` (~25 min per level); figure `python scripts/m5_plot_e3.py results/m5/e3` | **fig_e3_noise.png** |
| M6 C++ check (Docker) | `python scripts/m6_cpp_check.py configs/m6/cpp_check.yaml` | `results/m6/cpp_check/` |
| M6 / E4 end-to-end (Docker, ~1 h per run) | `python scripts/m6_e4.py configs/m6/e4.yaml`, then `python scripts/m6_e4_common.py configs/m6/e4.yaml` | `results/m6/e4/e4_summary.csv`, `e4_common.csv` |
| M6 / E5 runtime (remote) | `LOOPVERIFY_REMOTE=user@host python scripts/m6_e5.py configs/m6/e5.yaml` | `results/m6/e5/` |
| M7 / E6 synthetic | `python scripts/m7_e6.py configs/m7/e6.yaml generate`, `LOOPVERIFY_REMOTE=user@host python scripts/m7_e6.py configs/m7/e6.yaml score` (~1 h on 26 cores), `python scripts/m7_e6.py configs/m7/e6.yaml evaluate`; check `python scripts/m7_batch_check.py configs/m7/e6.yaml`; figure `python scripts/m7_plot_e6.py results/m7/e6` | **fig_e6.png** |
| M8 iteration-cap check (remote) | `python scripts/m7_e6_itercheck.py configs/m7/e6.yaml prepare`, `LOOPVERIFY_REMOTE=user@host python scripts/m7_e6_itercheck.py configs/m7/e6.yaml score`, `python scripts/m7_e6_itercheck.py configs/m7/e6.yaml evaluate 100` (and `900`) | `results/m7/e6/itercheck/` |
| M7 / E7 ablations | `python scripts/m7_e7.py configs/m7/e7.yaml`; figure `python scripts/m7_plot_e7.py results/m7/e7` | **fig_e7.png** |
| M8 fix 1: E4 × 5 (remote) | `LOOPVERIFY_REMOTE=user@host python scripts/m8_e4_repeat.py configs/m8/e4_repeat.yaml launch`, then `... status`, `... fetch`, `... evaluate` | `results/m8/e4_repeat/e4r_summary.csv` |
| M8 fix 2: E3 × 5 seeds | `python scripts/m5_e3_noise.py configs/m8/e3_seeds.yaml`; summary and figure `python scripts/m8_plot_e3_seeds.py results/m8/e3_seeds` | **fig_e3_seeds.png** |
| M8 fix 4a: injected false loops, E2b | `python scripts/m8_inject_warehouse.py configs/m8/inject_warehouse.yaml`, `python scripts/m8_e2b.py configs/m8/e2b.yaml` | `results/m8/e2b/e2b_summary.csv` |
| M8 fix 5: V3 + measurement noise (synthetic) | `python scripts/m8_v3_meas.py configs/m7/e6.yaml results/m8/v3_meas` (after E6) | `results/m8/v3_meas/v3m_summary.csv` |
| M8 fixes 3, 4b, 5 (real): building_day / E2c | extract with `datasets.rosbag_extract` (config `configs/datasets/fusionportable_20220225_building_day.yaml`), ORB-SLAM2 as in `configs/m8/building_vo.yaml`, `python scripts/m2_build_retrieval_table.py configs/m8/building_retrieval.yaml`, `python scripts/m5_residuals.py results/m8/building_vo/candidates results/m8/residuals/building_vo.csv`, `python scripts/m4_fit_drift.py configs/m8/drift_building.yaml`, `python scripts/m8_e2c.py configs/m8/e2c.yaml` | `results/m8/e2c/` |

Every figure is drawn only from the saved tables of its step, so a figure can be redrawn without
re-running the experiment. Seeds are fixed in the configs (E3 noise, E6 sets: validation seeds 1–3,
test seeds 11–15); ORB-SLAM2 itself is not deterministic, so E4 is reported per run (LOG M6.4).

## Licence

GPL-3.0 (see [LICENSE](LICENSE)), because `env/patches/` modifies ORB-SLAM2, which is GPL-3.0.
Datasets are not included and keep their own licences (see LOG.md).
