# LOG

Decisions, deviations from the specification (`Project_Specification_Uncertainty_Aware_Loop_Closure.pdf`, Draft v1), and outcomes of every [VERIFY] item. Newest milestone at the bottom. Dates are local (UTC+5).

---

## M0: environment and verification of unknowns (2026-12-18)

### M0.1 Environment

| Item | Value |
|---|---|
| Host | Windows 11 Pro 10.0.26300, 8 cores |
| Build route | Docker Desktop 29.6.2 (engine), Linux VM limited to 8 CPUs / 5.7 GiB RAM |
| Base image | `ubuntu:18.04` @ `sha256:152dc042452c496007f07ca9127571cb9c29697f42acbfad72324b2bb2e43c98` |
| Compiler / libs | GCC 7.5.0, CMake 3.10.2, OpenCV 3.2.0, Eigen 3.3.4 (Ubuntu 18.04 apt) |
| Pangolin | tag `v0.5`, built from source in the image |
| ORB-SLAM2 | `raulmur/ORB_SLAM2` @ `f2e6f51cdc8d067655d90a78c06261378e07e8f3` (2017-10-10, last upstream commit) |
| ROVER repo | `jarvisyjw/ROVER` @ `75793771a90f067a4042eef2e49d3fa4bb71e3b2` (2025-08-26) |
| Analysis Python | Windows host Python 3.13.1, venv `.venv`; evo 1.38.3, numpy 2.5.5, scipy 1.18.1, matplotlib 3.11.2 (full list: `env/requirements-m0.lock.txt`) |

Files: [env/Dockerfile.orbslam2](env/Dockerfile.orbslam2), [env/build_orbslam2.sh](env/build_orbslam2.sh), [env/BUILD_NOTES.md](env/BUILD_NOTES.md).

**Decision D1 (agreed with user 2026-12-18):** build ORB-SLAM2 in a pinned Docker image, not natively in WSL Ubuntu 26.04 (WSL had no compiler/CMake; ORB-SLAM2 is unmaintained since 2017). Ubuntu 18.04 was chosen over 20.04 because its apt OpenCV is 3.2, the version ORB-SLAM2's README names as tested, which minimises source patches.

**Build result: success.** Image `loopverify/orbslam2:m0` (manifest list `sha256:374942dd2095beb4faf3fb2fd40b500348b9cc7d300ab4ca9937b4978762b8d1`), 0 compile errors. One source patch: `#include <unistd.h>` in files that call `usleep` (GCC 7). Eigen `AlignedBit` deprecation warnings from the bundled g2o are harmless.
- The first build attempt died because Docker Desktop quit during `apt-get` (`rpc error ... EOF`). Its logs give no cause. A restart and an identical rebuild succeeded. If this recurs, it is an environment problem, not a build problem.

### M0.2 Smoke-test sequence

**Decision D2:** smoke test on EuRoC MH_01_easy (stereo). It is only a sanity check: EuRoC is not repetitive (spec section 5).

- The old `robotics.ethz.ch/~asl-datasets/...` links no longer respond. The ASL page says "Datasets have moved". The official source is now the ETH Research Collection record <https://doi.org/10.3929/ethz-b-000690084> ("The EuRoC micro aerial vehicle datasets", 2024-09-27). Licence there: "In Copyright - Non-Commercial Use Permitted".
- The record has no per-sequence files. The smallest archive holding MH_01 is "Machine Hall Datasets", 12096.15 MB. Inside it, `machine_hall/MH_01_easy/` contains `MH_01_easy.bag` (2039 MB) and `MH_01_easy.zip` (1571 MB, ASL format). Both were listed remotely.
- [scripts/fetch_euroc_seq.py](scripts/fetch_euroc_seq.py) extracts only `MH_01_easy.zip` through HTTP range requests, so 1.57 GB is downloaded, not 12 GB.
- Python's own TLS stack rejected the server certificate chain on this machine ("certificate has expired"), while `curl` (Windows certificate store) accepted it. The script therefore makes its range reads through `curl`. Certificate verification stays on.

**Run result: ORB-SLAM2 runs on one sequence (M0 acceptance criterion met).**
- Command: `bash scripts/run_orbslam2_euroc.sh MH_01_easy`. Unmodified `Examples/Stereo/stereo_euroc` with the shipped `EuRoC.yaml`; viewer on, rendered in Xvfb.
- Input: `MH_01_easy.zip` sha256 `5f4ecbc563e7bf04950efab76fc3b14e126d4c91a1dd1134c33124fe18a4bfc6`, 3682 stereo frames.
- Output: `results/m0_smoke/MH_01_easy/` contains `CameraTrajectory.txt` (3682 poses, TUM format), `orbslam2.log`, `groundtruth.tum` (converted with `evo_traj euroc ... --save_as_tum`) and `ape_se3.zip`.
- **ATE RMSE = 0.039 m** (evo 1.38.3, `evo_ape tum groundtruth.tum CameraTrajectory.txt -a`, SE(3) Umeyama alignment; mean 0.032, median 0.025, max 0.099 m). For reference, the ORB-SLAM2 paper (arXiv:1610.06475, EuRoC stereo results table) reports **0.035 m** for MH_01. This is a **single run**: ORB-SLAM2 is multi-threaded and not deterministic, so run-to-run spread is not measured here.
- **Speed:** median tracking time 157 ms/frame (mean 188 ms); the run took 25.5 min wall-clock for a 182 s sequence. The likely causes are software OpenGL rendering of the viewer under Xvfb and reading images through the Windows bind mount. I have not verified this. **Implication for M2/M6:** run without the viewer and copy sequences into the container or a Docker volume. Runtime numbers (E5, H3) must not be measured in this configuration.

### M0.3 [VERIFY] items

Primary source for ROVER: arXiv:2508.13488 **v2** (13 Sep 2026), read in full from the PDF (<https://arxiv.org/pdf/2508.13488>; local copy `data/papers/`, git-ignored). It is published as: J. Yu et al., "ROVER: Robust Loop Closure Verification With Trajectory Prior in Repetitive Environments", *IEEE Transactions on Automation Science and Engineering*, vol. 23, pp. 8476–8489, 2026, doi:[10.1109/TASE.2026.3684100](https://doi.org/10.1109/TASE.2026.3684100) (Crossref). I did not read the published version. Section and table numbers below refer to arXiv v2.

| # | Spec item | Outcome | Source |
|---|---|---|---|
| V1 | ROVER exact scoring | **Confirmed.** Algorithm 1: add the candidate to the pose graph and run PGO (Eq. 3, over all poses; no window is mentioned). If PGO does not converge, reject. Otherwise take only the positions P (before) and P\* (after), align them with Umeyama Sim(3) (Eq. 5, ref [42]), and score s = sqrt(1/N Σ‖p_i − (aRp\*_i + t)‖²) (Eq. 6). Rotations are not used. Sec. III-D: for stereo/VIO, where scale is observable, Sim(3) "reduces to SE(3), i.e. a = 1". No normalisation. | Sec. III-C, III-D, Eqs. 3–6, Alg. 1 |
| V2 | ROVER threshold details | **Confirmed.** Ψ is a "truncation function with environment-specific thresholds: τ = 0.5 for indoor and τ = 1.0 for outdoor". It was set heuristically ("considering both the scene scale and uncertainty of the odometry estimator"); no tuning protocol is given. Accept when s ≤ τ (implied by "truncation"; the inequality is not written out). ROVER runs only after ORB-SLAM2's geometric check passes (≥ 40 inliers, Alg. 2). | Sec. III-C, V-B, Alg. 2 |
| V3 | Does the ROVER repo include the ORB-SLAM2 integration? | **No code at all.** The repo has only a README ("Code will be released soon"), a project page and images; there is no LICENSE. Paper: code "will be made available online at https://rover-lcv.github.io/ upon publication"; that site shows "Code (Coming soon)". The paper is now published (TASE 2026), but as of 2026-12-18 neither location has code. **Spec risk 2 applies:** reimplement the score from the paper. | <https://github.com/jarvisyjw/ROVER>, <https://rover-lcv.github.io/> |
| V4 | Licence of ROVER's code | **None exists** (no code, no LICENSE file, GitHub `license: null`). Nothing to reuse; a reimplementation from the paper has no licence dependency. | GitHub API |
| V5 | ORB-SLAM2 outputs pose covariances? | **Confirmed: no.** `src/Optimizer.cc` builds the essential-graph / loop edges with a constant identity information matrix (`matLambda = Matrix<double,7,7>::Identity()`, lines 849–978). Reprojection edges use pyramid-level σ² only. Nothing in `src/`/`include/` estimates or exports a covariance. **Spec V2a (empirical drift model) is required**; V2b would need new code (e.g. marginals from g2o), which is out of scope unless you decide otherwise. | `third_party/ORB_SLAM2/src/Optimizer.cc` |
| V6 | Warehouse (CSE) download and licence | **Download:** Google Drive folder linked from the README; ROS1 bags, 6 Warehouse sequences (static/dynamic × robot1–3), stereo RGB 1280×720 @ 30 Hz, GT pose @ 120 Hz. **Licence:** README: "All code and sensor data in this repository are distributed under the MIT License"; Isaac Sim assets have their own terms. (GitHub does not detect a LICENSE file.) **Unknown:** which of the 6 sequences ROVER used; the paper only cites [43]. | <https://github.com/vision3d-lab/CSE_Dataset> |
| V7 | Escalator: which FusionPortable sequence | **Not resolved.** The paper cites FusionPortable [44] (IROS 2022) and describes "a handheld device that traversed four levels of an indoor building for two rounds"; no sequence name. Candidates found: FusionPortable v1 `20220216_escalator_day`; FusionPortableV2 `handheld_escalator00` (247 s, 95 m) and `handheld_escalator01` (254 s, 88 m). None is described as four levels × two rounds. ROVER ran VINS-Fusion here, not ORB-SLAM2. **Needs your decision or an email to the authors.** | <https://fusionportable.github.io/dataset/fusionportable>, <https://fusionportable.github.io/dataset/fusionportable_v2> |
| V8 | Cross-floor link and format | **Not available.** Self-collected (Livox Mid360, RealSense D435i, T265 stereo fisheye + IMU; GT from FAST-LIO2). The paper promises release with the code; nothing is in the repo or on the site. Per spec risk table: drop it and say so. | Sec. IV-B1; repo |
| V9 | Hotel download link | **No public link found.** The source is Li, Yu, Zhang, Tan, ICRA 2024, doi:[10.1109/ICRA57147.2024.10610083](https://doi.org/10.1109/ICRA57147.2024.10610083). Monocular, simulated, two traverses of six hotel rooms. GitHub search and web search found no data release. Per spec: omit unless you can get it from the authors. | web/GitHub search 2026-12-18 |
| V10 | Pose-graph benchmark sources | **Partly confirmed.** SLAM++ data folder (<https://sourceforge.net/projects/slam-plus-plus/files/data/>) lists intel, manhattanOlson3500 (M3500), city10k, sphere2500 (iSAM version; information converted to axis-angle), parking-garage, among others; its Readme notes the information values were "squared" or reordered relative to the originals. **CSAIL was not found there.** Luca Carlone's page (<https://lucacarlone.mit.edu/datasets/>) is the usual source for CSAIL/INTEL/MIT/M3500 in g2o format, but it timed out three times on 2026-12-18. To retry in M1/M7. | SLAM++ page |
| V11 | GT loop-label tolerances ROVER used | **Not stated in the paper.** Only: Cross-floor GT trajectories and loop annotation come from FAST-LIO2. ROVER says it "follow[s] GV-Bench" for metrics only. **Needs a decision before M1** (proposal: pick tolerances on validation data, report sensitivity). | Sec. IV-B |
| V12 | How ROVER varied odometry noise (proof of concept) | **Partly stated.** Three synthetic trajectories (Room, Sports Ground, Warehouse); 100 TP + 100 FP random loop candidates; "different levels of Gaussian noise are applied to the ground truth trajectory", σ ∈ {0.01, 0.05, 0.1, 0.105, 0.11, 0.12, 0.125, 0.15, 0.175}. **Not stated:** units, whether the noise is per-pose or on relative odometry increments, translation and/or rotation, and how FP candidates were generated. | Sec. IV-A, Fig. 6 |
| V13 | Temporal error metric definition | **Partly stated.** tATE = sqrt(1/k Σ e(T_ti − T^gt_ti)²), t_i ∈ {t_0..t_{k−1}} (Eq. 7); Escalator split into 5 evenly spaced times. e(·) is not defined further; Table IV suggests ATE of the trajectory up to each t_i. | Sec. IV-D1, Eq. 7, Table IV |
| V14 | Agarwal, Burgard, Stachniss (2014) venue | **Confirmed:** "Survey of Geodetic Mapping Methods: Geodetic Approaches to Mapping and the Relationship to Graph-Based SLAM", *IEEE Robotics & Automation Magazine* 21(3):63–80, Sept 2014, doi:[10.1109/MRA.2014.2322282](https://doi.org/10.1109/MRA.2014.2322282). (The same authors also have an ICRA 2014 paper, doi:10.1109/ICRA.2014.6907382.) | Crossref |
| V15 | ORB-SLAM2 licence | **Confirmed GPL-3.0** (`LICENSE.txt`, `License-gpl.txt`). Our ORB-SLAM2 modifications (M6) must stay GPL-3.0. | repo |

### M0.4 Discrepancies between the specification and the paper

1. **MR average.** Spec section 3 says "87.39 maximum recall". Paper Table I gives ROVER average **AP 99.25, MR 85.11**. The value 87.39 does not appear in the paper. Use 85.11.
2. **Number of datasets.** Spec: "over four repetitive datasets". Table I has **five**: Hotel, Warehouse, Escalator, Cross-floor, WildScenes. WildScenes (outdoor forest, CSIRO; <https://github.com/csiro-robotics/WildScenes>) is not in the spec's dataset table.
3. **Warehouse true loops.** The paper says Warehouse "does not contain revisits (i.e., true positive loops)", yet Table I reports non-trivial MR for Warehouse (ROVER 100.00, DBoW 76.92). Inference (mine, not stated): every Warehouse MR value is a multiple of 1/13 (76.92 = 10/13, 15.38 = 2/13, 23.08 = 3/13, 61.54 = 8/13, 46.15 = 6/13, 38.46 = 5/13, 69.23 = 9/13). That suggests the candidate set had 13 candidates labelled positive, which conflicts with "no revisits". The paper does not explain this. Spec risk 5 ("use Warehouse for false-loop rejection only") stays the safe plan.
4. **SLAM systems per dataset.** ORB-SLAM2 was used on Hotel (**monocular**) and Warehouse (mode not stated). VINS-Fusion was used on Escalator and Cross-floor. The spec's stack (stereo ORB-SLAM2) matches none of ROVER's runs exactly. So E1 can only compare like-for-like on Warehouse, and only if ROVER used stereo there.
5. **ATE.** Spec numbers confirmed (Table III): Warehouse 15.50 → 0.56 m, Hotel 2.17 → 0.11 m. Note that on Warehouse, 0.56 m is also ORB-SLAM2 with loop closing disabled (VO), so the gain there is purely from rejecting all loops.

### M0.5 Novelty check (papers citing ROVER)

Semantic Scholar lists 6 citing papers (2026-12-18). By title/abstract, none proposes an uncertainty-adaptive threshold for trajectory-prior verification:
- Peisach & Ben-Moshe, "Conservative Acceptance of Skyline Place Recognition for Global Corrections in GPS-Denied UAV Navigation", *Electronics* 2026, doi:10.3390/electronics15235615. Conservative two-view acceptance rule, no pose graph. Closest in spirit, different mechanism.
- Deng et al., "BRIDGE ...", *IEEE Sensors J.* 2026, doi:10.1109/JSEN.2026.3738742. LiDAR, trajectory descriptors for candidate screening.
- "UniLoop" (arXiv:2611.06378; same first author as ROVER). Foundation-model retrieval + verification.
- "OmniVLoc" (arXiv:2610.27522), "TRAIL" (ECCV 2026, arXiv:2609.07373), "Enhancing Glass Surface Reconstruction via Depth Prior" (IROS 2026, arXiv:2604.18336). Titles only; not related to the threshold.

**Caveats:** I read the abstracts of the first three only. Semantic Scholar rate-limited further calls. Citation indexes lag, so recheck before writing any novelty claim. **Important:** ROVER's own Sec. V-B and V-D list exactly this idea ("integrating an online uncertainty estimator to adaptively determine this optimal threshold") as the authors' future work. Their group may publish it.

### M0.6 Decisions by the user (2026-12-18)

| # | Question | Decision |
|---|---|---|
| D3 | Which FusionPortable sequence is "Escalator" (V7) | User delegated the choice. Chosen: **FusionPortable v1 `20220216_escalator_day`**, because ROVER cites the v1 paper ([44], IROS 2022), not V2. To check in M1: whether its ground truth spans four floor levels traversed twice, as ROVER describes. Record the outcome either way. |
| D4 | GT loop-label tolerances (V11) | **Choose on validation data** and report how sensitive the results are to them. |
| D5 | Hotel and Cross-floor (V8, V9) | **Dropped** (not public). |
| D6 | WildScenes (in ROVER Table I, not in spec) | **Not used for now**; revisit later if needed. |

### M0.7 Deviations from the specification

| # | Deviation | Reason |
|---|---|---|
| DEV1 | ROVER baseline will be a reimplementation from the paper, not the authors' code | No code released (V3) |
| DEV2 | Cross-floor and Hotel dropped (user decision D5) | Not publicly available (V8, V9) |
| DEV3 | V2 will use the empirical drift model (V2a) | ORB-SLAM2 has no covariances (V5) |
| DEV4 | Baseline MR target is 85.11, not 87.39 | Spec figure not found in paper (M0.4-1) |
| DEV5 | ORB-SLAM2 built from a patched source (one `#include` patch) | Compile fix for GCC 7 |
| DEV6 | M0 smoke test on EuRoC MH_01 instead of a spec dataset | Spec leaves the sequence open; EuRoC is a standard, small stereo sequence with a published ORB-SLAM2 reference (sanity check only) |
| DEV7 | WildScenes (ROVER Table I) not used (user decision D6) | Not in spec; revisit if needed |
| DEV8 | M1 spot check counts GT revisit pairs; true/false candidate counts moved to M2 | Candidates only exist once the M2 dumper runs (user decision D8) |
| DEV9 | Added `src/datasets/` (loaders) | Not in the spec's repository layout |
| DEV10 | Candidates are dumped from ORB-SLAM2 run in VO mode (loops never applied) | Fixed, reproducible candidate set for all verifiers; spec does not say (M2.1) |
| DEV11 | ROVER graph, information matrices and solver chosen by me | Not specified in the paper; GTSAM unavailable on Python 3.13 (M2.2) |
| DEV12 | Warehouse ORB-SLAM2 settings: `Camera.RGB` 0 instead of 1, identity rectification added | JPEGs decode as BGR; ORB-SLAM2 stereo example needs rectification blocks (M2.6) |
| DEV13 | Candidates taken from ORB-SLAM2's loop retrieval (before its geometric verification), relative pose from brute-force matching + PnP RANSAC | ORB-SLAM2's own verification leaves no candidates on MH_01 or Warehouse robot1; user decision D9 (M2.9) |
| DEV14 | Escalator stereo pairs matched with a 25 ms tolerance (Warehouse: 1 ms) | Left/right stamps jitter by up to 25 ms although frames are matched one-to-one (M1.9); 1 ms drops 18 % of frames and leaves gaps up to 8.2 s |
| DEV15 | V2a is a power law a·L^b with a free exponent, fitted to per-bin RMS drift in log space | Spec says only "fit sigma(L)"; the free exponent lets the data choose between the sqrt (V1) and linear assumptions (M4.2) |
| DEV16 | V3's Sigma_ij is built from V2a translation and rotation drift models, isotropic blocks with per-axis variance sigma^2/3 | Spec gives V3 a full 6x6 Sigma_ij "from V2" but V2a only gives scalar position drift; rotation drift is fitted the same way; isotropy is an assumption (M4.3) |
| DEV17 | E3 rotation noise σ_r = (k / 100 m)·√d rad per keyframe step | ROVER does not state its noise model (V12); this keeps rotation-induced and translation drift of similar size (M5.4) |
| DEV18 | E4 on Warehouse runs only none and V2 | No loop passes ORB-SLAM2's Sim3 check on Warehouse (M2.8), so the verifier is never called and the variants cannot differ; the V2 verifier log checks this (M6.2) |
| DEV19 | E5 per-candidate timing built natively (g++ 11.4) on the remote workstation, not in the Docker image (g++ 7.5) | Docker was not available to the user's account there when E5 ran; same source, Release flags and Eigen 3.3.4; absolute times are specific to that machine (M6.5) |
| DEV20 | Ground-truth loop label (2 m / 30°, `place_revisit` excluding same-pass matches < 30 s) not chosen on validation data (D4) | Impossible: Warehouse, the validation sequence, has no revisits. The `place_revisit` label was introduced while checking E1 on Escalator (M3.2), i.e. after looking at the test set. The real-data MR gain of V1/V2 over V0 exists only at ≥ 2 m and ≥ 30° (MR 0.0–0.1 for both at 1 m or 15°; M8.1). Reported as a limitation of H1 |
| DEV21 | E3 uses one noise seed per level | Spec §6 asks for several seeds where randomness exists; E3 was designed with one (D15) for run time. E6 (5 test seeds) replaces it as the controlled drift experiment |
| DEV22 | E4 one run per variant, no spread | ~1 h per Escalator run on the laptop; ORB-SLAM2 is not deterministic, so ATE differences below several cm are not interpreted (M6.4) |
| DEV23 | ROVER's temporal error metric (tATE) not computed | Its error term is not defined in the paper (V13) and E4 shows no ATE difference between variants to resolve over time |
| DEV24 | Pose-graph files first downloaded by hand (curl), script added in M8 | `scripts/fetch_posegraphs.sh` now downloads them and checks the sha256 sums of M7.1 (same files) |
| DEV25 | Code layout differs from spec §7 | Verifier rules live in `src/verifiers/{rover,adaptive}.py` (not one file per variant) and there is one driver per experiment step (`scripts/mN_*.py`) instead of `run_experiment.py` / `make_figures.py`; README maps every figure to its script |
| DEV26 | Remote runs after M8 use a pinned Python 3.13 Docker image (`env/Dockerfile.python`, base digest pinned) and the native remote machine for ORB-SLAM2 | Laptop too slow for repeated runs; same pinned packages and the same ORB-SLAM2 image (`loopverify/orbslam2:m6`, copied with `docker save`) |
| DEV27 | building_day's drift model and GT comparisons use the estimate with one global scale (1.147) removed | ORB-SLAM2 moves 14.7 % more than GT on this sequence (Escalator, same rig, calibration and settings: 2.2 %); cause (rig change vs GT scale) not determinable; user decision D18 |

---

## M1: data, loaders, ground-truth loop labeller (started 2026-12-18)

### M1.1 Escalator sequence check (decision D3)

- GT trajectory `20220216_escalator_day.txt` from the FusionPortable Google Drive (`groundtruth/traj/`, file id `1pAm7y_uIRrkSDdg1ryqAr_a9N0SOLW2P`, 753 KB, sha256 `61e22d47...81a8939`). Format: TUM (`t x y z qx qy qz qw`), 7137 poses at 10 Hz. How the GT was generated is not stated on the dataset page.
- Analysis (`.venv` numpy, inline script; to be moved into `src/labels/` tests): duration 713.6 s, path 636.4 m. Height plateaus at z ≈ −14.5, −10, −5, 0 m (5 m spacing; 14.7 %, 23.2 %, 23.5 %, 11.5 % of time in those 1 m bins). Level sequence: bottom (0–20 s), top (92–113 s), bottom (315–368 s), top (541–570 s), bottom (675–714 s).
- **Outcome: consistent with ROVER's "traversed four levels ... for two rounds".** This confirms D3 as far as the GT can. ROVER does not name the sequence, so this is consistency, not proof.
- Sensor bag: `sensor_data/handheld/20220216_escalator_day.bag.7z`, **35 GB compressed** (Drive file id `1a9s7fTWa9hOu-dwKWlH57vC1ZC0tbl5v`). Uncompressed size unknown. Licence: none stated on the FusionPortable page.

### M1.2 Warehouse (CSE) sizes

Google Drive folder `warehouse/` (id `1uiIp7L6fVTNm-ZbTHG74FncKkVVvXens`): six bags of **73–75 GB each** (static robot1 74 GB, robot2 74 GB, robot3 73 GB; dynamic robot1 75 GB; others not checked), plus `warehouse_pointcloud.ply`. The bags contain uncompressed 1280×720 stereo depth at 30 Hz, which is likely most of the size.

### M1.3 Decisions by the user (2026-12-18)

| # | Question | Decision |
|---|---|---|
| D7 | How much data to download | `static_warehouse_robot1` (74 GB) + `20220216_escalator_day` (35 GB 7z), **one at a time**: download, extract only stereo images + GT into a compact format, delete the bag. Validation/test splits are decided later. |
| D8 | What the M1 labeller is spot-checked on | **GT revisit pairs** (pairs of poses from GT alone), with counts per tolerance. Real true/false *candidate* counts move to M2, where the dumper produces candidates. **Deviation DEV8** from the M1 criterion wording ("counts of true and false candidates"). |

### M1.4 Downloads: blocked by Google Drive quota

- Escalator `.bag.7z` (35 GB) and Warehouse `static_warehouse_robot1.bag` (79,763,049,204 bytes): full downloads return Drive's page **"Quota exceeded. Too many users have viewed or downloaded this file recently."** (2026-12-18 ~22:36).
- A 512-byte *range* request to the Warehouse file did succeed (`#ROSBAG V2.0` header), so the file is intact and reachable. **I did not use range requests to pull the whole file**, because that would get around Drive's quota rather than respect it.
- `scripts/fetch_gdrive.sh` (resumable; refuses to save an HTML page as data) is ready to run when the quota allows.
- No 7-Zip on the host; the escalator archive will be unpacked in a Docker container (`p7zip-full`) rather than installing software on Windows.
- **Open (user):** how to obtain the bags. See the M1 report.

### M1.5 Code

| File | Purpose |
|---|---|
| `src/datasets/trajectory.py` | `Trajectory` (validated: increasing time, unit quaternions), TUM load/save, path length, time subsampling |
| `src/datasets/rosbag_extract.py` | ROS1 bag → EuRoC/ASL layout (`cam0/`, `cam1/`, `times.txt`, `groundtruth.tum`, `extract_info.yaml`) for ORB-SLAM2's stereo example. Pairs left/right by header stamp (≤ 1 ms); topics come from a dataset config; fails if a topic is missing. Uses `rosbags==0.11.11` (pure Python, no ROS install). |
| `src/labels/gt_labeller.py` | GT labels: a pair is a true revisit if ‖Δp‖ ≤ d, rotation angle ≤ θ, and time gap ≥ g. `label_pairs` (candidates, M2+), `revisit_pairs` (all GT pairs), `revisit_segments` |
| `scripts/m1_spotcheck_labels.py` + `configs/m1/spotcheck_escalator_gt.yaml` | The spot check below |
| `configs/datasets/cse_static_warehouse_robot1.yaml` | Bag path, Drive id, topics from the CSE README |
| `tests/test_labeller.py`, `tests/test_rosbag_extract.py` | 10 tests. Edge cases: zero tolerances, swapped indices, empty input, quaternion sign, 180° heading, temporal adjacency, missing topic, unpaired stereo frames. The extractor is tested on a **synthetic** ROS1 bag with CSE topic names, because no real bag is available yet. |

Deviation **DEV9:** added `src/datasets/` (loaders), which the spec's repository layout does not list.

Labeller notes:
- The rotation angle is 2·acos|q_a·q_b|, so it does not depend on quaternion sign. Checked against `scipy.spatial.transform` (see below).
- Tolerances apply to the GT frame as provided. FusionPortable's page does not say which body frame its GT trajectory is in. A rigid lever arm between that frame and the camera changes translation errors under rotation, by up to (lever arm × rotation). To revisit when labelling ORB-SLAM2 keyframes in M2.

`pytest`: **10 passed** (`pytest==9.2.0`, Python 3.13.1).

### M1.6 Spot check: Escalator GT revisit pairs (decision D8)

Run: `python scripts/m1_spotcheck_labels.py configs/m1/spotcheck_escalator_gt.yaml` → `results/m1_spotcheck/escalator_gt/` (config copy, `counts.csv`, per-tolerance pair lists, `segments.csv`, `cross_floor_pairs.csv`, `summary.yaml`, `spotcheck.png`).

Setup: GT subsampled to 1 Hz (674 poses) as a stand-in for keyframes; minimum time gap 30 s. These are not ROVER's tolerances, which are unknown.

Number of GT revisit pairs (i < j) per tolerance:

| d \ θ | 15° | 30° | 45° | 180° (position only) |
|---|---|---|---|---|
| 1 m | 524 | 651 | 685 | 903 |
| 2 m | 1067 | 1314 | 1419 | 2124 |
| 3 m | 1836 | 2272 | 2443 | 4116 |
| 5 m | 4952 | 6058 | 6430 | 14504 |

Checks:
- At 2 m / 30°, revisits occur in five time episodes: one isolated pair at 181 s; all others in 350–713 s, which is the second round. That fits the trajectory: round 2 retraces round 1.
- Max error of labelled pairs (2 m / 30°): 1.9995 m, 29.94°, inside tolerance.
- Independent recount with `scipy` rotations: **1314**, identical to the labeller.
- Four random true pairs and four random cross-floor pairs were printed and checked by hand (e.g. true: d = 0.17 m, 0.2°; cross-floor: dz = 4.9–10.2 m).
- **Cross-floor aliasing pairs** (horizontal ≤ 2 m, vertical ≥ 3 m, gap ≥ 30 s): **8071**, about 6× the true pairs at 2 m / 30°. That is quantitative support for the repetitive multi-floor premise. They lie along the escalator corridors (figure, right).
- Sensitivity: counts grow by about 2–2.5× from d = 1 m to 2 m and from 2 m to 3 m. So the tolerance choice (D4) will strongly affect recall figures. It must be fixed on validation data before any test numbers are produced.

**Not done in M1 (moved to M2, DEV8):** true/false counts for actual DBoW2 candidates. Warehouse GT revisits (would settle the "no revisits" question, M0.4-3) are blocked by the download.

### M1.7 Escalator via the FusionPortable Hong Kong server (user chose option 2, 2026-12-18)

- Link on the dataset page: `http://filebrowser.ram-lab.com/share/qEhtb7Cl` ("sensor_data", password published on the page).
- **The host no longer exists:** `filebrowser.ram-lab.com` returns NXDOMAIN from Google DNS (8.8.8.8); curl: "Could not resolve host". The parent domain `ram-lab.com` still resolves (120.24.170.214). Checked 2026-12-18 ~22:55.
- Option 2 is therefore not available. Remaining routes: Google Drive after its quota resets, Baidu Wang Pan (link on the dataset page; needs a Baidu account), or emailing the authors.
- User decision (2026-12-18): retry Google Drive after the quota resets (`scripts/retry_downloads.sh`, first attempt ~9 h after 23:05, then every 3 h for up to 48 h; log in `data/download_retry.log`) and meanwhile start the data-independent M2 work on EuRoC MH_01.

### M1.8 Warehouse `static_warehouse_robot1`: bag, extraction, GT revisit check (2026-12-19)

- **Bag copy** (second attempt, M2.6): robocopy exit code 1 (one file copied, no failures), 1 h 41 min. Checks: size 79,763,049,204 bytes (matches Drive), header `#ROSBAG V2.0`, none of 400 evenly spaced 64 KiB samples is all zeros, last 4 KiB not zeros. Renamed to `data/cse/raw/static_warehouse_robot1.bag`, sha256 `a3d3956f62f1417ef720a2e2a54b2fa9c5f3203b3ad1326cb4b994f91e54d9ce`.
- **Topics in the real bag are `/carter1/...`, not `/carter/...`** as written in the CSE README; `configs/datasets/cse_static_warehouse_robot1.yaml` corrected. Duration 642.8 s. Left/right `CompressedImage` (JPEG, 1280x720) 19,284 each (30 Hz); `/carter1/gt_pose` (`nav_msgs/Odometry`, frame `carter1/map`, child `carter1/carter_camera_stereo_left`) 77,137 (120 Hz); also depth, IMU, camera_info, tf (not extracted).
- **Camera info in the bag matches the CSE ORB-SLAM file** (fx 610.8328, fy 611.7767, cx 640, cy 360, no distortion). The right camera's `P` has Tx = 0, so the bag does not give the baseline; bf = 73.30 (0.12 m) comes from the CSE file only. Not independently confirmed.
- **Extraction** (`src/datasets/rosbag_extract.py`, 8 min): 19,283 stereo pairs (one left/right message unpaired within 1 ms), 77,136 GT poses (one fewer than messages: not investigated). 4.0 GB per camera. The GT is the left camera pose, so it is compared with ORB-SLAM2's camera trajectory directly.
- **GT revisit check** (`configs/m1/spotcheck_warehouse_gt.yaml`, results in `results/m1_spotcheck/warehouse_robot1_gt/`). Path 250.1 m over 642 s, flat (z = 0.548 ± 0.001 m).

| Tolerance | Pairs (1 Hz) | Episodes |
|---|---|---|
| any distance ≤ 5 m with angle ≤ 45° | **0** | 0 |
| 2 m, any angle | 118 | 1 |
| 3 m, any angle | 283 | 1 |
| 5 m, any angle | 792 | 1 |

  All position-only revisits are one stretch driven twice **in the opposite direction**: earlier pose at 257–295 s, later at 502–543 s, relative rotation 95–180° (median 149° at 5 m; 135–180° at 2 m).
- **Outcome: consistent with ROVER's statement that Warehouse has no revisits**, for a forward-facing camera: there is no same-direction revisit at any tolerance tested. So every loop candidate on this sequence that passes a 45° angle check is a false loop. Whether ROVER's Table I recall on Warehouse comes from labelling by position only (which would make the opposite-direction pass count as true) is **not known**; it is only a possible explanation.
- **Consequence for the project:** this sequence tests only the rejection side (false accepts); it cannot measure recall. Same-direction revisits need other Warehouse sequences (robot2/3, dynamic), which are not downloaded.
- Fixed: the spot-check figure title was hard-coded to the Escalator sequence; it now comes from the config. Escalator results re-run, unchanged (1,314 pairs at 2 m / 30°).

### M1.9 Escalator `20220216_escalator_day`: archive, bag, calibration, extraction (2026-12-20)

- **Archive.** The user copied `20220216_escalator_day.bag.7z` through their own Google Drive (Drive app), 37,331,708,017 bytes. Checks: 7z signature, start-header CRC and next-header CRC correct; archive length equals the length the header gives; no all-zero 1 MiB blocks at 400 sampled offsets.
- **Unpack.** p7zip 16.02 in `ubuntu:18.04@sha256:152dc042...` (`7z x`), 73 min. "Everything is Ok" (data CRC passed). One file `20220216_escalator_day.bag`, **121,799,125,463 bytes** (the unpacked size was unknown before, M1.1).
- **Bag contents** (rosbags 0.11.11), duration 714.0 s: frame stereo `/stereo/frame_left|right/image_raw/compressed` (`sensor_msgs/CompressedImage`, 14,278 each, 20 Hz, 1024x768 3-channel JPEG), DAVIS event cameras with images, Ouster lidar, STIM300 IMU. **No GT topic:** GT is the separate file from M1.1. Config: `configs/datasets/fusionportable_20220216_escalator_day.yaml`.
- **Stereo pairing.** Left/right header stamps jitter: nearest-pair offset percentiles (0, 50, 100) = (−19.6, −0.02, +25.2) ms; only 11,642 pairs are within 1 ms, and the 1 ms tolerance used for Warehouse leaves gaps of up to 8.2 s (around t = 81–93 s and 534–540 s). But the header `seq` numbers are continuous on both cameras with a constant offset (right = left − 2), and nearest-stamp pairing equals index pairing for all 14,278 frames. So the frames are matched one-to-one and only the stamps scatter. **Chosen tolerance 25 ms** (half the frame period): 14,277 pairs, largest gap 100 ms (DEV14). **Not verified:** whether the two exposures are hardware-synchronised. If they are not, a real offset of up to 25 ms would bias stereo depth during fast motion. Extractor change: the GT topic is now optional (`gt: null`), with a new test (25 tests pass).
- **Calibration.** FusionPortable `calibration_files/20220209_calib/calib/frame_cam00.yaml` and `frame_cam01.yaml` (the latest calibration before 2022-02-16). Anonymous Drive downloads of even these 1.5 KB files returned "Quota exceeded", so they were fetched read-only through the user's connected Google Drive account. sha256 `3a9a727c...fad912` (left), `0c321901...6d2814` (right). They give K, plumb_bob distortion, rectification R and projection P for both cameras; baseline 0.15968 m (−P_right[0,3]/fx = 96.574/604.80). ORB-SLAM2 settings `configs/orbslam2/fusionportable_frame_stereo.yaml` copy these values; ThDepth and ORB extractor values are ORB-SLAM2's EuRoC defaults (not tuned).
- **Extraction.** `data/fusionportable/20220216_escalator_day/`: 14,277 stereo pairs, `times.txt` with LF endings; `groundtruth.tum` is a copy of the M1.1 GT file (same sha256). 11,634 of the first 1-ms extraction's 11,642 images fell inside the GT time span (1644980784.371–1644981497.950 s), so image and GT clocks agree.
- **Open:** which body frame the GT poses refer to is not stated on the dataset page. Place labels (distance, relative angle) barely depend on it (lever arm about 0.1 m); comparing PnP relative poses with GT does, and needs the GT-to-camera extrinsic. Not resolved yet.

## M2: candidate dumper and ROVER baseline (started 2026-12-18, data-independent part)

### M2.1 Candidate dumper (ORB-SLAM2 patch `env/patches/0002-loopverify-candidate-dump.patch`)

- Off unless `LOOPVERIFY_DUMP_DIR` is set; image `loopverify/orbslam2:m2`.
- **Dump point:** in `LoopClosing::ComputeSim3`, after Sim3 RANSAC + `OptimizeSim3` (>= 20 inliers) + `SearchByProjection`, *before* ORB-SLAM2's own `nTotalMatches >= 40` test. Every dumped candidate has passed geometric verification up to that last threshold; `passes_gv40` in the table says whether it also passed the last one. This is the "after geometric verification" input ROVER assumes (paper, Alg. 2).
- **One candidate per keyframe:** ORB-SLAM2 stops at the first DBoW2 candidate whose Sim3 succeeds. Other candidates of the same keyframe are not dumped (but are listed in `attempts.csv`, see below).
- **Each dump writes:** a row in `candidates.csv` (ids, times, inlier/match counts, measured Sim3 S_cm = loop cam -> current cam) and `traj_<event>.txt`, a snapshot of all non-bad keyframe poses (Twc) at that moment.
- **`attempts.csv`:** one row per `ComputeSim3` call, with the consistent DBoW2 candidates and whether Sim3 matched. Added after the first MH_01 run dumped zero candidates, to tell "no retrieval" from "retrieval but geometric verification failed".
- **VO mode (`LOOPVERIFY_NO_CORRECTION=1`):** loops are never applied (`CorrectLoop` skipped), so every candidate is judged against the same uncorrected odometry, and an accepted false loop cannot corrupt later candidates. **Deviation DEV10:** the spec does not say whether candidates come from a SLAM run with or without loop correction; ROVER (online) scores against whatever the current estimate is. VO mode gives a fixed, reproducible candidate set for all verifiers (V0–V3). A later online check (Tier 2 in the spec, if reached) would apply loops.
- **Viewer off (`LOOPVERIFY_NO_VIEWER=1`)** for headless runs.

### M2.2 ROVER score reimplementation (`src/verifiers/rover.py`, `src/geometry/se3.py`)

Implemented from the paper (Sec. III, Eqs. 3, 5, 6, Alg. 1): add the candidate edge, run PGO, Umeyama-align the optimised positions to the input positions (SE(3) for stereo), score = RMS position difference; PGO failure = reject.

Choices the paper leaves open (**DEV11**):
- **Graph:** all keyframes in the snapshot, chained in id order with odometry edges whose measurements equal the current relative poses (so without the loop edge the graph is already at its minimum), plus the one candidate loop edge. First keyframe held fixed.
- **Information matrices:** identity for odometry and loop edges (ROVER does not specify them; ORB-SLAM2's essential graph also uses identity). Rotation and translation are therefore weighted 1 rad : 1 m. This choice affects the scores; it is a parameter for M3/M4, not tuned yet.
- **Solver:** my own Levenberg–Marquardt on SE(3) with analytic Jacobians (first-order inverse right Jacobian) and sparse normal equations. GTSAM has no wheel for Python 3.13 (`pip`: "No matching distribution found for gtsam"); a first scipy `least_squares` version with finite-difference Jacobians was too slow (80–250 s per candidate on an 80-pose graph). The LM solver gives the same scores (0.8526 vs 0.8525 and 4.4345 vs 4.4338 on the synthetic test) in 60–110 ms.
- **Convergence:** relative cost decrease < 1e-10, step < 1e-10, or no further descent; at most 100 iterations, otherwise "not converged" = reject.

Tests (`tests/test_se3_rover.py`, `tests/test_dump_io.py`): SE(3) exp/log against scipy, Umeyama, Jacobian against finite differences, PGO leaves a consistent graph unchanged, true loop scores lower than a false loop on a drifting two-lap square, dump write/reload round trip. 21 tests pass.

### M2.3 Candidate table (`src/candidates/dump_io.py`, `scripts/m2_build_table.py`)

One row per dumped candidate: ids, times, matches, `passes_gv40`, path length between the two keyframes along the snapshot trajectory (L, in metres on the estimate: decision from M0 risk 5), ROVER score, and GT label via `src/labels/gt_labeller.py` (nearest GT pose within 20 ms). Config per experiment in `configs/m2/`.

### M2.4 Practical notes

- **Run time:** the M0 run took 25.5 min for a 182 s sequence (median tracking 157 ms/frame; the ORB-SLAM2 paper reports real time). The first VO run with the viewer off was still >10 min, so the viewer is not the cause. Suspected cause: Docker Desktop bind-mount file access from the Windows drive (not verified). `scripts/run_orbslam2_euroc.sh` now has `VOLUME=1`, which copies the sequence into a Docker named volume once. Timing results (E5) must not be taken from this setup either way.
- **`VOLUME=1` result (MH_01, VO mode, viewer off, 2026-12-18):** median tracking 114 ms/frame (mean 131 ms), against 157 ms in M0; total wall time 987 s including the one-time copy into the volume. File access is only a small part of the slowdown; the main cause is still unknown (Docker Desktop CPU/memory limits are the next suspect, not checked).

### M2.5 First candidate dump on EuRoC MH_01_easy: no candidates

- `attempts.csv`: **467** `ComputeSim3` calls (keyframes with consistent DBoW2 candidates), **0** Sim3 matches, so `candidates.csv` is empty.
- This is not caused by the patch: the unpatched M0 run (`results/m0_smoke/MH_01_easy/orbslam2.log`, loops applied) printed "Loop detected!" **0** times as well.
- So in this setup ORB-SLAM2 stereo closes no loop on MH_01. Which `ComputeSim3` stage rejects the candidates (BoW matches < 20, Sim3 RANSAC, or < 20 inliers after `OptimizeSim3`) is not logged yet, and whether the retrieved candidate pairs are true revisits has not been checked against GT. Not concluded either way.

**Stage logging (2026-12-19).** The patch now also writes `attempt_candidates.csv`: one row per retrieved candidate with its BoW match count, RANSAC models, best Sim3 inliers and the stage where it stopped. Analysis: `scripts/m2_attempt_stages.py configs/m2/dev_euroc_mh01_attempts.yaml` -> `results/m2_dev/MH_01_easy_vo/attempt_stages/`. Re-run of MH_01 (VO mode, `VOLUME=1`, median tracking 116 ms/frame):

| | count |
|---|---|
| keyframes with consistent DBoW2 candidates | 423 |
| retrieved candidates | 737 |
| stopped at `SearchByBoW` < 20 matches | **737 (all)** |
| reached Sim3 RANSAC | 0 |
| BoW matches: median / max | 4 / 11 |
| GT label at 2 m / 30° (development tolerance): true / false / no GT | 5 / 729 / 3 |
| GT distance between the two keyframes, median | 5.7 m |

- Every candidate fails at the **first** geometric stage (fewer than 20 BoW feature matches), so the later stages and the dumper are never reached. That is why `candidates.csv` is empty.
- DBoW2 retrieval on MH_01 returns almost only wrong places: 729 of 734 GT-matched candidates are false at 2 m / 30°.
- The 5 GT-true candidates (keyframes 133–136 against 59–75, 36–44 s apart, 1.0–1.6 m and 19–27° apart) have only 0–3 BoW matches: close in position but probably little shared view. This shows that a position/angle tolerance alone can label pairs as "true" that no visual method could match; relevant to choosing tolerances (D4).
- Not concluded: why MH_01 yields no closable loop. I have not checked whether ORB-SLAM2 is expected to close a loop on MH_01 at all, so this is not evidence of a build problem (tracking is fine: ATE 0.039 m in M0).
- Consequence for M2: EuRoC MH_01 cannot test the dumper end to end. The dumper path after `SearchByBoW` is still untested on real data; the Warehouse sequence (download in progress) is the next test.

### M2.6 Preparation for the Warehouse sequence (2026-12-19)

- **Bag download:** the user downloaded `static_warehouse_robot1.bag` themselves. Route: a copy in their own Google Drive ("Copy of static_warehouse_robot1.bag", avoiding the shared-file quota), then copied out of the Google Drive for Desktop mount (G:).
  - First attempt (copy into `D:\GIKI\SEM 7\CE-453`) was **incomplete**: correct size (79,763,049,204 bytes, preallocated) but only the first 70.5% (56.26 GB) held data, the rest was zeros, it did not grow, and the first 52 bytes were not the `#ROSBAG V2.0` header. Probable cause (not verified): Drive for Desktop caches streamed files on C:, which had only 16.5 GB free at the time. The file was deleted (with the user's go-ahead).
  - Second attempt: `robocopy /Z` from G: to `data/cse/raw/`, with a watchdog that stops it if C: falls below 10 GB.
  - Drive API metadata of the original (file id `1i9F8a4AuVHpb0qMegxSl0cVmTYXF_DBT`): size 79,763,049,204 bytes, modified 2024-04-02T10:09:03Z, no checksum given. Checks on the copy: exact size, `#ROSBAG V2.0` header, no zero region at the end; extraction then reads every chunk.
- **ORB-SLAM2 settings** `configs/orbslam2/cse_warehouse_stereo.yaml`, converted from the CSE repository's ORB-SLAM3-format `cam_param_ORBSLAM_ver.yaml` (commit `07471ef1967aa382325357fe410bfa523fefbca4`; original kept next to it). fx 610.83, fy 611.78, cx 640, cy 360, 1280x720, 30 Hz, no distortion, baseline 0.12 m, so bf = 73.30. **DEV12:** `Camera.RGB: 0` instead of the original 1, because `cv::imread` decodes the JPEG frames as BGR; identity rectification blocks added because ORB-SLAM2's stereo example requires them (the simulated cameras are already rectified).
- **Patch:** `LOOPVERIFY_IMG_EXT` sets the image extension in the stereo example (default `.png`, unchanged for EuRoC); the extracted Warehouse frames are JPEG (`.jpg`).
- **Run script** `scripts/run_orbslam2_stereo.sh` for any extracted sequence (same switches as the EuRoC one).
- **Docker Desktop stopped by itself a second time** (found when a rebuild failed: engine pipe missing). Restarted; rebuild then succeeded. Cause unknown.

### M2.7 Bug: Windows line endings in extracted text files (2026-12-19)

- **Symptom:** the first Warehouse run stopped at the first frame: `Failed to load image at: /seq/cam0/data/2200000115.jpg`, although the file existed in the Docker volume and was a valid JPEG.
- **Cause:** `times.txt`, `groundtruth.tum` and `extract_info.yaml` had CRLF line endings. Python's text mode (`Path.write_text`, `np.savetxt` on a path) writes `\r\n` on Windows, so ORB-SLAM2 read `2200000115\r` and opened `2200000115\r.jpg` (confirmed with `od -c` on the log line).
- **Fix:** every text writer in `src/` and `scripts/` now writes `\n` (`src/io_utils.py: savetxt_lf`, `newline="\n"`, `lineterminator="\n"` for CSV). New test `test_text_outputs_use_lf`; it fails on the old extractor and passes now (22 tests pass).
- **Effect on earlier results:** the EuRoC runs used EuRoC's own `times.txt`, so they are not affected. The Escalator GT is the downloaded file, not rewritten. Spot-check outputs (`results/m1_spotcheck/`) were CRLF but are only read by Python; counts do not depend on line endings. The Warehouse data was re-extracted, which changes the sha256 of its `groundtruth.tum` (config updated).

### M2.8 Candidate dump on Warehouse `static_warehouse_robot1`: no candidates (2026-12-19)

Run: `IMAGE=loopverify/orbslam2:m2 DUMP=1 VO=1 VIEWER=0 VOLUME=1 EXT=.jpg bash scripts/run_orbslam2_stereo.sh data/cse/static_warehouse_robot1 configs/orbslam2/cse_warehouse_stereo.yaml results/m2/warehouse_robot1_vo` (re-extracted data, M2.7). Analysis: `scripts/m2_attempt_stages.py configs/m2/warehouse_robot1_attempts.yaml`.

- **Tracking works:** all 19,283 frames tracked, median 88 ms/frame. ATE (evo 1.38.3, `evo_ape tum ... -a --t_max_diff 0.01`, SE(3) alignment) **RMSE 0.094 m**, max 0.209 m, over a 251.9 m path (GT 250.1 m). This also checks the converted camera settings (M2.6) indirectly.
- **Loop candidates:**

| | count |
|---|---|
| keyframes with consistent DBoW2 candidates | 3,363 |
| retrieved candidates | 7,727 |
| stopped at BoW matches < 20 | **7,727 (all)** |
| reached Sim3 RANSAC | 0 |
| BoW matches per candidate: median / max | 2 / 18 |
| GT label at 2 m / 30° (no time gap): true / false | 0 / 7,727 |
| GT distance between the two keyframes: median | 17.4 m |

- **Outcome (negative):** on this sequence ORB-SLAM2's own first geometric check rejects every retrieved candidate, and all of them are false by GT (consistent with M1.8: no same-direction revisits). So with candidates taken where M2.1 takes them (after geometric verification, as ROVER's Alg. 2 assumes), **there is nothing left for any verifier (V0–V3) to accept or reject** on Warehouse robot1. The same happened on MH_01 (M2.5). The M2 candidate table is therefore empty for both sequences; `m2_build_table.py` was not run.
- **Not known:** how ROVER obtained the Warehouse candidates in its Table I (DBoW recall 76.92 % there); the paper does not say how DBoW candidates are geometrically checked before ROVER scores them. This is a design question for the user (asked 2026-12-19), not decided here.
- The bag `data/cse/raw/static_warehouse_robot1.bag` is kept for now (213 GB free on D:); D7 says delete after extraction, which will be done before the Escalator download if space is needed.

### M2.9 Retrieval-stage candidates (user decision D9, 2026-12-19)

**Decision D9 (user):** take loop candidates from ORB-SLAM2's loop retrieval, *before* its geometric verification, and estimate each candidate's relative pose from the stereo data. **Deviation DEV13:** the spec and ROVER (Alg. 2) assume candidates after geometric verification; with ORB-SLAM2's own verification no candidate survives on MH_01 or Warehouse robot1 (M2.5, M2.8), so the verifiers would have nothing to judge.

**Patch** (`env/patches/0002-loopverify-candidate-dump.patch`, image `loopverify/orbslam2:m2`):
- For every consistent DBoW2 candidate of each `ComputeSim3` call: brute-force descriptor matching between the candidate keyframe's map points and the current keyframe's keypoints (Hamming distance <= 100 = `ORBmatcher::TH_HIGH`, ratio test 0.8, one map point per keypoint), then `cv::solvePnPRansac` (OpenCV 3.2, iterative, 300 iterations, 4 px, confidence 0.99, needs >= 6 matches) on the map points expressed in the candidate camera. Output `retrieval_candidates.csv`: match counts, inliers, `pose_ok`, T_cm (candidate camera -> current camera). These fixed values were chosen once, not tuned; the minimum inlier count for a usable pose is a config value (`rover.min_inliers`, 6 here) to be set on validation data.
- `kf_pose_log.csv`: at each attempt, every keyframe pose that changed since it was last logged (and keyframes that became bad). Replaying it (`src/candidates/retrieval_io.py: replay_snapshots`) gives the exact keyframe trajectory at each attempt, without a full snapshot per candidate. Unit tests in `tests/test_retrieval_io.py`.
- **Positive control** `retrieval_selftest.csv`: the same matching + PnP against the current keyframe's best covisible keyframe, whose relative pose is known from tracking.
- Table: `scripts/m2_build_retrieval_table.py` (ROVER on the replayed trajectory, 6 worker processes; GT label; relative-pose error against GT when `gt_to_camera` is set).

**Positive control (matching, PnP and pose conventions are correct):**

| | MH_01 | Warehouse robot1 |
|---|---|---|
| control pairs (skipped: keyframe newer than the pose log) | 422 (10) | 3,084 (116) |
| with a pose (>= 6 inliers) | 422 | 3,084 |
| inliers, median | 216 | 197 |
| distance between the two keyframes, median | 0.084 m | 0.030 m |
| PnP vs tracking error, median / 90th pct | 1.6 / 3.4 cm, 0.20 / 0.38 deg | 0.7 / 1.4 cm, 0.11 / 0.22 deg |

Limitation: the control keyframes are only centimetres apart, so it checks correctness, not robustness to large viewpoint changes.

**GT camera frame on CSE (finding).** The GT pose frame (`carter1/carter_camera_stereo_left`) has y up and z backward, i.e. ORB-SLAM2's camera frame (x right, y down, z forward) rotated 180 deg about x (consistent with Isaac Sim's camera convention; that is my inference). Check on 2,000 random pairs 10 s apart of the Warehouse run: relative-pose disagreement between ORB-SLAM2 and GT, median 8.32 m / 10.3 deg without the rotation, **0.013 m / 0.21 deg with it**. Config key `gt_to_camera: rx180`. Earlier results are not affected: GT labels use distances and relative angles, which a fixed rotation does not change, and evo's ATE aligns positions only.

**MH_01 (development check):** 765 retrieval candidates in 427 attempts, all false by GT (2 m / 30 deg / 30 s); 1 has a PnP pose (5 inliers, below 6); nothing to score.

**Warehouse robot1:**

| | count |
|---|---|
| retrieval candidates (attempts) | 7,259 (3,106) |
| false by GT place label (2 m / 30 deg / 30 s) | 7,259 (all) |
| PnP pose found | 166 |
| ... with >= 6 inliers (scored by ROVER) | 128 |
| PnP inliers: median / 99th pct / max | 0 / 7.4 / 17 |
| posed candidates whose relative pose is correct (<= 0.5 m and 5 deg from GT) | 3 (1 with >= 6 inliers) |
| posed candidates, relative-pose error vs GT: median | 34.6 m, 88.7 deg |
| ROVER (tau = 0.5) accepts | **1 of 128** |
| ... rejects by score > 0.5 | 84 (converged scores: median 12.7, 10th pct 8.3) |
| ... rejects because PGO did not converge in 100 iterations | 43 |

- **The one candidate ROVER accepts has a correct relative pose** (keyframes 258 -> 435, 8.45 m apart on the same straight aisle, same heading, 19.7 s apart; PnP 8.445 m vs GT 8.455 m; ROVER score 0.0065). It is "false" only by the place label (8.45 m > 2 m, 19.7 s < 30 s). So on this sequence ROVER rejects every wrong constraint and accepts the one correct one.
- **Label question:** a candidate can be a wrong *place* (not a revisit) but still a correct *constraint*. The table now has both: `gt_label` (place) and `gt_rel_err_t_m` / `gt_rel_err_r_deg` (constraint error). Which one defines "true" for the evaluation is not decided; to be settled with the tolerances on validation data (D4).
- **Not converging is a solver setting, not ROVER's rule:** the paper rejects if PGO "does not converge" but gives no iteration limit. Effect of a higher limit on the 43 cases: see the next entry.
- **Runtime:** Python ROVER on graphs of 200-4,709 keyframes takes a median of **16.6 s per candidate** (6 processes: 6 min wall for 128). Fine offline; it will matter for E5 and if candidate counts grow.

**Incident: M0 smoke-test trajectory overwritten.** The first MH_01 run of the new dumper used `scripts/run_orbslam2_euroc.sh` without an output folder, and its default is `results/m0_smoke/MH_01_easy`, so the M0 `CameraTrajectory.txt` and `orbslam2.log` were overwritten (the M0 ATE result `ape_se3.zip` and `groundtruth.tum` were not). The `loopverify/orbslam2:m0` tag no longer exists (replaced by later rebuilds). Regenerated with `loopverify/orbslam2:m2` and no `LOOPVERIFY_*` variables, which runs only stock code paths: **ATE RMSE 0.0385 m** (M0: 0.039 m; threads make runs nondeterministic), 0 loops detected, saved as `ape_se3_rerun.zip`. The script now refuses `DUMP=1` or `VO=1` without an explicit output folder, and defaults to the m2 image.
- Build command for the image (missing from the notes): `docker build -f env/Dockerfile.orbslam2 --build-arg BASE_IMAGE=ubuntu:18.04@sha256:152dc042452c496007f07ca9127571cb9c29697f42acbfad72324b2bb2e43c98 -t loopverify/orbslam2:m2 env`.

### M2.10 ROVER iteration limit check (2026-12-19)

`scripts/m2_check_rover_iterations.py`: the 43 Warehouse candidates whose PGO did not converge in 100 iterations, re-scored with 1,000. Result: 34 converge (iterations median 127), all with scores >= 2.41 (median 11.6), so all are still rejected at tau = 0.5; 9 still do not converge. **The 100-iteration limit changes no decision on Warehouse robot1.** The limit stays a config value (`rover.max_iter`).

### M2.11 Escalator `20220216_escalator_day`: ORB-SLAM2 run, tracking error, verified candidates (2026-12-20)

- **Run** (config `configs/m2/escalator_vo.yaml`): `IMAGE=loopverify/orbslam2:m2 DUMP=1 VO=1 VIEWER=0 VOLUME=1 EXT=.jpg bash scripts/run_orbslam2_stereo.sh data/fusionportable/20220216_escalator_day configs/orbslam2/fusionportable_frame_stereo.yaml results/m2/escalator_vo`. 37 min wall-clock; median tracking time 78 ms/frame (mean 91 ms). Settings from M1.9; nothing tuned.
- **Tracking.** 8,727 of 14,277 frames tracked. Tracking was lost for 159–350 s (190 s, 187 m of GT path), 556–579 s and 648–712 s, and recovered by relocalisation each time (one map, no reset).
- **ATE** (evo 1.38.3, SE(3) Umeyama, `results/m2/escalator_vo/ape_se3.zip`): **RMSE 4.17 m**, max 7.79 m. Per tracked segment, aligned separately: 0–159 s 4.02 m; 349–556 s 3.94 m; 579–648 s 0.28 m. Sim(3) scale per segment 0.96–0.98.
- **Cause of the large error (diagnosed, not fixed).** Comparing 1-s displacement magnitudes with GT, all windows where they disagree by more than 0.5 m are escalator rides: ORB-SLAM2 estimates ≈0.1 m/s while GT moves ≈0.53 m/s (45–61 s, 81–85 s, 440–456 s, 527–537 s; GT z between floors). The camera rides the escalator and much of the view moves with it, so visual odometry sees little motion. On walking segments the speeds agree (median 0.86 vs 0.85 m/s). The error jumps by ~6 m within a ride rather than drifting. This is a property of stereo-only VO on this sequence, not evidence of a calibration fault (though the 2–4 % scale offset and the unverified stereo sync, M1.9, are not ruled out as smaller contributors). ROVER ran VINS-Fusion (with IMU) here, which would not have this failure, so **our odometry is much worse than ROVER's on this sequence**, and E1 numbers will not be directly comparable.
- **GT matching window.** The table scripts matched keyframes to GT within 20 ms (fine for Warehouse's 120 Hz GT); Escalator GT is 10 Hz and unsynchronised, so only 3 of 55 candidates matched. Now a config value `gt_max_dt_s` (default 0.02, unchanged for Warehouse); Escalator uses 0.05 s (half the GT period; at 0.85 m/s that is ≤ 4 cm).
- **Candidates past ORB-SLAM2's own geometric verification** (`results/m2/escalator_vo/table/`): **55**, all with ≥ 40 total matches; **all 55 true** at the development tolerance 2 m / 30° (GT distance median 0.11 m, max 0.55 m; angle median 3.3°, max 10.8°). Current keyframes at 364–542 s (second round), loop keyframes at 15–94 s (first round). Estimated path length between them 127–235 m (across the relocalisation gap).
- **ROVER on these 55 true loops:** all converge; scores median 1.10 (min 0.25, max 1.24). **At τ = 0.5 ROVER accepts 1 of 55; at τ = 1.0, 3 of 55.** With this drift, the fixed threshold rejects nearly every true loop. This is the failure mode the adaptive threshold targets, but it is measured on one sequence with unusually bad odometry; no conclusion about ROVER's published numbers.

### M2.12 Bug fix: replay skipped attempts with no pose change; all retrieval tables rebuilt (2026-12-20)

- **Bug.** `kf_pose_log.csv` records, per loop-detection attempt, only the keyframes whose pose changed. When the loop-closing thread lags behind tracking, an attempt can find no change and writes no rows. `replay_snapshots` yielded only attempts that had rows, so `m2_build_retrieval_table.py` silently skipped those attempts' candidates (the `n_candidates_not_in_snapshot` counter did not see them). Found on Escalator: the table had 3,167 rows for 3,339 dumped candidates.
- **Fix.** `replay_snapshots` now yields one snapshot per attempt in `attempts.csv`; an attempt without rows reuses the previous trajectory, which is exact because every change is logged. It raises if the log and `attempts.csv` disagree on order. Two new tests (27 pass). The table summary now also reports `n_candidates_in_dump` and `n_candidates_no_snapshot` (must be 0).
- **Effect on earlier results** (old summaries kept as `retrieval_summary_before_replay_fix.yaml`):

| Sequence | candidates before → after | scored before → after | ROVER decisions |
|---|---|---|---|
| EuRoC MH_01 | 765 → 816 (all false) | 0 → 0 | none to make |
| Warehouse robot1 | 7,259 → 7,885 (all false by place label) | 128 → 150 | **unchanged**: τ = 0.5 accepts 1, the one correct constraint (435 → 258, 0.011 m / 0.41°); rejects all 149 others |
| Escalator | 3,167 → 3,339 | 1,060 → 1,121 | see below |

  Positive control after the fix (median PnP error versus tracking): MH_01 1.6 cm / 0.20°; Warehouse 0.7 cm / 0.11°; Escalator 1.0 cm / 0.19°.
- **Iteration limit re-checked** (`scripts/m2_check_rover_iterations.py`, now takes the run directory): Warehouse 47 non-converged at 100 iterations → 37 converge with 1,000, all scores ≥ 2.41; Escalator 2 → 2 converge, scores 1.89 and 2.86. **No decision changes at τ = 0.5.**

### M2.13 Escalator retrieval-stage table (2026-12-20)

`configs/m2/escalator_retrieval.yaml` → `results/m2/escalator_vo/retrieval_table/`. 2,122 attempts, 3,339 candidates, 3,298 with GT (2 m / 30°, development tolerance): **1,236 true, 2,062 false**. 1,232 have a PnP pose; 1,121 have ≥ 6 inliers and were scored by ROVER (1,105 with GT: 980 true, 125 false). ROVER wall time 7 min on 6 workers (median 2.0 s per candidate).

| ROVER τ | true accepted (of 980) | false accepted (of 125) | precision |
|---|---|---|---|
| 0.5 | 201 (20.5 %) | 13 | 0.939 |
| 1.0 | 291 (29.7 %) | 13 | 0.957 |
| 2.0 | 975 (99.5 %) | 59 | 0.943 |

- Score medians: true 1.09, false 2.12.
- 111 of the 125 scored false candidates join different floors (|Δz| > 3 m in GT); ROVER rejects all of them at τ = 0.5 and 1.0.
- The 13 false candidates accepted at τ = 0.5 are all on the same floor, 1.4–3.7 m apart in GT: near misses under the 2 m tolerance, not aliasing. Whether they count as false depends on the label definition (open, decided on validation data).
- Positive control: 2,378 covisible pairs, all posed; error median 1.0 cm / 0.19°, p90 2.7 cm / 0.37°.

### M1/M2 status

- **M1 done:** loaders and extractor for both datasets; labeller spot-checked (Escalator GT, M1.6; Warehouse GT, M1.8); true/false candidate counts logged for both (M2.9, M2.11–M2.13).
- **M2 done:** dump files exist for every dataset (Warehouse robot1, Escalator; MH_01 as development); `tests/test_dump_io.py` and `tests/test_retrieval_io.py` reload them; tables carry poses, ROVER score, path length and label.

## M3: baseline V0 reproduced, E1 (started 2026-12-20)

### M3.1 Decisions and a problem with the split (2026-12-20)

- **User go-ahead for M3** with the two proposed defaults: (D10) split Escalator by time, round 1 for validation and round 2 for test, Warehouse for false-loop rejection only; (D11) keep stereo-only ORB-SLAM2 and report the escalator drift as it is.
- **D10 does not work as proposed.** Counting labelled retrieval-stage candidates by the current keyframe's time: round 1 (cur_t < 315 s) has 1,252 candidates and **0 true** (18 scored, all false); round 2 has 2,046 candidates and all 1,236 true. A revisit's current keyframe is always in round 2, and tracking was lost for 159–350 s anyway. So round 1 cannot be used to tune thresholds. **To be decided by the user before M4** (M4 is the first milestone that fits anything). V0 has no fitted parameter (τ = 0.5 is the paper's), so E1 below is reported on all candidates without leaking anything.
- **ROVER's Table I** (arXiv v2, AP / MR in %): Warehouse 100.00 / 100.00; Escalator 97.77 / 61.54. Reference rows for context: DBoW 88.72 / 76.92 and 91.03 / 5.38; ORB-NN (GV with ORB matches) 90.18 / 76.92 and 95.55 / 32.31. Metrics follow GV-Bench: MR = maximum recall at 100 % precision; AP = average precision. **Not stated in the paper:** how the Table I candidate sets were generated (retrieval method, top-k, number of candidates), the label tolerance, or how candidates without a relative pose or with non-converged PGO enter AP. Inference (mine): every Escalator MR in Table I is a multiple of 1/130 (61.54 % = 80/130, 5.38 % = 7/130) and every Warehouse MR a multiple of 1/13, which suggests 130 and 13 positive candidates.

### M3.2 E1 protocol

`scripts/m3_e1_baseline.py configs/m3/e1_v0.yaml` → `results/m3/e1/` (`metrics.csv`, `pr_curves.csv`, `summary.yaml`); figure `scripts/m3_plot_e1.py results/m3/e1` → `fig_e1_escalator_pr.png`. Metrics in `src/eval/metrics.py` (7 tests; 34 tests pass in total): step-wise AP (as scikit-learn's `average_precision_score`), MR = largest recall at precision 1, tied confidences accepted together.

- **Candidate sets.** `verified`: passed ORB-SLAM2's own check (≥ 40 matches). `retrieval_posed`: retrieval stage with a PnP pose of ≥ 6 inliers, which is what a verifier receives. `retrieval_all`: all retrieval-stage candidates; those without a pose are rejected at every threshold.
- **Scorers.** ROVER (confidence = −score; non-converged → rejected) and, for reference, the geometric inlier count, like the GV rows of Table I.
- **Labels.** `place` (2 m / 30°, GT time gap ≥ 30 s); `place_revisit` (same, but candidates whose GT time gap is < 30 s are left out); `constraint` for Warehouse (measured relative pose within 0.5 m / 5° of GT). A sensitivity grid of 1–5 m × 15–45° is in `metrics.csv`.
- **Why `place_revisit` exists** (found while checking E1). ROVER's 12 lowest scores on Escalator were all labelled false. They are matches with keyframes only 4–5.5 s earlier (same pass; ORB-SLAM2's retrieval does not exclude them when the keyframes are not covisible), 1.4–3.7 m apart, small relative angle. The ≥ 30 s gap makes them false at any distance tolerance. ROVER gives them scores near 0 because a constraint between nearly consecutive keyframes barely moves the trajectory, which is correct behaviour: the constraint is right, just not a revisit. Under `place` they set MR to 0. Both labels are reported; which one is used from M4 on is to be settled on validation data together with the tolerance (D4).

### M3.3 E1 results (2026-12-20)

**Escalator** (AP / MR in %, tolerance 2 m / 30°):

| Candidate set | Label | pos / neg | ROVER AP | ROVER MR | ROVER at τ = 0.5: TP / FP (recall) | Inlier count AP / MR |
|---|---|---|---|---|---|---|
| verified | place | 55 / 0 | 100 | 100 (trivial: no negatives) | 1 / 0 (1.8 %) | 100 / 100 |
| retrieval_posed | place | 980 / 125 | 94.24 | 0.00 | 201 / 13 (20.5 %) | 96.08 / 45.71 |
| retrieval_posed | place_revisit | 980 / 109 | **99.93** | **80.20** | 201 / 0 (20.5 %) | 96.32 / 45.71 |
| retrieval_all | place | 1,236 / 2,062 | 74.72 | 0.00 | 201 / 13 (16.3 %) | 86.34 / 36.25 |
| retrieval_all | place_revisit | 1,236 / 1,206 | 79.23 | 63.59 | 201 / 0 (16.3 %) | 88.75 / 36.25 |
| **Paper, Table I** | not stated | inferred 130 positive | **97.77** | **61.54** | | ORB-NN 95.55 / 32.31 |

- Sensitivity (`retrieval_posed`, `place_revisit`): ROVER AP 96.55–99.93 over the grid; **MR is unstable: 0.0 at ≤ 1 m or 15°, 0.10 at 2–3 m / 15°, 76–80 at ≥ 2 m / 30°.** The inlier-count reference: AP 94.9–98.1, MR 14.8–45.7.
- **ROVER's ranking is good but τ = 0.5 is far too strict here.** Precision stays 1 up to a score of 1.164 (recall 80.2 %); at τ = 0.5 recall is 20.5 %, at 1.0 29.7 %, at 1.2 91.9 % (precision 0.999), at 2.0 99.5 % (precision 0.956). True loops after 130–235 m of drift score about 1.1. **Not a result yet:** this threshold was read off the same candidates, not chosen on validation data.

**Warehouse robot1:** no revisits, so under the place labels there are no positives and AP/MR are undefined (0 positives / 150 posed). ROVER at τ = 0.5 accepts 1 candidate, which is labelled false by place but is the one correct constraint. Under the `constraint` label (1 positive / 149): ROVER AP 100, MR 100 (trivial with a single positive); inlier count AP 0.67, MR 0. **Paper: AP 100, MR 100**, with (inferred) 13 positives that the paper's own "no revisits" statement does not explain (M0.4).

### M3.4 Explaining the gap to Table I

Our Escalator numbers come out **above** the paper's under `place_revisit` (AP 99.93 vs 97.77, MR 80.20 vs 61.54) and far below under `place` (MR 0). Neither is a reproduction, for these reasons:
1. **Different odometry.** ROVER used VINS-Fusion (stereo fisheye + IMU) on Escalator. We use stereo ORB-SLAM2 without IMU, which stalls on escalators (ATE 4.17 m, M2.11). ROVER's score depends directly on the odometry.
2. **Different candidate sets.** The paper does not say how Table I candidates were produced. Ours are ORB-SLAM2 DBoW2 retrievals with a PnP pose: 980 positives, against 130 inferred for the paper.
3. **Unknown label definition.** The tolerance and the handling of same-pass matches are not stated, and MR swings from 0 to 80 % with them here. Any MR comparison is therefore dominated by the labelling.
4. **Sequence identity** is consistent with the paper's description but not confirmed (V7).
5. **Implementation details** not given in the paper: our PGO solver, identity information matrices, the 100-iteration limit (checked to change no decision, M2.12), and how candidates without a pose or with non-converged PGO enter AP (rejected here).
6. **Warehouse** cannot be compared: the paper's positives contradict its "no revisits" statement, and we have none.

What does carry over: ROVER separates revisits from false loops well (`place_revisit`, posed candidates: AP 96.55–99.93 over the tolerance grid, above the inlier-count reference at every grid point; under `place` it is below it, 94.24 vs 96.08, because of the same-pass matches), rejects every cross-floor false candidate, and its fixed τ = 0.5 loses most true loops when the odometry drifts. That last point is the hypothesis the remaining milestones test.

### M3.5 Decision D12: validation/test split (2026-12-20)

User decision, replacing D10 (round 1 of Escalator has no true loops, M3.1): **fit and tune everything on Warehouse robot1; Escalator `20220216_escalator_day` is the test set and is not used for any fitting or tuning.** The drift model needs only odometry and GT, not loops, so Warehouse can provide it. Known risk, to be reported as it comes out: Warehouse has no escalator-style odometry stall, so a model fitted there may underestimate the drift on Escalator. The E1 threshold observation (M3.3, τ ≈ 1.16) was read off Escalator and must not be used to set any parameter.

## M4: uncertainty models V1 and V2a (started 2026-12-20)

User go-ahead for M4 on 2026-12-20. Everything here is fitted on Warehouse robot1 only (D12); Escalator is not looked at.

### M4.1 Data and method

- `src/uncertainty/drift.py` (8 tests in `tests/test_drift.py`; 42 tests pass): relative-pose error between keyframes i < j, E_ij = inv(G_i⁻¹G_j)·(X_i⁻¹X_j), from estimated (X) and GT (G) camera poses; e_t = ‖translation‖ (m), e_r = rotation angle (deg). Path length L = metres along the **estimated** keyframe trajectory between i and j (available online; decision in the M0 report). The tests check zero error for a perfect estimate, invariance to a global rigid transform, a known offset, and that fitting a synthetic random walk recovers d0 within 15 % and exponent 0.5 ± 0.1.
- `scripts/m4_fit_drift.py configs/m4/drift_warehouse.yaml` → `results/m4/drift_warehouse/` (`bins.csv`, `fit.yaml`); figure `scripts/m4_plot_drift.py results/m4/drift_warehouse` → `fig_drift_vs_path_length.png`. 3.5 min.
- Trajectory: the VO-mode run of M2.8 (no loop applied), keyframe poses at the end of the run (last state of `kf_pose_log.csv`): 5,823 keyframes, all with GT (timestamps match exactly), 248.3 m estimated vs 248.6 m GT. GT converted to the ORB-SLAM2 camera frame with rx180 (M2.9).
- Pairs: every 5th keyframe as start, all later keyframes as end: 3,392,480 pairs (overlapping, so not independent; the fit is a point estimate, no confidence intervals are claimed). 25 log-spaced bins from 0.26 to 207 m, all with ≥ 4,465 pairs. Models are fitted by least squares on log(per-bin RMS), equal weight per bin.

### M4.2 Results (Warehouse robot1, stereo ORB-SLAM2 VO)

| Model | Translation drift σ_t(L) | log-RMSE | Rotation drift σ_r(L) | log-RMSE |
|---|---|---|---|---|
| V1: d0·√L (spec) | d0 = 0.01133 m/√m | 0.53 | 0.1049 °/√m | 0.63 |
| linear: c·L | c = 0.003654 | 0.48 | 0.03383 °/m | 1.57 |
| **V2a: a·L^b** | **a = 0.006228, b = 0.764** | **0.17** | a = 0.2199, b = 0.173 | 0.10 |

- **Translation drift grows faster than √L and slower than L** (exponent 0.76). The spec's random-walk assumption for V1 does not hold here: V1 overestimates drift below ~10 m and underestimates it above (at 200 m: V1 0.16 m, V2a 0.35 m, measured 0.35 m). This is what E7 (sqrt vs linear) is meant to probe; V2a is the better fit on this sequence.
- **Rotation drift is dominated by a floor of ~0.2°**: even consecutive keyframes with almost no rotation differ from GT by a median 0.10–0.17° (checked: GT and keyframe stamps match exactly, so it is ORB-SLAM2's per-keyframe orientation noise, not a timing artefact). The rotation "power law" (b = 0.17) mostly describes that floor; growth on top of it is slow (0.2° → 0.6° over 0.3–130 m). The last two bins (167, 207 m) fall again, because few start keyframes reach that far.
- **Fit range:** 0.26–207 m, max drift 0.35 m. Escalator loops span 127–235 m of estimated path (M2.11) with an escalator stall that Warehouse does not have, so applying these models there is an extrapolation in kind, if not in length. Expected consequence, to be reported in M5: σ from this fit will be far below the actual Escalator drift.

### M4.3 What M5 uses

- V1: σ1(L) = 0.01133·√L (m). V2a: σ2(L) = 0.006228·L^0.764 (m). Both read from `results/m4/drift_warehouse/fit.yaml`, not copied by hand.
- V3: Σ_ij = diag(σ_t²/3 ×3, (σ_r in rad)²/3 ×3) from the V2a translation and rotation models (`uncertainty.drift.covariance`; DEV16).
- γ, τ_floor and p are verifier parameters, tuned in M5, also on Warehouse only. Warehouse has no true loops, so they can only be tuned for false-loop rejection there (for example, the most permissive setting that still accepts no wrong constraint). How to tune them is an M5 decision.

## M5: verifiers V1, V2, V3, V2+V3 and offline comparison (started 2026-12-20)

User go-ahead for M5 on 2026-12-20, with the proposed tuning protocol (D13): τ_floor = τ0 = 0.5; γ = the largest value that accepts no wrong constraint on Warehouse (× 0.99 margin); V3 at p = 0.99, not tuned.

### M5.1 Code

- `src/verifiers/adaptive.py` (6 tests in `tests/test_adaptive.py`; 48 tests pass): the rules of spec 4.3, γ tuning, and one confidence per variant for precision–recall curves. V1/V2: −(s − τ_floor)/σ(L), so sweeping the threshold sweeps γ. V3: −m with m = rᵀΣ⁻¹r. V2+V3: V2's confidence where V3 passes at p = 0.99, rejected elsewhere.
- `scripts/m5_residuals.py <dump> <csv>`: r = Log(inv(T_odom) T_loop) per posed candidate, with T_odom from the replayed snapshot at the candidate's attempt. Warehouse 193, Escalator 1,232 rows; L matches the M2 tables (checked at load).
- `scripts/m5_e2_variants.py configs/m5/e2.yaml` → `results/m5/e2/` (`tuning.yaml`, `metrics.csv`, `pr_curves.csv`, `summary.yaml`); figure `scripts/m5_plot_e2.py results/m5/e2` → `fig_e2_escalator_pr.png`.

### M5.2 Tuning on Warehouse (validation)

150 posed candidates: 149 wrong constraints, 1 right. 102 of the wrong ones converge; their smallest ratio (s − 0.5)/σ(L) is 62.45 for V1 and 38.91 for V2, so **γ1 = 61.83, γ2 = 38.52**. Check on Warehouse: every variant (V0, V1, V2, V3, V2+V3) accepts 0 wrong and the 1 right constraint. χ²₆(0.99) = 16.81.

### M5.3 E2 results on Escalator (test), posed retrieval-stage candidates, 2 m / 30°

| Variant | place: AP / MR | place: operating point TP / FP | place_revisit: AP / MR | place_revisit: operating point TP / FP (recall) |
|---|---|---|---|---|
| V0 (τ0 = 0.5) | 94.24 / 0.00 | 201 / 13 | 99.93 / 80.20 | 201 / 0 (20.5 %) |
| V1 (γ = 61.8) | 94.28 / 0.00 | 980 / 122 | 99.98 / 98.47 | 980 / 108 (100 %) |
| **V2 (γ = 38.5)** | 94.30 / 0.00 | 980 / 121 | **100.00 / 98.88** | 980 / 108 (100 %) |
| V3 (p = 0.99) | 92.65 / 16.43 | 0 / 0 | 93.65 / 22.76 | 0 / 0 (0 %) |
| V2+V3 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

(980 positives; negatives 125 under place, 109 under place_revisit. `retrieval_all` and the tolerance grid are in `metrics.csv`.)

- **H1, ranking (threshold-free): small gain.** Normalising the ROVER score by the expected drift raises MR from 80.20 to 98.47 (V1) and 98.88 (V2) under place_revisit; AP from 99.93 to 100.00. Under the place label nothing changes (MR 0 for all: the same-pass matches have the lowest scores whatever the normalisation).
- **The tuned operating points do not transfer: negative result.** Warehouse's wrong constraints are all far off (converged scores ≥ 2.41), so the "largest γ with no wrong acceptance" is huge. On Escalator the V1/V2 thresholds then accept nearly everything: all 980 true loops, but also 108 of 109 false ones (precision 0.90). V0 at τ0 = 0.5 accepts 201 true and 0 false. **With this validation set, V1/V2 are worse than V0 at the operating point**, because the validation set has no hard negatives (no near-threshold false loop) to bound γ. This was not retuned on Escalator (test set).
- **V3 fails on this test set.** With Σ from the Warehouse drift model (σ ≈ 0.33 m at the median true-loop path length of 179 m) and actual Escalator drift of metres (ATE 4.17 m, escalator stall), every true loop's residual is far outside the χ² gate: 0 accepted at p = 0.99, so V2+V3 accepts nothing. Its ranking is also worse than V0's (AP 93.65 vs 99.93). This is the risk noted in M4.2 (σ fitted on Warehouse is far below the Escalator drift).
- True loops on the test set: estimated path length 54–236 m (median 179 m); median ROVER score 1.09; σ1 = 0.15 m and σ2 = 0.33 m at the median L.

### M5.4 Decisions D14 and D15 (2026-12-20)

- **D14 (operating point):** the γ tuned on Warehouse stays the official result (negative at the operating point, M5.3). Add a γ sweep on a fixed grid so the whole trade-off is visible. Nothing is retuned on the test set.
- **D15 (E3 design), user-approved:** every keyframe-to-keyframe odometry step U_k = X_k⁻¹X_{k+1} of each replayed snapshot is perturbed, U'_k = U_k·Exp(ξ_k), with ξ_k ~ N(0, diag(σ_t² I, σ_r² I)), σ_t = k·√d_k (d_k = step length), at k ∈ {0, 0.01, 0.02, 0.05} m/√m. The noise is seeded by (level, keyframe pair), so every snapshot sees the same noise on the same step. At each level: refit the drift model and γ on noisy Warehouse, re-score ROVER and the residuals on noisy Escalator, repeat E2. The loop measurement (PnP) and GT labels are unchanged.
- **Choice within D15 (mine, logged as DEV17):** rotation noise σ_r = (k / 100 m)·√d_k rad. With the same k in rad/√m, rotation would dominate position drift through the lever arm (≈ 6 m at 180 m for k = 0.05); with k/100 m both contribute drift of similar size (≈ 1 m and ≈ 0.6 m at 180 m for k = 0.05). If a keyframe between two others is culled, the new step gets a new draw, so noise is consistent only for steps that persist.

### M5.5 γ sweep on Escalator (reporting only, D14)

`results/m5/e2/gamma_sweep.csv` (posed candidates, 2 m / 30°). **Read off the test set: no parameter is set from it.** Under place_revisit (980 true / 109 false):

| γ | V1 TP / FP | V2 TP / FP |
|---|---|---|
| 0 (= V0) | 201 / 0 | 201 / 0 |
| 1 | 209 / 0 | 222 / 0 |
| 2 | 222 / 0 | **826 / 0** |
| 4 | **710 / 0** | 973 / 2 |
| 8 | 974 / 2 | 980 / 17 |
| 16 | 979 / 39 | 980 / 107 |
| 38.5 / 61.8 (tuned) | 980 / 108 | 980 / 108 |

So an operating point exists on this test set where V2 recovers 84 % of true loops (V1 72 %) with no false loop, against 20.5 % for V0; the Warehouse-tuned γ is about 10–20× past it. Under the place label the 13 same-pass matches are accepted at every γ (they have the lowest scores), so precision there tops out at 0.985.

### M5.6 E3 implementation

- `src/synthetic/odometry_noise.py` (4 tests: zero noise is the identity; deterministic; steps shared between snapshots get the same noise; endpoint drift std matches k·√L within 15 %).
- `scripts/m5_e3_noise.py configs/m5/e3.yaml [k ...]` → `results/m5/e3/k_<k>/` and `e3_summary.csv`. Per level it writes noisy copies of both M2 tables (path length, ROVER score) and the residuals, refits the drift model on the noisy final Warehouse trajectory (`scripts/m4_fit_drift.py`, now with a reusable `fit_trajectory`), and runs the unchanged E2 script with γ retuned on noisy Warehouse. Seed 20261220·100 + level index.
- **Check, k = 0:** reproduces E2 exactly (all AP, MR and operating-point counts; drift fit identical; γ equal to 9 significant digits, from the text round trip). 8 + 15 min.

### M5.7 E3 results (drift stress test)

Run: `scripts/m5_e3_noise.py configs/m5/e3.yaml` (levels 0.01, 0.02, 0.05; k = 0 from M5.6), figure `scripts/m5_plot_e3.py results/m5/e3` → `results/m5/e3/fig_e3_noise.png`, table `results/m5/e3/e3_summary.csv`. Noise on both Warehouse (refit drift model and γ) and Escalator (re-scored ROVER). All 150 Warehouse and 1,121 Escalator posed candidates scored at every level.

Escalator, posed candidates, label place_revisit (980 true / 109 false):

| k (m/√m) | Warehouse drift at 100 m | V0 AP / MR | V2 AP / MR | V2 tuned γ | V2 operating point (TP / FP) | V0 operating point |
|---|---|---|---|---|---|---|
| 0 | 0.21 m | 99.93 / 80.20 | 100.00 / 98.88 | 38.52 | 980 / 108 | 201 / 0 |
| 0.01 | 0.29 m | 99.93 / 82.45 | 99.99 / 98.57 | 25.96 | 980 / 108 | 201 / 0 |
| 0.02 | 0.33 m | 99.94 / 87.24 | 99.98 / 98.47 | 20.83 | 980 / 108 | 187 / 0 |
| 0.05 | 0.85 m | 99.74 / 30.71 | 99.95 / 79.29 | 7.82 | 980 / 108 | 194 / 0 |

V1 is within 0.4 points of V2 at every level. V3 accepts nothing at any level (MR 20.7–22.8, AP falls 93.7 → 87.1); V2+V3 accepts nothing.

Findings, as they are:
- **H2 (gain grows with drift) is partly supported in ranking only.** The MR gap V2 − V0 is 18.7, 16.1, 11.2 and 48.6 points. It does not grow steadily: V0's MR rises slightly at small k (noise does not move every score the same way) and collapses only at k = 0.05. One seed per level, so the non-monotone part may be noise; not concluded.
- **The operating-point failure (M5.3) does not go away with drift.** Refitting on noisy Warehouse lowers the tuned γ (38.5 → 7.8) but it is still far above what Escalator's false loops need: 108 of 109 false accepted at every level. Warehouse still has no hard negatives.
- **AP is flat for V0–V2** (≥ 99.7): the drift levels added here (≤ 0.85 m per 100 m) are small next to Escalator's own escalator-ride drift (ATE 4.2 m), so the test set is already dominated by its own drift.
- Under the place label MR is 0 for all of V0–V2 at all levels (same-pass matches), as in E2.

## M6: end-to-end integration (started 2026-12-20)

The user said "start" while E3 was still running; taken as the go-ahead for M6. The M5 report follows when E3 finishes.

### M6.1 C++ verifier and check against Python

- `third_party/ORB_SLAM2/{include,src}/LoopVerifier.{h,cc}` (in `env/patches/0002-loopverify-candidate-dump.patch`, image `loopverify/orbslam2:m6`): port of the Python ROVER score (same LM schedule, convergence tests, Umeyama), path length, V3 Mahalanobis and the rules V0, V1, V2, V3, V2+V3. Eigen only (SimplicialLDLT on the sparse normal equations).
- Hook: `LoopClosing::VerifyLoop()` runs after ORB-SLAM2's own `ComputeSim3` succeeds and before `CorrectLoop`; a rejected loop is discarded as in VO mode. Settings from `LOOPVERIFY_VERIFIER` (none | V0 | V1 | V2 | V3 | V2+V3), `LOOPVERIFY_TAU0`, `_TAU_FLOOR`, `_GAMMA`, `_CHI2`, `_SCALED_{KIND,A,B}`, `_TRANS_*`, `_ROT_*`; every decision is logged to `LOOPVERIFY_VERIFIER_LOG` (CSV). Unset = unchanged ORB-SLAM2.
- Check (`scripts/m6_cpp_check.py configs/m6/cpp_check.yaml` → `results/m6/cpp_check/`): 90 seeded real candidates (30 Warehouse, 60 Escalator, snapshots up to 4,734 keyframes). Convergence agrees 90/90, V0 decision at τ = 0.5 agrees 90/90, |Δscore| ≤ 1.2e-8 m (median 2.8e-12), |ΔL| ≤ 5e-10 m, relative Δm ≤ 4.3e-12.
- Speed (indicative only, measured while E3 used 6 cores): median 288 ms, max 3.9 s per candidate, against a median of 17 s in Python.

### M6.2 Decision D16 and E4 setup

- **D16 (user, 2026-12-20):** the verifier sits after ORB-SLAM2's own Sim3 check, before `CorrectLoop` (as built in M6.1). Consequence, stated before the runs: on Escalator the 55 loops reaching the verifier in M2 were all true, so E4 measures the cost of rejecting true loops, not protection against false ones; on Warehouse no loop passes the Sim3 check (M2.8), so every variant gives the same run.
- **Variants:** official values only (none, V0 τ0 = 0.5, V1 γ = 61.83, V2 γ = 38.52, V3 p = 0.99, V2+V3), from `results/m5/e2/tuning.yaml` and the M4 fit; nothing from the test set.
- `configs/m6/e4.yaml`, `scripts/m6_e4.py` → `results/m6/e4/<sequence>/<variant>/` and `e4_summary.csv` (ATE with evo 1.38.3, SE(3) alignment, `--t_max_diff` 0.05 s Escalator / 0.01 s Warehouse; loops applied = "Loop detected!" lines in the ORB-SLAM2 log; verifier calls/accepts from `verifier_log.csv`). `scripts/run_orbslam2_stereo.sh` passes the `LOOPVERIFY_*` verifier variables on.
- **Deviation (DEV18):** Warehouse runs only none and V2 (the spec asks for every variant). With no loop reaching the verifier the variants cannot differ; the V2 run's verifier log is the check (it must be empty).
- E4 starts after E3 so all runs see the same CPU load. First start (05:36) failed before ORB-SLAM2 ran: Python resolved a bare `bash` to WSL bash in System32; `scripts/m6_e4.py` now takes bash from PATH (Git Bash) or `LOOPVERIFY_BASH`. Restarted 05:39. One run per variant: ORB-SLAM2 is not deterministic, so ATE differences smaller than the run-to-run spread are not meaningful (spread not measured yet).

### M6.3 E4 Escalator run killed out of memory (2026-12-20)

- Escalator / none (full ORB-SLAM2, loop correction on), started 05:37, killed at 06:04 after 6 loop closures, each followed by a global bundle adjustment (GBA). Kernel log in the Docker VM: `Out of memory: Killed process (stereo_euroc) total-vm 9.3 GB, anon-rss 5.46 GB`. The Docker VM has 6.1 GB (host 11.8 GB, no `.wslconfig`). Log kept in `results/m6/e4/escalator/none_oom_0605/`.
- The M2 Escalator run did not hit this because VO mode never corrects loops, so no GBA ran.
- Warehouse E4 runs started instead (no loop passes the Sim3 check there, so no GBA expected). Escalator E4 waits for a decision from the user on memory.
- `scripts/m6_e4.py`: summary step no longer fails when no run has finished.
- **Fix (user decision, 2026-12-20, "Add swap to WSL"):** `C:\Users\HP\.wslconfig` now sets `memory=8GB`, `swap=24GB`, `swapFile=D:\WSL\swap.vhdx` (swap on D: because C: had 42 GB free). WSL and Docker restarted; inside Docker: 7.9 GB memory, 24 GB swap. Undo by deleting the file and running `wsl --shutdown`. Escalator E4 restarted 15:36.
- **Warehouse E4 (done):** none ATE 0.129 m, V2 ATE 0.133 m (19,283 poses each); 0 loops, 0 GBA, 0 verifier calls in both (V2 run: verifier configured as logged at start, no `verifier_log.csv` written, which happens only on a call). The 4 mm difference is run-to-run spread. The M2 VO run gave 0.094 m on the same sequence with no loop either, so the spread between runs can be several cm: ATE differences of that size in E4 are not meaningful.

### M6.4 E4 results (end-to-end, one run per variant)

Raw: `results/m6/e4/<sequence>/<variant>/`; tables `e4_summary.csv` (`scripts/m6_e4.py`) and `e4_common.csv` (`scripts/m6_e4_common.py`). Escalator runs 15:36–22:55 on the laptop (8 GB + swap Docker VM).

**Problem found in the per-run ATE:** ORB-SLAM2 writes no pose for frames where tracking is lost, and the variants lose different frames (Escalator: 38.5–61.2 % of 14,277 frames tracked). Per-run ATE is therefore over different frame sets and not comparable. `e4_common.csv` restricts every run to the 5,402 frames all six Escalator runs tracked (5,344 matched to ground truth) and aligns each on them (SE(3)). The common-frame numbers are the E4 result.

| Escalator | tracked frames | loops closed | verifier calls → accepted | GBA runs | ATE RMSE, own frames | **ATE RMSE, common frames** |
|---|---|---|---|---|---|---|
| none | 60.3 % | 5 | – | 5 | 4.65 m | **3.81 m** |
| V0 | 60.5 % | 3 | 64 → 3 | 2 | 4.12 m | **3.72 m** |
| V1 | 60.6 % | 5 | 5 → 5 | 4 | 4.40 m | **3.74 m** |
| V2 | 61.2 % | 3 | 3 → 3 | 3 | 4.53 m | **3.79 m** |
| V3 | 38.5 % | 0 | 103 → 0 | 0 | 3.85 m | **3.85 m** |
| V2+V3 | 56.4 % | 0 | 128 → 0 | 0 | 4.13 m | **4.08 m** |

Warehouse: none 0.129 m, V2 0.133 m, 100 % tracked, no loop reached the verifier (as expected, D16/DEV18).

- **Every loop that reached a verifier on Escalator was a true revisit** (ground-truth distance ≤ 2 m for all 301 decisions that have ground truth within 0.05 s, of 303 logged across the five verifier runs; median 0.1 m; corrected in M8.1, previously "304"), as predicted from M2. V0 rejected 61 of 64, V3 103 of 103, V2+V3 128 of 128 (126 with ground truth; corrected in M8.1): they rejected only true loops. V1 and V2 accepted every loop they saw.
- **ATE does not separate the variants.** On common frames all six lie within 3.72–4.08 m. With one run each and a run-to-run spread already seen at several cm on Warehouse (0.094 vs 0.129 vs 0.133 m with no loop at all), no ranking is claimed. Closing loops did not reduce Escalator ATE here: the error is dominated by the escalator-ride drift and long tracking losses (40–60 % of frames untracked), which loop closure in ORB-SLAM2 does not fix.
- **Not a test of false-loop protection.** With the verifier after ORB-SLAM2's Sim3 check (D16), no false loop reached it on either sequence; E4 shows only the cost side, and that cost is not visible in ATE on this sequence.
- The runs diverge after the first decision (different maps, different later candidates), so call counts differ between variants (V1 5 calls, V0 64).
- Tracking loss also differs by variant (V3 38.5 %); with one run each this cannot be attributed to the verifier.

### M6.5 E5 results (runtime, H3)

Run: `LOOPVERIFY_REMOTE=<user@host> python scripts/m6_e5.py configs/m6/e5.yaml` → `results/m6/e5/` (`raw/`, `per_case.csv`, `summary.csv`, `overhead.csv`, `e4_totals.csv`). The host is not stored in the repo.

- **Machine:** the user's remote workstation (Intel Xeon W-2275, 28 cores, 31 GB, Pop!_OS 22.04), otherwise idle (load 0.66 at start). Verifier built natively with ORB-SLAM2's Release flags (`-std=c++11 -O3 -march=native`), Eigen 3.3.4 headers copied from the `loopverify/orbslam2:m6` image. 90 M6.1 check cases, 5 variants, 7 repeats, pinned to one core (`taskset -c 2`), 22:58–23:09. Same V0 decision as the laptop C++ build on 90/90 cases.

| variant | median ms | mean ms | p90 ms | max ms | accepts (of 90) |
|---|---|---|---|---|---|
| V0 | 156.7 | 325.9 | 892.8 | 1747.0 | 8 |
| V1 | 156.8 | 325.9 | 894.0 | 1747.4 | 60 |
| V2 | 156.7 | 325.8 | 893.3 | 1749.2 | 60 |
| V3 | 0.004 | 0.005 | 0.007 | 0.018 | 0 |
| V2+V3 | 0.004 | 0.005 | 0.007 | 0.018 | 0 |

- **H3 supported.** Paired per case against V0, the adaptive threshold (σ(L) and the comparison) adds a median of −0.05 ms (V1) and −0.08 ms (V2), i.e. below the repeat-to-repeat spread (p90 |difference| 2.5 ms) and < 0.1 % of the ROVER verification itself. The cost is the pose-graph optimisation, not the gate. **Correction (M8.1):** `verify()` computes the path length for every variant, V0 included, so this paired difference does not contain the path-length cost; that cost is bounded by V3's total time (~4 µs, which includes it).
- **V3 is ~4 µs** because it needs no PGO (one SE(3) log and a 6×6 quadratic form). V2+V3 checks V3 first and skips ROVER when V3 rejects; V3 rejected all 90 cases here, so the V2+V3 time shown is the reject path only. When V3 accepts, V2+V3 costs about as much as V2.
- Time per candidate depends more on the number of LM iterations than on graph size (V0 median 204 / 106 / 156 ms for < 1,000 / 1,000–2,500 / 2,500–5,000 keyframes).
- **Total per run (E4, laptop, from the verifier logs):** V0 18.4 s over 64 calls, V1 3.6 s / 5, V2 1.7 s / 3, V3 0.009 s / 103, V2+V3 0.027 s / 128, against runs of about 1 h. The totals differ mainly because the runs diverge and see different numbers of candidates, not because of per-candidate cost.
- **Deviation (DEV19):** E5 per-candidate timing uses a native g++ 11.4 build on the remote machine, not the Docker image's g++ 7.5 used for E4 (Docker was not available to the user's account there at the time). Same source, flags and Eigen version; absolute times are therefore specific to that compiler and machine. E4 totals are from the laptop and are not comparable in absolute terms to the E5 per-candidate table.

## M7: synthetic experiments and ablations (started 2026-12-20)

### M7.1 Pose-graph benchmarks (V10 resolved for two graphs)

- Source: SLAM++ data folder, <https://sourceforge.net/projects/slam-plus-plus/files/data/> and its `ground truth/` subfolder (fetched 2026-12-20, `data/posegraphs/raw/`, sha256 in the shell log below). Luca Carlone's page still timed out (`curl` returned nothing in 40 s).
  - `gt/sphere2500_groundtruth_solution.txt` (2,500 poses), `gt/sphere2500_groundtruth.txt` (noise-free, 4,949 edges, 2,450 loops; every loop links poses 50 apart, 3.06 m).
  - `gt/manhattanOlson3500_groundtruth_solution.txt` (3,500 poses), `gt/manhattanOlson3500_groundtruth.txt` (noise-free, 5,598 edges, 2,099 loops, 1.0–4.47 m).
  - Also kept: `sphere2500.txt`, `parking-garage.txt`, `manhattanOlson3500.txt`, `intel.txt` (noisy versions, unused). Intel, CSAIL and parking-garage have no ground truth there, so they are not used.
  - sha256: sphere2500_groundtruth_solution 46f75f79…, sphere2500_groundtruth b9cfd29c…, manhattanOlson3500_groundtruth_solution 764673c6…, manhattanOlson3500_groundtruth 058854bc….
- **Conventions, checked not assumed:** composing consecutive ground-truth vertices and comparing with the noise-free edges. Sphere2500 vertices are `x y z` + axis-angle; its edges are `x y z` + extrinsic xyz Euler angles (roll, pitch, yaw): agreement 1.2e-6 median, 4e-6 max (print precision). Every other combination tried was off by 5e-3 to 1.6. Manhattan3500: `x y θ`, edges `dx dy dθ`, agreement 1e-6. Manhattan is lifted to SE(3) with z = 0.

### M7.2 E6 design (decisions D17, D18)

- **D17 (user, "Copy a real loop's offset"):** true candidates are the graph's own loop edges (≥ 20 poses apart) measured as G_c⁻¹G_l·Exp(ν), ν ~ N(0, 0.05 m, 0.01 rad). False candidates are random pairs ≥ 20 poses apart and > 10 m apart by ground truth, given the measurement of a randomly chosen true loop (fresh noise), i.e. they look like real loops (perceptual aliasing).
- **D18 (user, "Validation seeds, plus cross-graph"):** per graph and drift level, drift models (V1 sqrt, V2 power, V3 translation and rotation power) are fitted and τ (V0-tuned) and γ (V1, V2) tuned on validation seeds 1–3 (D13 rule: 0.99 × the smallest wrong value); results on test seeds 11–15 (mean ± std). Extra: tune on one graph, test on the other.
- Odometry: random walk on the ground-truth steps with the E3 model (σ_t = k√d, σ_r = (k/100 m)√d), k ∈ {0.01, 0.03, 0.1, 0.3} m/√m. The same noise draws are scaled across levels for a seed, and the same candidates are used at every level for a seed (paired comparison). The snapshot for a candidate is the odometry up to the current pose (as VO mode in M2).
- 100 true + a pool of 900 false per set; main result uses the first 100 false (50 %), outlier sweep 10 / 100 / 300 / 900 (9–90 %). V0 is reported both as published (τ = 0.5) and tuned (V0-tuned), so the adaptive variants are compared with an equally tuned fixed threshold. τ_floor 0.5, p = 0.99 (D13).
- Code: `src/synthetic/posegraph.py` (5 tests in `tests/test_posegraph.py`), `scripts/m7_e6.py` (generate / score / evaluate), `configs/m7/e6.yaml`, `scripts/m7_plot_e6.py`. New C++ tool `Examples/Tools/loopverify_batch.cc` (in the ORB-SLAM2 patch): ROVER score of many candidates on prefixes of one trajectory, same `roverScore` as inside ORB-SLAM2.
- Scoring: 64,000 candidates (2 graphs × 4 levels × 8 seeds × 1,000) on the remote workstation, 26 parallel jobs, native g++ 11.4 build as E5 (DEV19), 23:22–00:26.
- **Check:** `scripts/m7_batch_check.py` compares 32 candidates (both graphs, all levels, small snapshots) with the Python ROVER: convergence agrees 32/32, |Δscore| ≤ 7.4e-10 (median 3.6e-13). `results/m7/e6/batch_check.csv`.
- **Iteration cap ("non-convergence"):** 7,773 of 64,000 PGOs hit the 100-iteration limit (they did not fail to converge in principle; see M8.2 for a re-run with 1,000 iterations), 7,768 of them false loops (Manhattan 1,277–2,323 per level of 7,200; Sphere 51–59), 5 true (Manhattan k ≥ 0.1). As in M2, a non-converged candidate is rejected (ROVER score +inf).

### M7.3 E6 results

`results/m7/e6/e6_summary.csv` (mean, std over 5 test seeds), `e6_per_seed.csv`, `e6_tuning.csv`, figure `fig_e6.png`. Main setting: 100 true + 100 false, tuned on the same graph.

| graph, k | V0 (τ 0.5): MR / recall@op / FP | V0-tuned: recall / FP | V2: MR / recall / FP | V3: recall / FP | V2+V3: recall / FP |
|---|---|---|---|---|---|
| Sphere 0.01–0.03 | 100 / 100 % / 0 | 100 % / 0.4–0.6 | 100 / 100 % / 0 | 2–34 % / 0 | 2–34 % / 0 |
| Sphere 0.1 | 100 / 79 % / 0 | 100 % / 0.8 | 100 / 100 % / 0 | 89 % / 0 | 89 % / 0 |
| Sphere 0.3 | 95.4 / 19 % / 0 | 88 % / 0.2 | 85.2 / 86 % / 0.4 | 97 % / 0.8 | 84 % / 0.2 |
| Manhattan 0.01 | 100 / 100 % / 0 | 100 % / 0 | 100 / 100 % / 0 | 12 % / 0 | 12 % / 0 |
| Manhattan 0.03 | 98.2 / 79 % / 0 | 83 % / 0 | 100 / 94 % / 0 | 46 % / 0 | 42 % / 0 |
| Manhattan 0.1 | 74.8 / 53 % / 0 | 60 % / 0.2 | 90.0 / 75 % / 0.4 | 88 % / 0.4 | 65 % / 0.2 |
| Manhattan 0.3 | 50.2 / 31 % / 0 | 40 % / 0.2 | 48.6 / 40 % / 0.2 | 98 % / 8.8 | 39 % / 0 |

(V1 is within 0.5 points of V2 everywhere: the fitted drift exponent is 0.49–0.52 on these random-walk odometries, so sqrt and power models coincide.)

Findings, as they are:
- **Where drift is moderate, the adaptive threshold helps, and not only against ROVER's untuned τ.** Manhattan k = 0.03 and 0.1: V2 recall 94 % and 75 % against 83 % and 60 % for the equally tuned V0, MR 100 / 90 against 98 / 75; Sphere k = 0.1: V2 100 % recall with 0 FP, V0-tuned 100 % with 0.8 FP. This is the H1 effect under controlled conditions, which the real data could not show (no hard negatives on Warehouse).
- **It does not hold at the largest drift.** Sphere k = 0.3: V0-tuned ranks better than V2 (MR 95.4 vs 85.2) and matches its operating point; Manhattan k = 0.3: equal (recall 40 %, MR ~49). At low drift every variant except V3 is perfect.
- **Tuned operating points keep a small false-positive rate on test seeds** (mean 0.2–0.8 FP per 100 false for the tuned variants), because the validation minimum does not bound unseen seeds. Outlier sweep: at 900 false (90 %), V0-tuned has 6.2 FP and V2 3.2 FP (Sphere k = 0.1); 0.4 and 0.8 (Manhattan k = 0.1). AP falls with the outlier ratio for V0 faster than for V2 on Manhattan (k = 0.1: 94.6 vs 98.8 at 90 %).
- **Cross-graph transfer (tune on the other graph):** V1/V2 transfer with fewer false positives than V0-tuned on Manhattan (0.2–0.4 vs 0.8–1.8 FP per 100, k ≤ 0.1) and lose recall like V0-tuned on Sphere at k = 0.3 (44 % vs 35 %). Transfer works here because both graphs have the same odometry noise model; E2's failure (Warehouse → Escalator) involved a different kind of drift.
- **V3 is badly calibrated in both directions.** At low drift its covariance (from the drift model only) is smaller than the loop measurement noise, so it rejects true loops (2–46 % recall); at k = 0.3 on Manhattan it accepts 8.8 false per 100. Its Σ has no term for the loop measurement itself. E7 varies p; adding a measurement-noise term would be a model change, not in the spec.
- V2+V3 inherits V3's low recall at low drift.

### M7.4 E7 ablations

`scripts/m7_e7.py configs/m7/e7.yaml` → `results/m7/e7/` (`e7_real.csv`, `e7_synthetic.csv`, `e7_synthetic_per_seed.csv`), figure `scripts/m7_plot_e7.py` → `fig_e7.png`. No new scoring: saved ROVER scores of E2 (real) and E6 (synthetic). Every setting is tuned with the D13 rule on the validation data of its experiment (Warehouse for real, validation seeds for synthetic); p is set, not tuned. Check: the real-data setting "power, floor 0.5" reproduces E2's V2 exactly (γ 38.52, 980 TP / 108 FP).

**Real (Escalator, tuned on Warehouse):** every setting accepts 980 true and 108 of 109 false at its tuned operating point; no ablation fixes the transfer failure (M5.3). Ranking: MR 98.5 (sqrt, floor) / 98.9 (power, floor) / 99.1 (linear, floor) / 99.5 (linear, no floor); removing the floor raises MR by 0.3–0.4 for each model. V3 and V2+V3: identical at every p from 0.9 to 0.9999 (0 accepted): the Mahalanobis values are far above every limit, as in M5.

**Synthetic (E6 sets, 5 test seeds):**
- **Floor.** Removing τ_floor costs ranking at the largest drift (MR, power model: Sphere k = 0.3 85.2 → 73.2, Manhattan k = 0.3 48.6 → 39.4) but raises recall at the tuned operating point on Manhattan at k = 0.03 and 0.1 (94 → 100 %, 75 → 94 %), with false positives 0.0 → 0.2 and 0.4 → 0.4 per 100 (also 0.0 → 0.2 at k = 0.01; corrected in M8.1, previously "0.2 → 0.2" at k = 0.03). So the floor mainly protects short-path candidates; whether it helps depends on the drift level.
- **Drift growth.** On these random-walk odometries (true exponent 0.5; fitted 0.49–0.52) sqrt and power are equivalent and linear is worse, much worse without a floor (Sphere k = 0.1 MR 100 vs 98.8 with floor vs 61.0 without; Sphere k = 0.3: 85–87 vs 52 vs 12). On the real data, whose fitted exponent is 0.76 (M4), linear ranks slightly best. The growth model matters on the synthetic data, where the true exponent is known. On the real data the best-fitting model on Warehouse (power, log-RMSE 0.17 vs 0.48 linear, M4) is not the best-ranking one on Escalator (linear, MR 99.08 vs 98.88): the differences there are small and come from one transferred sequence (corrected in M8.1).
- **Confidence p (V3).** No single p works across drift levels: recall rises with p everywhere, but at low drift stays low even at p = 0.9999 (Sphere k = 0.01: 6 %; Manhattan k = 0.01: 21 %), while at high drift false positives grow (Manhattan k = 0.3: 3.8 → 13.8 per 100 from p = 0.9 to 0.9999). This supports M7.3's reading that V3's covariance is miscalibrated (no loop-measurement term), not that p is badly chosen. V2+V3 gets closer to V2 as p grows.


## M8: report-ready outputs (2026-12-21)

### M8.1 Independent review and corrections

A separate agent reviewed the code, LOG.md and the draft README/RESULTS against the specification (read-only; it ran the tests, brute-forced the metrics and spot-checked LOG numbers against `results/`). It found no error that changes a reported number. Acted on:
- **Code:** Python `mahalanobis` raised `LinAlgError` at path length 0 (σ = 0, singular covariance); it now returns +inf (V3 rejects), as the C++ verifier does. New test `test_mahalanobis_zero_path_length_rejects` (spec §8 edge case); 58 tests pass. E6 and E7 evaluations were re-run with the change: every output CSV is byte-identical (no candidate in the data has L = 0).
- **Corrections in place** (marked "corrected in M8.1"): M6.4 counts (V2+V3 128 calls, 126 with ground truth; 301 of 303 decisions with ground truth, not 304); M6.5 H3 wording (the paired difference excludes the path-length cost, which V0 also computes; bounded by V3's 4 µs); M7.2 "non-convergence" is the 100-iteration cap; M7.4 floor false positives at Manhattan k = 0.03 (0.0 → 0.2, not 0.2 → 0.2); M7.4 growth-model claim (on real data the best-fitting model is not the best-ranking one).
- **Claims narrowed in RESULTS.md:** H1 on real data depends on the label tolerance (DEV20); H2 is not supported (E3 gap 18.7 / 16.1 / 11.2 / 48.6 points, shrinking for three of four levels, one seed; E6 gap V2 − V0-tuned in MR: Sphere 0 / 0 / 0 / −10.2, Manhattan 0 / +1.8 / +15.2 / −1.6); cross-graph transfer gave fewer false positives only for k ≤ 0.1 (at Manhattan k = 0.3 tuned on Sphere: V2 1.4 vs V0-tuned 0.8 FP); at Manhattan k = 0.1 V2's higher recall comes with 0.4 vs 0.2 FP per 100; at 900 false on Sphere k = 0.3, V0-tuned is better (FP 3.2 vs 5.4, AP 98.9 vs 97.2).
- **Wording:** the noise level k is a per-axis standard deviation, so the translation drift norm grows as about k·√(3L) (fitted d0 = 0.0177 at k = 0.01 on Sphere ≈ 0.01·√3). Manhattan is planar ground truth, but the odometry noise is full 6-DoF (z, roll, pitch included). E1's "ROVER separates revisits well" holds for AP; at 1 m / 15° the inlier count has higher MR than ROVER (15.0 vs 0.0).
- **Deviations added:** DEV20–DEV25. **Repository:** README and RESULTS committed, temporary run logs removed from the root, `scripts/fetch_posegraphs.sh` added.

### M8.2 E6 iteration cap re-check (review finding)

`scripts/m7_e6_itercheck.py` re-scored, on the remote machine with `LOOPVERIFY_MAX_ITER=1000`, every E6 candidate whose PGO had hit the 100-iteration cap (7,773 over all seeds; 02:12–03:30), then re-evaluated the test seeds with the E6 thresholds and drift models unchanged (tuning still with the cap at 100; not re-tuned).
- Test seeds: 4,775 capped candidates, 4,475 converge within 1,000 iterations (300 still capped: 299 false, 1 true). Converged scores: false loops min 0.50, median 12.45; true loops (4) min 1.96, median 7.60.
- **Main setting (100 true + 100 false): 0 decisions change** for V0, V0-tuned, V1, V2 and V2+V3 (V3 has no PGO). Every E6 number in M7.3 stands.
- **Outlier sweep, 900 false: 6 decisions change**, all the same false loop (Manhattan seed 11), now accepted by V0-tuned, V1 and V2 alike at k = 0.01 and 0.03. That adds 0.2 FP (one per five seeds) to each of the three variants at those two settings, so no comparison between variants changes; the absolute 900-false FP figures at Manhattan k ≤ 0.03 are 0.2 too low.
- Outputs: `results/m7/e6/itercheck/{itercheck_100.csv, itercheck_900.csv, summary_100.yaml, summary_900.yaml}`.

### M8.3 Raw data removed (2026-12-21, user decision)

After checking that the extractions are complete (Warehouse 19,283 stereo pairs and 77,136 GT poses; Escalator 14,277 pairs and 7,137 GT poses), the raw bags were deleted: `data/cse/raw/static_warehouse_robot1.bag` (79.8 GB) and `data/fusionportable/raw/20220216_escalator_day/20220216_escalator_day.bag` (121.8 GB). The downloaded 7z archive (37.3 GB) went to the Recycle Bin. Re-running extraction needs a fresh download (sources and sizes in M1).


## M8 fixes (2026-12-21, user request: "do these", fixes 1–5 of the M8 follow-up list)

### M8.4 Correction: Warehouse is simulated

The CSE dataset README says it "use[s] the NVIDIA Isaac Sim to build data" (github.com/vision3d-lab/CSE_Dataset, README lines 19 and 139; found by the research agent, checked here). LOG M2.7 already called its cameras simulated, but README.md and RESULTS.md called Warehouse "real data". Both now say: Escalator is the only real recording; Warehouse is photorealistic simulation run through the same image pipeline. No number changes; the claims about "real data" now refer to Escalator only.

### M8.5 Fix 1: E4 repeated 5 times per variant (remote machine)

`scripts/m8_e4_repeat.py`, `configs/m8/e4_repeat.yaml`: same image, settings and verifier parameters as E4 (D16, tuned on Warehouse), 5 runs per (sequence, variant), 5 concurrent runs on the remote machine (Xeon W-2275, 31 GB). 40 of 40 runs finished (one launcher bug, the per-run script changed to the wrong directory, made all jobs fail instantly before ORB-SLAM2 started; fixed in `44e7bad` and relaunched). ATE on the 8,104 frames all 30 Escalator runs tracked (`results/m8/e4_repeat/e4r_summary.csv`):

| Escalator | ATE common, mean ± std (m) | range | loops applied per run |
|---|---|---|---|
| none | 4.306 ± 0.106 | 4.16–4.41 | 4, 5, 5, 6, 4 |
| V0 | 4.039 ± 0.154 | 3.93–4.30 | 2, 3, 4, 2, 3 |
| V1 | 4.346 ± 0.091 | 4.22–4.44 | 4, 6, 4, 4, 5 |
| V2 | 4.346 ± 0.079 | 4.22–4.42 | 5, 4, 5, 5, 5 |
| V3 | 4.096 ± 0.104 | 3.97–4.20 | 0 |
| V2+V3 | 4.024 ± 0.096 | 3.88–4.13 | 0 |

Warehouse: none 0.124 ± 0.024 m, V2 0.132 ± 0.013 m, 0 loops in every run. Tracked frames 60.5–61.5 % on Escalator for every variant.
- **Finding:** on Escalator the runs that apply loops (none, V1, V2; 15 runs) have higher ATE than the runs that reject them (V0, V3, V2+V3; 15 runs): 4.33 vs 4.05 m, Mann–Whitney p = 1.6e-5. Every loop that reached a verifier in E4 was a true revisit (M6.4), so on this sequence **closing true loops makes the trajectory slightly worse** (consistent with a loop correction spreading the escalator-ride drift over the trajectory; that mechanism is not verified). none vs V0 alone: p = 0.056 (5 vs 5).
- These ATE values are higher than the laptop runs (3.72–4.08 m on 5,402 common frames): different machine, concurrent runs and a larger common frame set; only within-batch comparisons are made.

### M8.6 Fix 2: E3 with 5 noise seeds (forked agent, remote machine)

`scripts/m5_e3_noise.py` gained an optional `seeds:` list (seed index 0 = E3's own seed; committed in `44e7bad` together with the fix-1 launcher change), `configs/m8/e3_seeds.yaml` (base seeds 20261220–20261224), `scripts/m8_plot_e3_seeds.py`. Seed 0 on the remote reproduces the laptop E3 exactly (all 80 rows of `e3_summary.csv`). Escalator, posed, place_revisit, mean ± std over 5 seeds:

| k | MR V0 | MR V1 | MR V2 | MR gap V2 − V0 (per seed) | V2 op. point TP / FP |
|---|---|---|---|---|---|
| 0 | 80.2 | 98.5 | 98.9 | 18.7 | 980 / 108 |
| 0.01 | 83.3 ± 10.9 | 98.6 ± 0.4 | 98.7 ± 0.3 | 15.4 ± 10.7 (16.1, 30.7, 15.9, 13.5, 0.7) | 980 / 108 |
| 0.02 | 69.2 ± 25.5 | 97.4 ± 1.7 | 97.7 ± 1.2 | 28.5 ± 24.3 (11.2, 62.0, 0.4, 41.0, 28.0) | 980 / 108 |
| 0.05 | 39.9 ± 33.3 | 60.2 ± 29.6 | 58.5 ± 30.6 | 18.6 ± 20.2 (48.6, 0.3, 3.9, 10.6, 29.5) | 980 / 108 |

- V2's MR ≥ V0's in all 15 seeded runs, but the gap does not grow with k; the spread between seeds (std 10–24 points, mostly from V0) exceeds the differences between levels. **H2 still not supported**; the operating-point failure (980 / 108) holds at every level and seed.

### M8.7 Fix 4a: injected false loops in the Warehouse validation set (E2b)

`scripts/m8_inject_warehouse.py`, `configs/m8/inject_warehouse.yaml`: E6's rule (D17) on Warehouse, validation only: an attempt drawn uniformly among those with an eligible earlier keyframe (> d_far by GT, ≥ 20 keyframes and ≥ 30 s earlier), then that keyframe uniformly; the measurement is the T_cm of a random real posed Warehouse candidate. 600 per setting, ROVER in Python (max_iter 100, as M2), remote machine. d_far = 10 m (E6's value, main): 255 of 600 converge, converged scores min 3.01, median 10.19; d_far = 5 m (sensitivity only): 309 converge, min 2.32. `scripts/m8_e2b.py` re-tunes with D13 on real + injected negatives (V0-tuned added, as in E6) and tests on Escalator exactly as E2:

| d_far | variant | tuned value (E2) | Escalator place_revisit: AP / MR | op. point TP / FP |
|---|---|---|---|---|
| — | V0 (τ 0.5) | — | 99.93 / 80.20 | 201 / 0 |
| 10 m | V0-tuned | τ = 2.98 | 99.93 / 80.20 | 980 / 107 |
| 10 m | V1 | γ = 35.7 (61.8) | 99.98 / 98.47 | 980 / 108 |
| 10 m | V2 | γ = 16.4 (38.5) | 100.00 / 98.88 | 980 / 107 |
| 5 m | V0-tuned | τ = 2.30 | 99.93 / 80.20 | 975 / 53 |
| 5 m | V2 | γ = 16.4 | 100.00 / 98.88 | 980 / 107 |

- The hardest validation negative is now an injected one for every variant, and γ halves, but **the transfer still fails**: the tuned V1/V2 thresholds still accept 107–108 of 109 Escalator false loops, and so does an equally tuned fixed threshold. The Escalator false loops score below anything the Warehouse validation set produces once normalised by the Warehouse drift model, which is ~10× smaller than Escalator's drift (M4.2). So the failure is a drift-domain shift between the validation and test sequences, not only a lack of hard negatives. Not retuned on Escalator.

### M8.8 Fix 5 (synthetic part): V3 with a loop-measurement noise term

`scripts/m8_v3_meas.py`: Σ = Σ_drift(L) + Σ_meas, Σ_meas = per-axis mean squared error of the validation seeds' true-loop measurements against GT (recovers the generator's 0.05 m / 0.01 rad: 0.0505 m, 0.0097 rad). E6 main setting, same-graph tuning, mean over 5 test seeds (`results/m8/v3_meas/v3m_summary.csv`):
- **Low drift fixed:** recall at p = 0.99 rises from 2 % / 34 % (Sphere k = 0.01 / 0.03) and 12 % / 46 % (Manhattan) to 97–98 %, still 0 FP.
- **Moderate drift:** Manhattan k = 0.1, V3m recall 98.2 % at 0.4 FP (V2 75.2 % at 0.4, V0-tuned 59.6 % at 0.2); Sphere k = 0.1, 97.4 % at 0 FP.
- **High drift not fixed:** Manhattan k = 0.3, V3m 8.8 FP per 100 (unchanged; tuned limit: 1.2 FP at 35 % recall); Sphere k = 0.3, 0.8 FP.
- The real-data part (Σ_meas on a real validation sequence, then Escalator) waits for the validation sequence (fix 4b).

### M8.9 Fix 4b: candidate validation sequences (ground truth checked, not downloaded)

FusionPortable v1 ground-truth trajectories downloaded from the dataset's Drive folder (`groundtruth/traj/`, 0.3–0.8 MB each, TUM, 6-DoF, 10 Hz); the escalator file is identical to ours (7,137 poses, max difference 0). Same-direction revisits (≤ 2 m, ≤ 30°, ≥ 30 s apart, 1 Hz samples):

| sequence | duration / length | revisiting samples | path gap median | bag (7z) |
|---|---|---|---|---|
| 20220216_escalator_day (test) | 713 s / 636 m | 50 % | 322 m | 37.3 GB |
| 20220216_corridor_day | 572 s / 659 m | 49 % | 251 m | 32.2 GB |
| 20220225_building_day | 599 s / 677 m | 42 % | 384 m | 36.6 GB |
| 20220424_lab_one_loop / lab_two_loops | 247 s / 207 m; 563 s / 465 m | 33 % / 60 % | 182 / 231 m | not in the handheld or quadruped folders |

- Whether corridor_day shares a building with the test is not settled: if all GT files share one map frame, 13 % of corridor_day lies within 5 m of the escalator path (building_day 3 %), but per-sequence map frames cannot be excluded from the files.
- FusionPortableV2 `handheld_underground00` (research agent's first choice) has position-only GT per the V2 paper; not checked further.
- Awaiting the user's choice and download.

### M8.10 building_day: data, run, GT frame and a scale problem (2026-12-21)

- **Data.** `20220225_building_day.bag.7z` copied by the user through their own Drive (36,634,060,995 bytes, both 7z header CRCs OK, no blank regions); unpacked with p7zip 16.02, "Everything is Ok", 107,333,534,512 bytes. Same stereo topics as Escalator, 11,989 / 11,988 messages, 599.6 s; 11,988 pairs extracted (pair tolerance 25 ms as Escalator), 2.7 GB. GT = the separate file `groundtruth/traj/20220225_building_day.txt` (sha256 in the dataset config), copied as for Escalator (whose copy is byte-identical to its source).
- **Run.** ORB-SLAM2 VO with the candidate dump, image `loopverify/orbslam2:m6` (m2 dump + verifier code; no verifier configured), on the remote machine: 16 min, all 11,988 frames tracked, 23 candidates past ORB-SLAM2's own check, 5,960 retrieval candidates.
- **Scale problem.** ATE 9.9 m (SE(3)), 6.5 m (Sim(3)). Over 1-s windows of level walking, ORB-SLAM2 displacement / GT displacement = **1.147** (IQR 1.121–1.174, 492 s); the same check on Escalator gives 1.022 (IQR 0.989–1.053, 187 s). Same camera, calibration file (20220209_calib; next published calibration is 20220424), ORB-SLAM2 settings and image size (1024×768). Whether the rig changed between 16 and 25 Feb or the GT of this sequence is scaled is **not determinable** from the data. User decision **D18**: remove one global scale factor (1.147) and use the sequence (DEV27).
- **GT frame (resolves the open item of M1.9).** Relative rotations over 2 s, 1,915 pairs: with the camera orientation = transpose of frame_cam00's `quaternion_sensor_bodyimu`, median error **0.68°** (p90 2.0°); identity 8.23°, the quaternion as given 8.30°. So FusionPortable v1 GT is in the body-IMU frame. The ~0.1 m lever arm is not detectable (all five sign conventions within 0.6 cm at 8 cm noise) and is left out. With the scale removed, the 2-s relative translation error drops from 37 to 8 cm. Config key `gt_to_camera: fp_bodyimu_rot`; `est_scale` divides measured translations before the GT comparison only (ROVER scores unaffected). Calibration files (ouster00.yaml, body_imu.yaml) fetched from FusionPortable's Drive `calibration_files/20220209_calib/calib/` into `data/fusionportable/calibration/20220209_calib/` (not committed: data/).

### M8.11 Fixes 3, 4b and 5 (real) on building_day / E2c (2026-12-21)

`scripts/m8_e2c.py`, `configs/m8/e2c.yaml`, drift fit `configs/m8/drift_building.yaml` (`scripts/m4_fit_drift.py` gained `est_scale` and the FusionPortable frame). Everything below is chosen on building_day; Escalator is used once, for the test.

- **Fix 3, label tolerance (D19).** Agreed rule: F1 between the place label and constraint correctness (≤ 0.5 m, ≤ 5°), over E2's grid, revisit-gap posed candidates (1,673; 1,530 = 91 % correct). F1 picked the grid edge 5 m / 45° (0.955), labelling 139 of 143 wrong constraints as loops: F1 degenerates when positives dominate. User decision D19: use MCC instead (change of rule after seeing its output, validation only). MCC: **2 m / 45° (0.308)**, 2 m / 30° 0.301, 1 m / 30° 0.264, 5 m / 45° 0.103 (`results/m8/e2c/tolerance_selection.csv`). The 2 m / 30° used since M1 was near-optimal; the label is weak at any tolerance (78 wrong constraints within 2 m / 30°, median 8 PnP inliers).
- **Drift on building_day (scale removed).** Power fit σ_t = 1.22 L^0.30 m (Warehouse: 0.0062 L^0.76), rotation 1.72 L^0.15 deg. The large floor is real, not a matching error: consecutive keyframes agree to 6 cm median, but one 12-s stretch (421–433 s) has the camera standing still for ORB-SLAM2 while GT moves 1.85 m (≈ 1 m up; stairs or lift): the same kind of stall as the Escalator rides. So building_day's drift resembles the test sequence's far more than Warehouse's did.
- **Fix 5, Σ_meas.** From the 1,467 validation true loops (2 m / 45°): per-axis σ 0.060 m, 0.0088 rad (robust: median of the error norm / 1.538).
- **Fix 4b, re-tuning: collapses.** First run (`results/m8/e2c_place_negatives/`): tuning negatives = revisit-gap candidates labelled false. **My error: E2 and E2b tune on wrong constraints, not on place-label negatives.** 141 of those 206 negatives are correct constraints just past 2 m (2.0–4.7 m apart, errors 0.06–0.38 m), 27 of them scoring below τ_floor = 0.5, so D13 gave γ = 0. Re-run with E2's definition (`results/m8/e2c/`, the protocol result): 154 wrong constraints, **13 score below 0.5**, so D13 again gives **γ = 0 for V1 and V2** and τ = 0.0013 for V0-tuned. 9 of the 13 are same-pass candidates at 415–416 s (just before the stall) where the image, the PnP measurement and the odometry all show no motion while GT moves 3–6 m: the loop agrees with equally wrong odometry, so ROVER scores it ≈ 0. **No odometry-consistency verifier can reject such a candidate, and D13 (accept no wrong validation candidate) then forbids any loosening.**
- **Escalator test (once), 2 m / 45°, revisit gap; TP / 980, FP / 109:**

| variant | tuned on building_day | AP | MR | op. TP | op. FP |
|---|---|---|---|---|---|
| V0 (τ 0.5) | — | 99.93 | 80.20 | 201 | 0 |
| V0-tuned | τ 0.0013 | 99.93 | 80.20 | 0 | 0 |
| V1 | γ 0 | 99.98 | 98.47 | 201 | 0 |
| V2 | γ 0 | 99.96 | 97.86 | 201 | 0 |
| V3 (drift only, p 0.99) | — | 86.92 | 20.71 | 176 | 0 |
| V3m (drift + Σ_meas, p 0.99) | — | 86.92 | 20.82 | 177 | 0 |
| V3m-tuned | limit 0.71 | 86.92 | 20.82 | 0 | 0 |
| V2+V3m | — | – | – | 177 | 0 |

- **Reading.** (1) Ranking: with the building_day drift model V1/V2 still rank Escalator loops far better than ROVER (MR 98.5 / 97.9 vs 80.2), as with the Warehouse model. (2) Operating point: the transfer failure of E2/E2b (108 of 109 false loops accepted) is gone, but only because the threshold collapses to ROVER's: 201 / 0, identical to V0. The adaptive gate gains nothing at a D13 operating point on this real validation data. (3) V3 with a building_day drift model is no longer all-rejecting on Escalator (176–177 true, 0 false) but keeps only 18 % of true loops, against 95 % on the validation sequence; the measurement term barely matters on Escalator, where drift dominates.
