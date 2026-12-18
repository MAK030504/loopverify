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
