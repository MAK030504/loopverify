# loopverify

Uncertainty-aware loop-closure verification for visual graph SLAM in repetitive environments.
Research project; the specification is `Project_Specification_Uncertainty_Aware_Loop_Closure.pdf` (Draft v1).
Progress, decisions, deviations and [VERIFY] outcomes are in [LOG.md](LOG.md).

Status: M0 done; M1 partly done (datasets blocked by Google Drive quota); M2 in progress.
See [LOG.md](LOG.md) for every decision, deviation and result.

Tests: `python -m pytest` (from the repo root, with the pinned packages in `env/requirements.lock.txt`).

## Reproduce M0

1. Build the ORB-SLAM2 image (Docker Desktop required):
   `docker build -f env/Dockerfile.orbslam2 -t loopverify/orbslam2:m0 env`
2. Fetch the smoke-test sequence (1.57 GB):
   `python scripts/fetch_euroc_seq.py --member MH_01_easy --only MH_01_easy.zip --out data/euroc`
   then unzip `data/euroc/machine_hall/MH_01_easy/MH_01_easy.zip` in place.
3. Run: `bash scripts/run_orbslam2_euroc.sh` (see env/BUILD_NOTES.md).

Third-party code (`third_party/`) is cloned at the commits recorded in LOG.md, not committed.

## Licence

GPL-3.0 (see [LICENSE](LICENSE)), because `env/patches/` modifies ORB-SLAM2, which is GPL-3.0.
Datasets are not included and keep their own licences (see LOG.md).
