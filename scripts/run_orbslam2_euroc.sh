#!/usr/bin/env bash
# M0 smoke test: stereo ORB-SLAM2 on one EuRoC sequence, inside the pinned image.
# Usage: [IMAGE=...] [DUMP=1] [VO=1] [VIEWER=0] bash scripts/run_orbslam2_euroc.sh [SEQ] [OUT_DIR]
#   DUMP=1   write loop candidates to OUT_DIR/candidates (needs image loopverify/orbslam2:m2)
#   VO=1     never apply loops (candidates are only dumped)
#   VIEWER=0 disable the Pangolin viewer
#   VOLUME=1 read the sequence from a Docker named volume (copied once from data/),
#            instead of the Windows bind mount (slow file access on Docker Desktop)
# Writes CameraTrajectory.txt (TUM format, seconds) and a log to OUT_DIR.
set -euo pipefail
# Repository root; on Git Bash use the Windows form (D:/...) for docker -v.
REPO="$(cd "$(dirname "$0")/.." && { pwd -W 2>/dev/null || pwd; })"
SEQ="${1:-MH_01_easy}"
# ORB-SLAM2 ships timestamp lists named MH01.txt, V101.txt, ...
TS="$(echo "$SEQ" | sed -E 's/^(MH|V[12])_?0?([0-9])_.*/\1\2/; s/^MH([0-9])$/MH0\1/; s/^V([12])([0-9])$/V\10\2/')"
OUT="${2:-results/m0_smoke/${SEQ}}"
# Guard: a dump or VO run must not overwrite the M0 smoke-test outputs (LOG.md M2.9).
if { [ "${DUMP:-0}" = 1 ] || [ "${VO:-0}" = 1 ]; } && [ -z "${2:-}" ]; then
    echo "DUMP=1 / VO=1 need an explicit OUT_DIR (second argument)" >&2; exit 2
fi
# The m0 tag was replaced by later rebuilds; m2 with no LOOPVERIFY_* variables runs stock code paths.
IMAGE="${IMAGE:-loopverify/orbslam2:m2}"
mkdir -p "$REPO/$OUT"
ENVS=()
if [ "${DUMP:-0}" = 1 ]; then rm -rf "$REPO/$OUT/candidates"; mkdir -p "$REPO/$OUT/candidates"; ENVS+=(-e LOOPVERIFY_DUMP_DIR=/out/candidates); fi
[ "${VO:-0}" = 1 ] && ENVS+=(-e LOOPVERIFY_NO_CORRECTION=1)
[ "${VIEWER:-1}" = 0 ] && ENVS+=(-e LOOPVERIFY_NO_VIEWER=1)
SEQ_MOUNT="$REPO/data/euroc/machine_hall/$SEQ:/seq:ro"
if [ "${VOLUME:-0}" = 1 ]; then
    VOL="loopverify_euroc_$(echo "$SEQ" | tr 'A-Z' 'a-z')"
    if ! docker volume inspect "$VOL" >/dev/null 2>&1; then
        docker volume create "$VOL" >/dev/null
        echo "copying $SEQ into docker volume $VOL ..."
        MSYS_NO_PATHCONV=1 docker run --rm -v "$REPO/data/euroc/machine_hall/$SEQ:/src:ro" -v "$VOL:/dst" \
            "$IMAGE" bash -c "cp -a /src/mav0 /dst/ && touch /dst/.complete"
    fi
    MSYS_NO_PATHCONV=1 docker run --rm -v "$VOL:/v:ro" "$IMAGE" test -f /v/.complete \
        || { echo "volume $VOL incomplete; remove it with: docker volume rm $VOL" >&2; exit 1; }
    SEQ_MOUNT="$VOL:/seq:ro"
fi

# The Pangolin viewer is left on (upstream example behaviour) and rendered
# into a virtual X server, so the example code stays unmodified.
MSYS_NO_PATHCONV=1 docker run --rm "${ENVS[@]}" \
    -v "$SEQ_MOUNT" \
    -v "$REPO/$OUT:/out" \
    -w /out "$IMAGE" \
    bash -c "set -o pipefail; xvfb-run -a -s '-screen 0 1280x1024x24' \
        /opt/ORB_SLAM2/Examples/Stereo/stereo_euroc \
        /opt/ORB_SLAM2/Vocabulary/ORBvoc.txt \
        /opt/ORB_SLAM2/Examples/Stereo/EuRoC.yaml \
        /seq/mav0/cam0/data /seq/mav0/cam1/data \
        /opt/ORB_SLAM2/Examples/Stereo/EuRoC_TimeStamps/${TS}.txt 2>&1 | tee /out/orbslam2.log"
echo "trajectory: $OUT/CameraTrajectory.txt"
