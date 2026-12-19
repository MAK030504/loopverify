#!/usr/bin/env bash
# Stereo ORB-SLAM2 on an extracted sequence (layout from src/datasets/rosbag_extract.py:
# SEQ_DIR/cam0/data, SEQ_DIR/cam1/data, SEQ_DIR/times.txt), inside the pinned image.
# Usage: [IMAGE=...] [DUMP=1] [VO=1] [VIEWER=0] [VOLUME=1] [EXT=.jpg] \
#        bash scripts/run_orbslam2_stereo.sh SEQ_DIR SETTINGS_YAML OUT_DIR
#   SEQ_DIR, SETTINGS_YAML and OUT_DIR are paths relative to the repository root.
#   DUMP=1   write loop candidates to OUT_DIR/candidates
#   VO=1     never apply loops (candidates are only dumped)
#   VIEWER=0 disable the Pangolin viewer
#   VOLUME=1 read the sequence from a Docker named volume (copied once from SEQ_DIR)
#   EXT      image file extension (default .png)
#   LOOPVERIFY_VERIFIER=... and its parameters: verifier gating loop correction (M6)
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && { pwd -W 2>/dev/null || pwd; })"
SEQ_DIR="${1:?SEQ_DIR}"; SETTINGS="${2:?SETTINGS_YAML}"; OUT="${3:?OUT_DIR}"
IMAGE="${IMAGE:-loopverify/orbslam2:m2}"
for f in "$SEQ_DIR/cam0/data" "$SEQ_DIR/cam1/data" "$SEQ_DIR/times.txt" "$SETTINGS"; do
    [ -e "$REPO/$f" ] || { echo "missing: $f" >&2; exit 1; }
done
mkdir -p "$REPO/$OUT"
cp "$REPO/$SETTINGS" "$REPO/$OUT/settings.yaml"
ENVS=()
if [ "${DUMP:-0}" = 1 ]; then rm -rf "$REPO/$OUT/candidates"; mkdir -p "$REPO/$OUT/candidates"; ENVS+=(-e LOOPVERIFY_DUMP_DIR=/out/candidates); fi
[ "${VO:-0}" = 1 ] && ENVS+=(-e LOOPVERIFY_NO_CORRECTION=1)
[ "${VIEWER:-1}" = 0 ] && ENVS+=(-e LOOPVERIFY_NO_VIEWER=1)
[ -n "${EXT:-}" ] && ENVS+=(-e LOOPVERIFY_IMG_EXT="$EXT")
# Verifier settings (M6): every LOOPVERIFY_VERIFIER* / _TAU* / _GAMMA / _CHI2 / _MAX_ITER /
# _SCALED_* / _TRANS_* / _ROT_* variable of the caller is passed on; the decision log goes to OUT_DIR.
for v in $(compgen -e | grep -E '^LOOPVERIFY_(VERIFIER|TAU0|TAU_FLOOR|GAMMA|CHI2|MAX_ITER|SCALED_|TRANS_|ROT_)' || true); do
    [ "$v" = LOOPVERIFY_VERIFIER_LOG ] && continue
    ENVS+=(-e "$v=${!v}")
done
[ -n "${LOOPVERIFY_VERIFIER:-}" ] && ENVS+=(-e LOOPVERIFY_VERIFIER_LOG=/out/verifier_log.csv)

SEQ_MOUNT="$REPO/$SEQ_DIR:/seq:ro"
if [ "${VOLUME:-0}" = 1 ]; then
    VOL="loopverify_seq_$(basename "$SEQ_DIR" | tr 'A-Z' 'a-z' | tr -c 'a-z0-9_\n' '_')"
    if ! docker volume inspect "$VOL" >/dev/null 2>&1; then
        docker volume create "$VOL" >/dev/null
        echo "copying $SEQ_DIR into docker volume $VOL ..."
        MSYS_NO_PATHCONV=1 docker run --rm -v "$REPO/$SEQ_DIR:/src:ro" -v "$VOL:/dst" "$IMAGE" \
            bash -c "cp -a /src/cam0 /src/cam1 /src/times.txt /dst/ && touch /dst/.complete"
    fi
    MSYS_NO_PATHCONV=1 docker run --rm -v "$VOL:/v:ro" "$IMAGE" test -f /v/.complete \
        || { echo "volume $VOL incomplete; remove it with: docker volume rm $VOL" >&2; exit 1; }
    SEQ_MOUNT="$VOL:/seq:ro"
fi

MSYS_NO_PATHCONV=1 docker run --rm "${ENVS[@]}" \
    -v "$SEQ_MOUNT" \
    -v "$REPO/$OUT:/out" \
    -w /out "$IMAGE" \
    bash -c "set -o pipefail; xvfb-run -a -s '-screen 0 1280x1024x24' \
        /opt/ORB_SLAM2/Examples/Stereo/stereo_euroc \
        /opt/ORB_SLAM2/Vocabulary/ORBvoc.txt /out/settings.yaml \
        /seq/cam0/data /seq/cam1/data /seq/times.txt 2>&1 | tee /out/orbslam2.log"
echo "trajectory: $OUT/CameraTrajectory.txt"
