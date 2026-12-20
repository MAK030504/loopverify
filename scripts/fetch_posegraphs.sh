#!/bin/bash
# M7: download the pose-graph ground truth used by E6/E7 (SLAM++ data folder, ground-truth subfolder)
# and check it against the sha256 sums recorded in LOG M7.1. Usage: bash scripts/fetch_posegraphs.sh
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=data/posegraphs/raw/gt
BASE="https://sourceforge.net/projects/slam-plus-plus/files/data/ground%20truth"
mkdir -p "$OUT"
for f in Readme.txt sphere2500_groundtruth.txt sphere2500_groundtruth_solution.txt \
         manhattanOlson3500_groundtruth.txt manhattanOlson3500_groundtruth_solution.txt; do
    [ -s "$OUT/$f" ] || curl -sSL --max-time 300 -o "$OUT/$f" "$BASE/$f/download"
done
(cd "$OUT" && sha256sum -c - <<'SUMS'
dc8e3549f49977864e54928d6a49d882120561760b04de88e42d828f79113615  Readme.txt
058854bc5943514dea9b40559df56bfb82e8d78261eb8227a9a725c4a7d0d533  manhattanOlson3500_groundtruth.txt
764673c60d6f92db737b157518858bfbe53546e4850763e7004b7ecd544cb351  manhattanOlson3500_groundtruth_solution.txt
b9cfd29c951586bf9afc09bb8f88bf67b7436e6c988a3e208e126e7d77b4520a  sphere2500_groundtruth.txt
46f75f792e41fa35579a1c63646eb83090038665c39984fcb924cc57e70f6215  sphere2500_groundtruth_solution.txt
SUMS
)
