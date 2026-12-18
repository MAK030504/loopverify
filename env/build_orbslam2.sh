#!/usr/bin/env bash
# Builds ORB-SLAM2 in the given source tree. Every source change is listed
# here and in LOG.md (deviations), so the build is reproducible.
set -euo pipefail
SRC="$1"
JOBS="${JOBS:-4}"
cd "$SRC"

# Patch 1: usleep() is used without <unistd.h>; GCC >= 7 no longer pulls it
# in transitively. Add the include to every file that calls usleep.
for f in $(grep -l "usleep" src/*.cc Examples/*/*.cc); do
    grep -q "#include <unistd.h>" "$f" || sed -i '1i #include <unistd.h>' "$f"
done

# Third-party libraries shipped with ORB-SLAM2 (upstream build.sh steps).
for lib in DBoW2 g2o; do
    (cd "Thirdparty/$lib" && mkdir -p build && cd build \
        && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j"$JOBS")
done

(cd Vocabulary && tar -xf ORBvoc.txt.tar.gz)

mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$JOBS"
