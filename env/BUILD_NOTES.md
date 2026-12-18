# ORB-SLAM2 build notes (working combination, 2026-12-18)

| Component | Version |
|---|---|
| Base image | `ubuntu:18.04@sha256:152dc042452c496007f07ca9127571cb9c29697f42acbfad72324b2bb2e43c98` |
| GCC | 7.5.0 (Ubuntu 7.5.0-3ubuntu1~18.04) |
| CMake | 3.10.2 |
| OpenCV | 3.2.0 (apt `libopencv-dev`) |
| Eigen | 3.3.4 (apt `libeigen3-dev`) |
| Pangolin | v0.5 (source, tag) |
| ORB-SLAM2 | `f2e6f51cdc8d067655d90a78c06261378e07e8f3` |
| DBoW2, g2o | copies shipped in ORB-SLAM2 `Thirdparty/` |
| Docker | Desktop engine 29.6.2; VM: 8 CPUs, 5.7 GiB RAM |
| Built image | `loopverify/orbslam2:m0`, manifest list `sha256:374942dd2095beb4faf3fb2fd40b500348b9cc7d300ab4ca9937b4978762b8d1` |

apt packages are taken from the Ubuntu 18.04 archive at build time and are not version-pinned individually; the versions above are the ones installed in the recorded image. To be bit-exact, reuse the saved image (`docker save loopverify/orbslam2:m0`) rather than rebuilding.

## Source patches

1. `#include <unistd.h>` added at the top of every file that calls `usleep` (`src/{LocalMapping,LoopClosing,System,Tracking,Viewer}.cc`, `Examples/*/*.cc`). GCC 7 no longer includes it transitively. No behaviour change.

No other patch was needed. The build produces Eigen `AlignedBit` deprecation warnings from the bundled g2o; they are harmless.

## Known issues

- The first build attempt failed because Docker Desktop quit during `apt-get` ("rpc error: ... EOF"). Its logs show no cause. A restart and an identical rebuild succeeded.
- The Pangolin viewer runs under `xvfb-run` (virtual X server), so the upstream examples are used unmodified.
