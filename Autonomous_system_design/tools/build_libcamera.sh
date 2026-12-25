#!/bin/bash
# Build libcamera 0.8.0 for the ribbon camera into ~/libcamera. The ROS package
# fails its own signature check and then crashes when the camera starts.
# Usage: build_libcamera.sh [folder with the v0.8.0 source]
set -e
export PATH="$HOME/.local/bin:$PATH"
source_dir=${1:-}
if [ -z "$source_dir" ]; then
  source_dir=$(mktemp -d /dev/shm/libcamera.XXXX)
  trap 'rm -rf "$source_dir"' EXIT
  git clone --depth 1 -b v0.8.0 https://git.libcamera.org/libcamera/libcamera.git "$source_dir"
fi
command -v meson ninja >/dev/null && python3 -c 'import ply' ||
  python3 -m pip install --user --break-system-packages meson ninja ply
cd "$source_dir"
rm -rf build
meson setup build --wrap-mode=nodownload --prefix="$HOME/libcamera" --libdir=lib \
  --buildtype=release -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 \
  -Dcam=disabled -Dqcam=disabled -Dv4l2=disabled -Dgstreamer=disabled -Dpycamera=disabled \
  -Dtest=false -Dlc-compliance=disabled -Dtracing=disabled -Ddocumentation=disabled
nice ninja -C build -j3
ninja -C build install
