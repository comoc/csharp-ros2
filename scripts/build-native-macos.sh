#!/usr/bin/env bash
# Builds universal (arm64 + x86_64) macOS native libraries into native/build-macos/out:
#   libcsros2_zenoh.dylib  (zenoh-pico + zenoh bridge)
#   libcsros2_dds.dylib    (DDS bridge with CycloneDDS linked in statically)
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
work="$root/native/build-macos"
out="$work/out"
archs="arm64;x86_64"
deployment="11.0"
mkdir -p "$out"

cmake -S "$root/native/vendor/cyclonedds" -B "$work/cyclonedds" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES="$archs" -DCMAKE_OSX_DEPLOYMENT_TARGET="$deployment" \
  -DCMAKE_INSTALL_PREFIX="$work/cyclonedds-install" -DBUILD_SHARED_LIBS=OFF \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF -DBUILD_TESTING=OFF \
  -DBUILD_EXAMPLES=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF -DENABLE_SHM=OFF -DENABLE_LTO=OFF
cmake --build "$work/cyclonedds" --target install -j"$(sysctl -n hw.ncpu)"

cmake -S "$root/native" -B "$work/bridges" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES="$archs" -DCMAKE_OSX_DEPLOYMENT_TARGET="$deployment" \
  -DCSROS2_BUILD_ZENOH=ON -DCSROS2_BUILD_DDS=ON -DCMAKE_PREFIX_PATH="$work/cyclonedds-install"
cmake --build "$work/bridges" -j"$(sysctl -n hw.ncpu)"

cp "$work/bridges/libcsros2_zenoh.dylib" "$work/bridges/libcsros2_dds.dylib" "$out/"
strip -x "$out"/*.dylib
codesign --force --sign - "$out"/*.dylib
echo "macOS libraries: $out"
