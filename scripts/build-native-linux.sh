#!/usr/bin/env bash
# Builds the Linux native libraries into native/build-linux-<arch>/out:
#   libcsros2_zenoh.so  (zenoh-pico + zenoh bridge)
#   libcsros2_dds.so    (DDS bridge with CycloneDDS linked in statically, so no libddsc.so is needed)
# Build on the oldest glibc you want to support (the release binaries use Ubuntu 22.04, glibc 2.35).
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
arch="$(uname -m)"
work="$root/native/build-linux-$arch"
out="$work/out"
mkdir -p "$out"

cmake -S "$root/native/vendor/cyclonedds" -B "$work/cyclonedds" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$work/cyclonedds-install" -DBUILD_SHARED_LIBS=OFF \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF -DBUILD_TESTING=OFF \
  -DBUILD_EXAMPLES=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF -DENABLE_SHM=OFF -DENABLE_LTO=OFF
cmake --build "$work/cyclonedds" --target install -j"$(nproc)"

cmake -S "$root/native" -B "$work/bridges" -DCMAKE_BUILD_TYPE=Release \
  -DCSROS2_BUILD_ZENOH=ON -DCSROS2_BUILD_DDS=ON -DCMAKE_PREFIX_PATH="$work/cyclonedds-install" \
  -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--no-undefined"
cmake --build "$work/bridges" -j"$(nproc)"

cp "$work/bridges/libcsros2_zenoh.so" "$work/bridges/libcsros2_dds.so" "$out/"
strip --strip-unneeded "$out"/*.so
echo "Linux $arch libraries: $out"
