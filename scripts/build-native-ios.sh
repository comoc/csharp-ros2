#!/usr/bin/env bash
# Builds static iOS device (arm64, iOS 16.0+) native libraries into native/build-ios/out, on a Mac:
#   libcsros2_zenoh.a  (zenoh-pico + zenoh bridge)
#   libcsros2_dds.a    (DDS bridge + CycloneDDS, merged)
# The managed side reaches them through DllImport("__Internal") (CSharpROS2 built with
# CSROS2_STATIC_NATIVE). CMake settings follow swift-ros2's Scripts/build-xcframework.sh.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
work="$root/native/build-ios"
out="$work/out"
sdk="$(xcrun --sdk iphoneos --show-sdk-path)"
deployment="16.0"
jobs="$(sysctl -n hw.ncpu)"
mkdir -p "$out"

# CMAKE_SYSTEM_NAME=Darwin with the iphoneos sysroot, as swift-ros2 builds its iOS slices.
common=(-DCMAKE_SYSTEM_NAME=Darwin -DCMAKE_OSX_SYSROOT="$sdk" -DCMAKE_OSX_ARCHITECTURES=arm64
        -DCMAKE_OSX_DEPLOYMENT_TARGET="$deployment" -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON)

cmake -S "$root/native/vendor/cyclonedds" -B "$work/cyclonedds" "${common[@]}" \
  -DCMAKE_INSTALL_PREFIX="$work/cyclonedds-install" -DBUILD_SHARED_LIBS=OFF \
  -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF \
  -DBUILD_DDSPERF=OFF -DBUILD_IDLC=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF -DENABLE_SHM=OFF \
  -DENABLE_LTO=OFF -DENABLE_QOS_PROVIDER=OFF -DENABLE_LIFESPAN=ON -DENABLE_DEADLINE_MISSED=ON \
  -DENABLE_TYPE_DISCOVERY=OFF -DENABLE_TOPIC_DISCOVERY=OFF -DCMAKE_C_FLAGS="-fno-lto"
cmake --build "$work/cyclonedds" --target install -j"$jobs"

cmake -S "$root/native" -B "$work/bridges" "${common[@]}" -DCSROS2_STATIC=ON \
  -DCSROS2_BUILD_ZENOH=ON -DCSROS2_BUILD_DDS=ON -DCMAKE_PREFIX_PATH="$work/cyclonedds-install"
cmake --build "$work/bridges" -j"$jobs"

cp "$work/bridges/libcsros2_zenoh.a" "$out/"
libtool -static -o "$out/libcsros2_dds.a" "$work/bridges/libcsros2_dds.a" \
  "$(find "$work/cyclonedds-install" -name libddsc.a | head -1)"
echo "iOS libraries: $out"
