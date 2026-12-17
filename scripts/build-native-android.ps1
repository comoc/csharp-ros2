# Builds libcsros2_zenoh.so for Android into native/build-android-<abi>/out.
# Android ships the Zenoh transport only, as swift-ros2 does (no DDS on Android). Minimum API 28:
# zenoh-pico's Linux profile needs getrandom. Pages are aligned for 16 KB page-size devices.
param(
    [string]$Ndk = "",
    [string[]]$Abis = @("arm64-v8a", "x86_64"),
    [int]$Api = 28
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
if (-not $Ndk) {
    $Ndk = $env:ANDROID_NDK_HOME
    if (-not $Ndk) {
        $Ndk = Get-ChildItem "$env:LOCALAPPDATA\Android\Sdk\ndk" -Directory | Sort-Object { [version]$_.Name } | Select-Object -Last 1 -ExpandProperty FullName
    }
}
Write-Host "NDK: $Ndk"
$ninja = (Get-Command ninja -ErrorAction SilentlyContinue).Source
if (-not $ninja) {
    $ninja = Get-ChildItem "$env:LOCALAPPDATA\Android\Sdk\cmake\*\bin\ninja.exe" | Select-Object -Last 1 -ExpandProperty FullName
}
if (-not $ninja) { throw "ninja not found (install it or the Android SDK CMake package)" }
foreach ($abi in $Abis) {
    $work = Join-Path $root "native/build-android-$abi"
    cmake -S (Join-Path $root "native") -B $work -G Ninja "-DCMAKE_MAKE_PROGRAM=$ninja" -DCMAKE_BUILD_TYPE=Release `
        "-DCMAKE_TOOLCHAIN_FILE=$Ndk/build/cmake/android.toolchain.cmake" `
        "-DANDROID_ABI=$abi" "-DANDROID_PLATFORM=android-$Api" `
        -DCSROS2_BUILD_ZENOH=ON -DCSROS2_BUILD_DDS=OFF `
        "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,-z,max-page-size=16384 -Wl,--no-undefined -s"
    if ($LASTEXITCODE -ne 0) { throw "configure $abi failed" }
    cmake --build $work
    if ($LASTEXITCODE -ne 0) { throw "build $abi failed" }
    $out = Join-Path $work "out"
    New-Item -ItemType Directory -Force $out | Out-Null
    Copy-Item (Join-Path $work "libcsros2_zenoh.so") $out
    Write-Host "Android $abi library: $out"
}
