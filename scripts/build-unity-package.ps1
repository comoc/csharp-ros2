# Fills unity/com.csharpros2.core/Plugins with the managed assemblies (netstandard2.1, Release) and the
# native libraries already built under native/ (Windows x64; Linux x86_64, Android, macOS and iOS when built).
param([string]$Configuration = "Release")
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$plugins = Join-Path $root "unity/com.csharpros2.core/Plugins"

$projects = @("CSharpROS2", "CSharpROS2.Messages", "CSharpROS2.CommonInterfaces")
foreach ($p in $projects) {
    dotnet build (Join-Path $root "src/$p/$p.csproj") -c $Configuration --nologo -v q
    if ($LASTEXITCODE -ne 0) { throw "build of $p failed" }
    Copy-Item (Join-Path $root "src/$p/bin/$Configuration/netstandard2.1/$p.dll") $plugins
    Copy-Item (Join-Path $root "src/$p/bin/$Configuration/netstandard2.1/$p.xml") $plugins
}

$natives = @(
    "native/build/Release/csros2_zenoh.dll",
    "native/build-dds/Release/csros2_dds.dll",
    "native/build-cyclonedds/install/bin/ddsc.dll"
)
foreach ($n in $natives) {
    $path = Join-Path $root $n
    if (Test-Path $path) { Copy-Item $path (Join-Path $plugins "x86_64") }
    else { Write-Warning "missing $n (that transport will not load in Unity)" }
}
# iOS: CSharpROS2.dll bound to "__Internal" for the statically linked native code.
$iosOut = Join-Path $root "src/CSharpROS2/bin/$Configuration/ios"
dotnet build (Join-Path $root "src/CSharpROS2/CSharpROS2.csproj") -c $Configuration --nologo -v q `
    -p:CsRos2StaticNative=true "-p:OutDir=$iosOut/" -p:IntermediateOutputPath=obj/$Configuration/ios/
if ($LASTEXITCODE -ne 0) { throw "iOS build of CSharpROS2 failed" }
Copy-Item (Join-Path $iosOut "CSharpROS2.dll") (Join-Path $plugins "iOS")

# Other platforms, when built (scripts/build-native-linux.sh, scripts/build-native-android.ps1).
$others = @(
    @("native/build-linux-x86_64/out/libcsros2_zenoh.so", "Linux/x86_64"),
    @("native/build-linux-x86_64/out/libcsros2_dds.so", "Linux/x86_64"),
    @("native/build-android-arm64-v8a/out/libcsros2_zenoh.so", "Android/arm64-v8a"),
    @("native/build-android-x86_64/out/libcsros2_zenoh.so", "Android/x86_64"),
    @("native/build-macos/out/libcsros2_zenoh.dylib", "macOS"),
    @("native/build-macos/out/libcsros2_dds.dylib", "macOS"),
    @("native/build-ios/out/libcsros2_zenoh.a", "iOS"),
    @("native/build-ios/out/libcsros2_dds.a", "iOS")
)
foreach ($o in $others) {
    $path = Join-Path $root $o[0]
    if (Test-Path $path) { Copy-Item $path (Join-Path $plugins $o[1]) }
    else { Write-Warning "missing $($o[0]) (that platform will lack the library)" }
}
Write-Host "Plugins updated: $plugins"
