# Fills unity/com.csharpros2.core/Plugins with the managed assemblies (netstandard2.1, Release) and the
# Windows x64 native libraries already built under native/ (see docs/PORTING.md for the native builds).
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
Write-Host "Plugins updated: $plugins"
