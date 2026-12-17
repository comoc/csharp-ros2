# Regenerates every generated C# interface type from the upstream IDL pinned in idl.lock:
#   src/CSharpROS2.Messages/Generated          builtin_interfaces, unique_identifier_msgs, action_msgs,
#                                              rcl_interfaces (as swift-ros2-rosidl Scripts/regenerate.sh)
#   src/CSharpROS2.CommonInterfaces/Generated  common_interfaces + tf2_msgs (as swift-ros2-common-interfaces
#                                              Scripts/regenerate.sh) and example_interfaces (as swift-ros2
#                                              Scripts/regenerate-internal-types.sh)
#   tests/CSharpROS2.TestFixtures/Generated    audio_common_msgs, distro_test_msgs and fixture_msgs test fixtures
#   tests/CSharpROS2.Messages.Tests/OracleSamples/Generated   the CDR oracle sample factories
# Every package is read for Humble, Jazzy, Kilted and Lyrical (Rolling takes the Lyrical shape),
# except the Jazzy-only example_interfaces and fixtures, as in the Swift repositories.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

& (Join-Path $PSScriptRoot 'fetch-idl.ps1')

dotnet build tools/CSharpROS2.Gen -c Release -v quiet --nologo | Out-Host
if ($LASTEXITCODE -ne 0) { throw 'building csharp-ros2-gen failed' }
$gen = Join-Path $root 'tools/CSharpROS2.Gen/bin/Release/net8.0/csharp-ros2-gen.dll'

function Invoke-Gen([string[]] $arguments) {
    & dotnet $gen @arguments
    if ($LASTEXITCODE -ne 0) { throw "csharp-ros2-gen failed ($LASTEXITCODE)" }
}

function Reset-Dir([string] $path) {
    if (Test-Path $path) { Remove-Item -Recurse -Force $path }
    New-Item -ItemType Directory -Force $path | Out-Null
}

$distros = @('humble', 'jazzy', 'kilted', 'lyrical')
$samples = 'tests/CSharpROS2.Messages.Tests/OracleSamples/Generated'
$samplesNs = 'CSharpROS2.Messages.Tests.Oracle'
Reset-Dir $samples

# 1. The runtime interface packages (swift-ros2-rosidl Scripts/generator-args.sh).
$runtime = @()
foreach ($d in $distros) {
    foreach ($pkg in 'builtin_interfaces', 'action_msgs', 'rcl_interfaces') {
        $runtime += '--input', "$pkg=.idl/rcl_interfaces-$d/$pkg@$d"
    }
    $runtime += '--input', "unique_identifier_msgs=.idl/unique_identifier_msgs-$d@$d"
}
Reset-Dir 'src/CSharpROS2.Messages/Generated'
Invoke-Gen ($runtime + @('--emit-type-lists', '--output', 'src/CSharpROS2.Messages/Generated',
    '--emit-oracle-samples', $samples, '--oracle-class', 'RosidlOracleSamples', '--oracle-namespace', $samplesNs))

# 2. common_interfaces and tf2_msgs (swift-ros2-common-interfaces Scripts/generator-args.sh).
$common = @()
$commonPackages = 'std_msgs', 'std_srvs', 'geometry_msgs', 'sensor_msgs', 'nav_msgs', 'diagnostic_msgs',
    'shape_msgs', 'stereo_msgs', 'trajectory_msgs', 'visualization_msgs'
foreach ($d in $distros) {
    foreach ($pkg in $commonPackages) { $common += '--input', "$pkg=.idl/common_interfaces-$d/$pkg@$d" }
    $common += '--input', "tf2_msgs=.idl/geometry2-$d/tf2_msgs@$d"
    $common += '--dependency', "builtin_interfaces=.idl/rcl_interfaces-$d/builtin_interfaces@$d"
    $common += '--dependency', "unique_identifier_msgs=.idl/unique_identifier_msgs-$d@$d"
}
Reset-Dir 'src/CSharpROS2.CommonInterfaces/Generated'
Invoke-Gen ($common + @('--emit-type-lists', '--output', 'src/CSharpROS2.CommonInterfaces/Generated',
    '--emit-oracle-samples', $samples, '--oracle-class', 'CommonInterfacesOracleSamples', '--oracle-namespace', $samplesNs))

# 3. example_interfaces, Jazzy only: the types swift-ros2 Scripts/regenerate-internal-types.sh emits
#    (WString.msg is skipped: wstring is not supported, as in Swift).
$jazzyDeps = @('--dependency', 'builtin_interfaces=.idl/rcl_interfaces-jazzy/builtin_interfaces@jazzy',
    '--dependency', 'unique_identifier_msgs=.idl/unique_identifier_msgs-jazzy@jazzy')
Invoke-Gen (@('--input', 'example_interfaces=.idl/example_interfaces-jazzy@jazzy') + $jazzyDeps +
    @('--types', 'String,AddTwoInts,Trigger,Fibonacci', '--emit-type-lists', '--output', 'src/CSharpROS2.CommonInterfaces/Generated'))

# 4. Test fixtures that no product ships (swift-ros2 SwiftROS2TestFixtures): audio_common_msgs/AudioData
#    and distro_test_msgs, whose Plan gains a field in Lyrical.
$fixtures = 'tests/CSharpROS2.TestFixtures/Generated'
Reset-Dir $fixtures
Invoke-Gen (@('--input', 'audio_common_msgs=.idl/audio_common-jazzy/audio_common_msgs@jazzy',
    '--dependency', 'std_msgs=.idl/common_interfaces-jazzy/std_msgs@jazzy') + $jazzyDeps +
    @('--types', 'AudioData', '--output', $fixtures))
Invoke-Gen (@('--input', 'distro_test_msgs=tests/CSharpROS2.TestFixtures/FixtureIDL/distro_test_msgs-jazzy@jazzy',
    '--input', 'distro_test_msgs=tests/CSharpROS2.TestFixtures/FixtureIDL/distro_test_msgs-lyrical@lyrical') + $jazzyDeps +
    @('--output', $fixtures))

# 5. fixture_msgs: the swift-ros2-rosidl CDR test fixtures (Tests/SwiftROS2CDRTests/Fixtures), whose IDL
#    is MultiDistroFixture.swift's: ModernVarying, Grow, Probe, Merge and Shift differ among distributions.
$fixtureRuns = @()
foreach ($d in $distros) {
    $fixtureRuns += '--input', "fixture_msgs=tests/CSharpROS2.TestFixtures/FixtureIDL/fixture_msgs-$d@$d"
    $fixtureRuns += '--dependency', "std_msgs=.idl/common_interfaces-$d/std_msgs@$d"
    $fixtureRuns += '--dependency', "builtin_interfaces=.idl/rcl_interfaces-$d/builtin_interfaces@$d"
    $fixtureRuns += '--dependency', "unique_identifier_msgs=.idl/unique_identifier_msgs-$d@$d"
}
Invoke-Gen ($fixtureRuns + @('--output', $fixtures))
Write-Host 'regenerated: CSharpROS2.Messages, CSharpROS2.CommonInterfaces, CSharpROS2.TestFixtures, oracle samples'
