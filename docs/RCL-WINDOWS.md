# RCL backend on Windows

The RCL backend (`RclTransportSession` + `CSharpROS2.Native.Rcl.RclClient`) runs on the real
`rcl` / `rmw` stack of an installed ROS 2 distribution, through the C bridge `csros2_rcl.dll`
(`native/bridges/rcl`). It is the Windows counterpart of swift-ros2's Linux "runtime rmw" build.
The rmw is picked per context from the transport type:

| `TransportConfig` | `RMW_IMPLEMENTATION` set by the client |
|---|---|
| `TransportConfig.Rcl(...)` / `RclUnicast(...)` / `DdsMulticast(...)` / `DdsUnicast(...)` | `rmw_cyclonedds_cpp` |
| `TransportConfig.Zenoh(locator, ...)` | `rmw_zenoh_cpp`, connecting to `locator` (a running `rmw_zenohd`) |

The client sets `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` (unicast peers / network interface only)
and `ZENOH_SESSION_CONFIG_URI` + `ZENOH_ROUTER_CHECK_ATTEMPTS=1` (Zenoh only) when the context
opens. It writes them to both the .NET and the UCRT environment (rcutils reads them with
`getenv`), and puts the previous values back when the last context closes. You don't need to set
them yourself.

Tested with ROS 2 Kilted (Windows binary in `C:\pixi_ws\ros2-windows`), Visual Studio 2022 and
ClangCL 19.

## Build `csros2_rcl.dll`

The rcl bridge needs clang-cl: the generated registries use token pasting that MSVC rejects.
Install the "C++ Clang tools for Windows" component of Visual Studio.

```powershell
cd native
cmake -S . -B build-rcl -G "Visual Studio 17 2022" -A x64 -T ClangCL `
      -DCSROS2_BUILD_ZENOH=OFF -DCSROS2_BUILD_RCL=ON `
      -DCSROS2_ROS2_PREFIX=C:/pixi_ws/ros2-windows
cmake --build build-rcl --config Release
# -> native/build-rcl/Release/csros2_rcl.dll
```

- `CSROS2_BUILD_RCL` defaults to `OFF`, so the Zenoh (`native/build`) and DDS
  (`native/build-dds`) builds are unaffected.
- `CSROS2_ROS2_PREFIX` is the ROS 2 install root (the directory that holds `include`, `Lib`,
  `bin` and `local_setup.ps1`).
- The DLL also contains the shared CycloneDDS bridge (`dds_bridge.c`). The route-(b) fallback
  uses it for message types the bundled registry does not know. It links the install's `ddsc`.
- `audio_common_msgs` and `point_cloud_interfaces` are optional: their registry entries are
  compiled in only when the install has the package (CMake prints whether it found them). The
  Windows Kilted binary has neither.

The test project copies `native/build-rcl/Release/csros2_rcl.dll` into its output when the file
exists. An application must ship it next to its own binaries (or anywhere on `PATH`).

## Runtime environment

`csros2_rcl.dll` depends on the ROS 2 DLLs (`rcl.dll`, `rmw_implementation.dll`, typesupport
libraries, `ddsc.dll`, ...) and finds the rmw plugins through the ament index. Before you start the
process, set up the environment from the install:

```powershell
. C:\pixi_ws\ros2-windows\local_setup.ps1
# Third-party runtime DLLs of the binary install (spdlog, tinyxml2, yaml-cpp, ...), if the
# install does not bundle them. In this setup they come from the pixi environment:
$env:PATH = "C:\pixi_ws\.pixi\envs\default\Library\bin;$env:PATH"
```

What has to end up set:

| Variable | Why |
|---|---|
| `PATH` contains `<install>\bin` (and the dependency DLL directory) | lets `csros2_rcl.dll` and its rcl / rmw dependencies load |
| `AMENT_PREFIX_PATH` contains `<install>` | `rmw_implementation` finds `rmw_cyclonedds_cpp` / `rmw_zenoh_cpp` through the ament index |
| `RMW_IMPLEMENTATION` | optional: the client sets it from the transport type and restores it afterwards |
| `ROS_DOMAIN_ID` | not read: the domain comes from `TransportConfig` |

From Unity or WPF, start the editor, player or app from a shell where the setup above has been
done, or set `PATH` and `AMENT_PREFIX_PATH` in the process (for example with
`Environment.SetEnvironmentVariable`) before the first RCL session opens. Windows resolves the
dependent DLLs when `csros2_rcl.dll` first loads.

When `csros2_rcl.dll` or its dependencies cannot be loaded, opening an RCL session throws
`TransportException` with kind `UnsupportedFeature` ("RCL transport not available"). The
environment is not changed.

### rmw_zenoh_cpp

`TransportConfig.Zenoh(locator)` needs a Zenoh router:

```powershell
. C:\pixi_ws\ros2-windows\local_setup.ps1
& C:\pixi_ws\ros2-windows\Lib\rmw_zenoh_cpp\rmw_zenohd.exe     # or: ros2 run rmw_zenoh_cpp rmw_zenohd
```

The client writes a client-mode session config that connects to `locator` and has multicast
scouting disabled. It writes the file to `%TEMP%\swift-ros2-zenoh-<GUID>.json5` and deletes it when
the last context closes. Only message types in the bundled registry work over Zenoh. Any other
type throws `UnsupportedFeature`, because the raw-CDR fallback is CycloneDDS-only.

### `ddsc.dll` next to the application

Windows loads a DLL from the application directory before it searches `PATH`. If the application
directory holds another `ddsc.dll`, both `csros2_rcl.dll` and `rmw_cyclonedds_cpp.dll` use that
copy instead of the install's. One example is the vendored CycloneDDS that the wire DDS backend
uses (`native/build-cyclonedds`), which the test project copies into its output. This works as long as
both are the same CycloneDDS release (0.10.5 for the vendored build and for Kilted). With
different releases, remove the extra copy from the application directory, or build the wire DDS
backend against the install's CycloneDDS.

## Tests

The tests in `tests/CSharpROS2.Tests/Rcl` need the native bridge. With the setup above they run as
part of `dotnet test`. Without it they are reported as skipped:

- `[RclFact]` needs `csros2_rcl.dll` to load (ROS `bin` on `PATH`).
- `[RclLiveFact]` also needs `AMENT_PREFIX_PATH`. These tests open real contexts over
  `rmw_cyclonedds_cpp` (domains 76, 81, 82 and 87) and loop topics, the route-(b) raw-CDR
  fallback, services and actions back in the same process.
- `TestZenohTopicServiceActionLoopback` runs the same loopback over `rmw_zenoh_cpp` when
  `CSROS2_TEST_ZENOH_ROUTER` names a running router (for example `tcp/127.0.0.1:7447`). Without it
  the test returns without checking anything and is reported as passed, not skipped.

```powershell
. C:\pixi_ws\ros2-windows\local_setup.ps1
$env:PATH = "C:\pixi_ws\.pixi\envs\default\Library\bin;$env:PATH"
$env:CSROS2_TEST_ZENOH_ROUTER = "tcp/127.0.0.1:7447"   # optional, with rmw_zenohd running
dotnet test tests/CSharpROS2.Tests --filter "FullyQualifiedName~Rcl"
```

## Differences from swift-ros2

- Only the runtime-rmw configuration is ported. The Apple-only baked `rmw_zenoh` variant
  (`SWIFT_ROS2_RCL_RMW_ZENOH`: the embedded `RmwZenohDefaultConfig`, the synthesized
  `AMENT_PREFIX_PATH`, rejecting `.rcl` configs) is not, so `AMENT_PREFIX_PATH` must come from the
  install.
- The POSIX signal-mask tests (#290) don't apply on Windows and are not ported.
- `native/compat/win32/pthread.h` is a small pthread shim (threads and SRW-lock mutexes) for the
  bridge's wait threads.
