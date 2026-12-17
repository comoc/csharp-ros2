# CSharpROS2

[![Apple CI](https://img.shields.io/github/actions/workflow/status/comoc/csharp-ros2/native-macos.yml?branch=main&label=Apple)](https://github.com/comoc/csharp-ros2/actions/workflows/native-macos.yml)
[![iOS CI](https://img.shields.io/github/actions/workflow/status/comoc/csharp-ros2/ci-ios.yml?branch=main&label=iOS)](https://github.com/comoc/csharp-ros2/actions/workflows/ci-ios.yml)
[![Linux CI](https://img.shields.io/github/actions/workflow/status/comoc/csharp-ros2/ci-linux.yml?branch=main&label=Linux)](https://github.com/comoc/csharp-ros2/actions/workflows/ci-linux.yml)
[![Windows CI](https://img.shields.io/github/actions/workflow/status/comoc/csharp-ros2/ci-windows.yml?branch=main&label=Windows)](https://github.com/comoc/csharp-ros2/actions/workflows/ci-windows.yml)
[![Android CI](https://img.shields.io/github/actions/workflow/status/comoc/csharp-ros2/ci-android.yml?branch=main&label=Android)](https://github.com/comoc/csharp-ros2/actions/workflows/ci-android.yml)
[![Latest release](https://img.shields.io/github/v/release/comoc/csharp-ros2?label=release&sort=semver&include_prereleases)](https://github.com/comoc/csharp-ros2/releases)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Kilted%20%7C%20Lyrical%20%7C%20Rolling-22314E.svg)](https://docs.ros.org)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![.NET](https://img.shields.io/badge/.NET-Standard%202.1%20%7C%20Unity%202021.3%2B-512BD4.svg?logo=dotnet)](https://learn.microsoft.com/dotnet/standard/net-standard)
[![Platforms](https://img.shields.io/badge/Platforms-Windows%20%7C%20Linux%20%7C%20macOS%20%7C%20iOS%20%7C%20Android-blue.svg)](#build)

A ROS 2 client library for C# (.NET Standard 2.1), usable from Unity and WPF.
It is a port of [swift-ros2](https://github.com/swift-ros2/swift-ros2): it talks to ROS 2 nodes
directly over Zenoh (rmw_zenoh) or DDS (rmw_cyclonedds_cpp / rmw_fastrtps_cpp), with no ROS 2
install on the C# side. An optional RCL backend runs on top of an installed ROS 2.

## Features

- Publishers and subscriptions (stream or latest-only delivery, handlers posted to a
  `SynchronizationContext` such as the Unity main thread or the WPF UI thread)
- Services, actions (goals, feedback, cancel, results) and parameters
- Topic graph queries
- ROS 2 Humble, Jazzy, Kilted, Lyrical and Rolling wire formats (XCDR v1, RIHS01 type hashes)
- Generated message types for `builtin_interfaces`, `rcl_interfaces`, `action_msgs`,
  `unique_identifier_msgs` and `common_interfaces` (std, geometry, sensor, nav, ...)

| Transport | Native library | Needs on the C# side |
|---|---|---|
| Zenoh | `csros2_zenoh` (zenoh-pico) | an `rmw_zenohd` router reachable on the network |
| DDS | `csros2_dds` + `ddsc` (CycloneDDS) | nothing (multicast or unicast discovery) |
| RCL | `csros2_rcl` | a ROS 2 install, see [docs/RCL-WINDOWS.md](docs/RCL-WINDOWS.md) |

## Quick start

```csharp
using CSharpROS2;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using StringMsg = ExampleInterfaces.Msg.String;

var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("talker");

var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
pub.Publish(new StringMsg { Data = "Hello World" });

await node.CreateSubscriptionAsync<StringMsg>("chatter", handler: msg => Console.WriteLine(msg.Data));

await ctx.ShutdownAsync();
```

Use `TransportConfig.DdsMulticast(domainId)` or `TransportConfig.DdsUnicast(peers, domainId)` for DDS.

## Build

Requirements: .NET 8 SDK, CMake, Visual Studio 2022 with the C++ workload and the ClangCL toolset
(Windows x64 is the platform built and tested so far).

```powershell
git clone --recursive <this repository>

# Zenoh bridge -> native/build/Release/csros2_zenoh.dll
cmake -S native -B native/build -G "Visual Studio 17 2022" -A x64
cmake --build native/build --config Release

# CycloneDDS -> native/build-cyclonedds/install/bin/ddsc.dll
cmake -S native/vendor/cyclonedds -B native/build-cyclonedds -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_INSTALL_PREFIX="$PWD/native/build-cyclonedds/install" -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF `
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF -DENABLE_SHM=OFF
cmake --build native/build-cyclonedds --config Release --target install

# DDS bridge (needs clang-cl) -> native/build-dds/Release/csros2_dds.dll
cmake -S native -B native/build-dds -G "Visual Studio 17 2022" -A x64 -T ClangCL `
  -DCSROS2_BUILD_ZENOH=OFF -DCSROS2_BUILD_DDS=ON -DCMAKE_PREFIX_PATH="$PWD/native/build-cyclonedds/install"
cmake --build native/build-dds --config Release

# Managed libraries, examples and tests
dotnet build CSharpROS2.slnx
dotnet test tests/CSharpROS2.Messages.Tests
dotnet test tests/CSharpROS2.Tests
```

The example and test projects copy the native libraries next to their output when they exist.

Other platforms:

| Platform | Script | Output | Transports |
|---|---|---|---|
| Linux x86_64 | `scripts/build-native-linux.sh` (run on Linux, e.g. WSL Ubuntu 22.04) | `native/build-linux-x86_64/out/libcsros2_{zenoh,dds}.so` | Zenoh, DDS (CycloneDDS linked in) |
| Android arm64-v8a, x86_64 (API 28+) | `scripts/build-native-android.ps1` (Android NDK) | `native/build-android-<abi>/out/libcsros2_zenoh.so` | Zenoh (no DDS on Android, as in swift-ros2) |
| macOS arm64 + x86_64 (11.0+) | `scripts/build-native-macos.sh` (on a Mac; CI: `.github/workflows/native-macos.yml`) | `native/build-macos/out/libcsros2_{zenoh,dds}.dylib` | Zenoh, DDS (CycloneDDS linked in) |

| iOS device arm64 (16.0+) | `scripts/build-native-ios.sh` (on a Mac; CI: `.github/workflows/ci-ios.yml`) | `native/build-ios/out/libcsros2_{zenoh,dds}.a` (static) | Zenoh, DDS (CycloneDDS merged in) |

On iOS the native code is linked statically, so the managed side calls it through
`DllImport("__Internal")`: build `src/CSharpROS2` with `-p:CsRos2StaticNative=true` for iOS (the
Unity package ships that variant under `Plugins/iOS`). That variant leaves out the RCL transport, which
iOS does not have. DDS multicast on iOS needs the app's local
network usage description (`NSLocalNetworkUsageDescription`) and the multicast networking
entitlement (`com.apple.developer.networking.multicast`).

CI: Windows and Linux build the native libraries and run the test suites; Apple builds the macOS
libraries and runs a DDS publish/subscribe check; iOS builds the static libraries and links them
into one iOS executable; Android builds and inspects the libraries. Nothing runs on an iOS or Android
device.

## Unity

`unity/com.csharpros2.core` is a Unity package (Unity 2021.3+; Windows x64, Linux x86_64, macOS,
iOS and Android arm64-v8a / x86_64 native plugins). Fill its plugins with `scripts/build-unity-package.ps1`, then add it from disk in the
Package Manager. See [its README](unity/com.csharpros2.core/README.md).

## Examples

| Project | What it does |
|---|---|
| `examples/Talker`, `examples/Listener` | `/chatter` publisher and subscriber (like demo_nodes_cpp) |
| `examples/LatchedTalker` | transient-local publisher |
| `examples/SrvServer`, `examples/SrvClient` | service server and client |
| `examples/ActionServer`, `examples/ActionClient` | action server and client |
| `examples/ParameterDemo` | node parameters |
| `examples/WpfDemo` | WPF window that publishes and shows received messages |

```powershell
dotnet run --project examples/Talker -- zenoh tcp/127.0.0.1:7447
dotnet run --project examples/Listener -- dds 0
```

## Repository layout

| Path | Contents |
|---|---|
| `src/CSharpROS2.Messages` | CDR codec, message protocol, ROS 2 core interfaces |
| `src/CSharpROS2.CommonInterfaces` | generated `common_interfaces` messages |
| `src/CSharpROS2` | transports, native bindings and the public API |
| `tools/CSharpROS2.Gen` | message code generator (`scripts/regenerate.ps1`) |
| `native/` | C bridges from swift-ros2, CMake build, vendored zenoh-pico and CycloneDDS |
| `unity/` | Unity package |
| `docs/` | [porting conventions](docs/PORTING.md), [RCL on Windows](docs/RCL-WINDOWS.md) |

## License

Apache License 2.0, see [LICENSE](LICENSE).

## Acknowledgments

CSharpROS2 is a C# port of [swift-ros2](https://github.com/swift-ros2/swift-ros2), and it would not
exist without that project. Its design, wire-format handling, native bridges and tests were the
foundation of this work. Many thanks to the swift-ros2 authors and contributors.
