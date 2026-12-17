# CSharpROS2 for Unity

ROS 2 topics, services, actions and parameters over Zenoh (rmw_zenoh) or DDS (rmw_cyclonedds_cpp / rmw_fastrtps_cpp), without a ROS 2 install on the Unity side.

## Install

1. Build the plugins once: `scripts/build-unity-package.ps1` (needs the native libraries under `native/`, see `docs/PORTING.md`).
2. Unity Package Manager → *Add package from disk…* → `unity/com.csharpros2.core/package.json`.

Native plugins, Unity 2021.3 or newer:

| Platform | Transports |
|---|---|
| Windows x64 (Editor, player) | Zenoh, DDS |
| Linux x86_64 (Editor, player) | Zenoh, DDS |
| macOS arm64 + x86_64 (Editor, player) | Zenoh, DDS |
| iOS device arm64 (16.0+, IL2CPP) | Zenoh, DDS |
| Android arm64-v8a, x86_64 (API 28+) | Zenoh |

Verified on Windows: 2022.3 (Editor, Mono player) and 6000.3 (Editor, IL2CPP player with managed
stripping High). The Linux libraries were verified against ROS 2 Humble outside Unity, the macOS
libraries with a DDS publish/subscribe run in CI outside Unity; the iOS and Android libraries are built
but not yet run on a device (iOS: the Xcode project export from Unity 6000.3 succeeds).

iOS links the native code statically: `Plugins/iOS` holds a `CSharpROS2.dll` built to call it
through `"__Internal"`, and the default `CSharpROS2.dll` is excluded from iOS. For DDS multicast the
app needs `NSLocalNetworkUsageDescription` and the `com.apple.developer.networking.multicast`
entitlement.

## Use

Add a `Ros2ContextBehaviour` to a GameObject, choose the transport in the Inspector, then:

```csharp
var node = await ros2.CreateNodeAsync("unity_node");
var pub = await node.CreatePublisherAsync<ExampleInterfaces.Msg.String>("chatter");
await node.CreateSubscriptionAsync<ExampleInterfaces.Msg.String>("chatter",
    handler: msg => label.text = msg.Data,
    callbackContext: System.Threading.SynchronizationContext.Current); // handler on the main thread
```

Without `callbackContext` the handler runs on a transport thread and must not touch Unity objects.

Create contexts with `Ros2ContextBehaviour` or `Ros2Unity.CreateContextAsync`: both shut the native
transport down when play mode ends, scripts reload or the application quits. A context made with
`Ros2Context.CreateAsync` directly must be disposed by you before then, or the Editor can crash.

The *Talker / Listener* sample (Package Manager → Samples) shows a publisher and a subscriber.

## Acknowledgments

CSharpROS2 is a C# port of [swift-ros2](https://github.com/swift-ros2/swift-ros2), and it would not
exist without that project. Its design, wire-format handling, native bridges and tests were the
foundation of this work. Many thanks to the swift-ros2 authors and contributors.
