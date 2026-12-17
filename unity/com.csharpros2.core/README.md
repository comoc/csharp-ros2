# CSharpROS2 for Unity

ROS 2 topics, services, actions and parameters over Zenoh (rmw_zenoh) or DDS (rmw_cyclonedds_cpp / rmw_fastrtps_cpp), without a ROS 2 install on the Unity side.

## Install

1. Build the plugins once: `scripts/build-unity-package.ps1` (needs the native libraries under `native/`, see `docs/PORTING.md`).
2. Unity Package Manager → *Add package from disk…* → `unity/com.csharpros2.core/package.json`.

Supported now: Windows x64 (Editor, Mono and IL2CPP players), Unity 2021.3 or newer.
Verified on 2022.3 (Editor, Mono player) and 6000.3 (Editor, IL2CPP player with managed stripping High).
Other platforms need their native libraries added under `Plugins/`.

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
