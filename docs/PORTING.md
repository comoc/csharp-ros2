# Porting conventions (swift-ros2 → CSharpROS2)

Source of truth for behaviour: `D:\ROS2\swift-ros2` (runtime) and its dependencies
swift-ros2-rosidl / swift-ros2-common-interfaces (cloned for reference). Port behaviour
faithfully; do not invent wire formats. When the Swift code has a golden-byte test, port the
test with the same bytes.

## Target

- `netstandard2.1`, C# 9 (`Directory.Build.props`). No `init` accessors, no records, no static
  abstract interface members, no `System.Threading.Channels` or other NuGet runtime
  dependencies (Unity must consume the DLLs as-is).
- Tests: xUnit on `net8.0`+ under `tests/`.
- Nullable reference types enabled.

## Assemblies

| Assembly | Contents | Swift origin |
|---|---|---|
| `CSharpROS2.Messages` | `CSharpROS2.Cdr` (CdrEncoder/Decoder), `CSharpROS2.Messages` (Ros2Distro, type infos, IRos2Message, descriptions), generated runtime interfaces (`BuiltinInterfaces`, `UniqueIdentifierMsgs`, `ActionMsgs`, `RclInterfaces`) | swift-ros2-rosidl runtime |
| `CSharpROS2` | Wire (`CSharpROS2.Wire`), Transport (`CSharpROS2.Transport`), native clients (`CSharpROS2.Native.*`), public API (`CSharpROS2`) | SwiftROS2Wire, SwiftROS2Transport, SwiftROS2Zenoh, SwiftROS2DDS, SwiftROS2RCL, SwiftROS2 |
| `CSharpROS2.CommonInterfaces` | generated std/geometry/sensor/... messages and helpers | swift-ros2-common-interfaces |
| `CSharpROS2.Gen` (net8.0 exe) | IDL → C# generator | SwiftROS2Gen / swift-ros2-gen |

Swift `package` access → C# `internal` (tests see internals through `InternalsVisibleTo`).
Swift `public` → C# `public`.

## Naming

- Types: `ROS2Context` → `Ros2Context`, `ROS2Node` → `Ros2Node`, `QoSProfile` → `QosProfile`,
  `TransportConfig` → `TransportConfig`. Methods/properties PascalCase. Async methods end in
  `Async` and return `Task`/`Task<T>`/`ValueTask`.
- Swift `throws` → exceptions. Swift error enums → one exception class per enum with a `Kind`
  enum property (e.g. `TransportException` with `TransportErrorKind`), keeping the case names.
- `Data` → `byte[]` (or `ReadOnlyMemory<byte>` on hot paths). `Duration` / seconds → `TimeSpan`.
- `AsyncStream<T>` → `IAsyncEnumerable<T>` backed by the in-house queue, plus a callback.
- Swift `actor` / locks → `lock` / `SemaphoreSlim` (async-safe).
- `Sendable` has no equivalent; document thread-safety instead.

## Generated message shape

```csharp
namespace SensorMsgs.Msg   // <package in PascalCase>.<Msg|Srv|Action>
{
    public sealed partial class Range : IRos2Message, IRos2DescribedMessage, IEquatable<Range>
    {
        public const byte ULTRASOUND = 0;                         // constants keep ROS names
        public static Ros2MessageTypeInfo TypeInfoFor(Ros2Distro distro) => ...;
        public Ros2MessageTypeInfo GetTypeInfo(Ros2Distro distro) => TypeInfoFor(distro);
        public static readonly Ros2MessageDescription TypeDescription = ...;
        public Ros2MessageDescription Description => TypeDescription;

        public StdMsgs.Msg.Header Header { get; set; } = new StdMsgs.Msg.Header();
        public byte RadiationType { get; set; }
        ...
        public void Encode(CdrEncoder encoder) { ... }   // honours encoder.SchemaDistro / IsLegacySchema
        public void Decode(CdrDecoder decoder) { ... }
        public Ros2FieldValue? GetFieldValue(int index) { ... }
        Equals / GetHashCode
    }
}
```

- Property names are the ROS field names in PascalCase. A property whose name would equal its
  enclosing class name, a generated member or a constant gets a `_` suffix (`Range.Range_`); C# keywords are escaped with `@`.
- Primitive mapping: bool→bool, byte→byte, char→sbyte (as Swift Int8), int8→sbyte, uint8→byte, int16→short,
  uint16→ushort, int32→int, uint32→uint, int64→long, uint64→ulong, float32→float,
  float64→double, string→string. Fixed arrays and sequences → `T[]` (never null; default
  `Array.Empty<T>()` or a zero array of length N; nested messages default to new instances).
- Services: `Trigger_Request`, `Trigger_Response` (messages) and
  `public sealed class Trigger : IRos2ServiceType<Trigger_Request, Trigger_Response>` with
  `public static readonly Trigger Descriptor`.
- Actions: `Fibonacci_Goal`, `Fibonacci_Result`, `Fibonacci_Feedback` and
  `public sealed class Fibonacci : IRos2ActionType<...>` with `Descriptor`, plus whatever
  derived types the Swift generator emits (SendGoal/GetResult/FeedbackMessage).

## Native interop

- Native libraries: `csros2_zenoh` (zenoh-pico + `native/bridges/zenoh`), `csros2_dds`,
  `csros2_rcl`, built from `native/CMakeLists.txt`. Windows x64 output:
  `native/build/Release/*.dll`.
- `[DllImport("csros2_zenoh", CallingConvention = CallingConvention.Cdecl)]`, blittable
  signatures only (`IntPtr`, `byte*`, `nuint`/`UIntPtr` for `size_t`, `[MarshalAs(UnmanagedType.U1)] bool`
  or `byte`). Strings: marshal manually to null-terminated UTF-8.
- Callbacks from native code: `static` methods marked `[AOT.MonoPInvokeCallback(typeof(Delegate))]`
  (attribute defined in-assembly as `AOT.MonoPInvokeCallbackAttribute`, which IL2CPP matches by
  name), delegates kept alive in static fields, per-entity context passed as `GCHandle.ToIntPtr`.
  Never let an exception escape a callback into native code.
