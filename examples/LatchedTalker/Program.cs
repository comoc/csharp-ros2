// Port of swift-ros2 Sources/Examples/LatchedTalker/main.swift
// Latched example_interfaces/msg/String publisher: shows TRANSIENT_LOCAL on wire Zenoh.
// Publishes "latched-0" … "latched-<depth-1>" on /latched with reliable TRANSIENT_LOCAL keep-last(<depth>)
// QoS, then keeps running for 60 s so a subscriber that joins late (for example `ros2 topic echo
// --qos-durability transient_local /latched example_interfaces/msg/String`) still receives the cached samples.
//
// Usage:
//   dotnet run --project examples/LatchedTalker -- [tcp/<host>:7447] [domain_id] [depth] [distro]
//
// Arguments (all optional):
//   locator    router locator, default tcp/127.0.0.1:7447
//   domain_id  ROS 2 domain ID, default 0
//   depth      history depth, default 1 (values below 1 are raised to 1)
//   distro     wire format of the host: `humble` or `jazzy`, default `jazzy`

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using StringMsg = ExampleInterfaces.Msg.String;

var locator = args.Length > 0 ? args[0] : "tcp/127.0.0.1:7447";
var domain = args.Length > 1 && int.TryParse(args[1], out var d) ? d : 0;
var depth = args.Length > 2 ? Math.Max(1, int.TryParse(args[2], out var n) ? n : 1) : 1;
var distroName = args.Length > 3 ? args[3].ToLowerInvariant() : "jazzy";

Ros2Distro distro;
switch (distroName)
{
    case "humble": distro = Ros2Distro.Humble; break;
    case "jazzy": distro = Ros2Distro.Jazzy; break;
    default:
        Console.Error.WriteLine($"Unknown distro '{distroName}'. Use 'humble' or 'jazzy'.");
        return 2;
}

var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh(locator, domain, wireMode: distro), distro);
var node = await ctx.CreateNodeAsync("latched_talker", "/");
var qos = new QosProfile(QosReliability.Reliable, QosDurability.TransientLocal, QosHistory.KeepLast(depth));
var pub = await node.CreatePublisherAsync<StringMsg>("latched", qos);
for (var i = 0; i < depth; i++)
{
    pub.Publish(new StringMsg { Data = $"latched-{i}" });
}
Console.WriteLine($"published {depth} message(s) on /latched; waiting 60 s for late joiners");
await Task.Delay(TimeSpan.FromSeconds(60));
await ctx.ShutdownAsync();
return 0;
