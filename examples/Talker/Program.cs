// Port of swift-ros2 Sources/Examples/Talker/main.swift
// Minimal example_interfaces/msg/String publisher, mirrors demo_nodes_cpp/talker.cpp.
// Publishes "Hello World: N" on /chatter at 1 Hz.
//
// Usage:
//   dotnet run --project examples/Talker -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/Talker -- dds   [domain_id]
//   dotnet run --project examples/Talker -- rcl   [domain_id]
//   dotnet run --project examples/Talker -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/Talker -- rcl-unicast <peer> [domain_id]

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using StringMsg = ExampleInterfaces.Msg.String;

var (transport, _) = ExampleTransport.Parse(args);
var cancel = ExampleTransport.CancelOnCtrlC();

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("talker");
var pub = await node.CreatePublisherAsync<StringMsg>("chatter");

var count = 0;
while (!cancel.IsCancellationRequested)
{
    count += 1;
    var msg = new StringMsg { Data = $"Hello World: {count}" };
    pub.Publish(msg);
    Console.WriteLine($"Publishing: '{msg.Data}'");
    try
    {
        await Task.Delay(1000, cancel);
    }
    catch (OperationCanceledException)
    {
        break;
    }
}

await ctx.ShutdownAsync();
