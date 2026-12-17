// Port of swift-ros2 Sources/Examples/Listener/main.swift
// Minimal example_interfaces/msg/String subscriber, mirrors demo_nodes_cpp/listener.cpp.
// Prints every message received on /chatter.
//
// Usage:
//   dotnet run --project examples/Listener -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/Listener -- dds   [domain_id]
//   dotnet run --project examples/Listener -- rcl   [domain_id]
//   dotnet run --project examples/Listener -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/Listener -- rcl-unicast <peer> [domain_id]

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using StringMsg = ExampleInterfaces.Msg.String;

var (transport, _) = ExampleTransport.Parse(args);
var cancel = ExampleTransport.CancelOnCtrlC();

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("listener");
var sub = await node.CreateSubscriptionAsync<StringMsg>("chatter");

Console.WriteLine("Listening on /chatter...");
try
{
    await foreach (var msg in sub.Messages.WithCancellation(cancel))
    {
        Console.WriteLine($"I heard: '{msg.Data}'");
    }
}
catch (OperationCanceledException)
{
}

await ctx.ShutdownAsync();
