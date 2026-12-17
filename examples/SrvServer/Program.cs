// Port of swift-ros2 Sources/Examples/SrvServer/main.swift
// Minimal example_interfaces/srv/Trigger service server. Replies "ok" to every Trigger request on /trigger.
//
// Usage:
//   dotnet run --project examples/SrvServer -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/SrvServer -- dds   [domain_id]
//   dotnet run --project examples/SrvServer -- rcl   [domain_id]
//   dotnet run --project examples/SrvServer -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/SrvServer -- rcl-unicast <peer> [domain_id]

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using ExampleInterfaces.Srv;

var (transport, _) = ExampleTransport.Parse(args);
var cancel = ExampleTransport.CancelOnCtrlC();

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("srv_server");

var svc = await node.CreateServiceAsync(Trigger.Descriptor, "/trigger", _ =>
{
    Console.WriteLine("Received Trigger request");
    return new Trigger_Response { Success = true, Message = "ok" };
});

Console.WriteLine($"Service /trigger ready ({svc.Name})");

// Keep the process alive until interrupted.
try
{
    await Task.Delay(-1, cancel);
}
catch (OperationCanceledException)
{
}

await ctx.ShutdownAsync();
