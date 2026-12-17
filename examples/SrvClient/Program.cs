// Port of swift-ros2 Sources/Examples/SrvClient/main.swift
// Minimal example_interfaces/srv/Trigger service client. Calls /trigger once and prints the response.
//
// Usage:
//   dotnet run --project examples/SrvClient -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/SrvClient -- dds   [domain_id]
//   dotnet run --project examples/SrvClient -- rcl   [domain_id]
//   dotnet run --project examples/SrvClient -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/SrvClient -- rcl-unicast <peer> [domain_id]

using System;
using CSharpROS2;
using CSharpROS2.Messages;
using ExampleInterfaces.Srv;

var (transport, _) = ExampleTransport.Parse(args);

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("srv_client");
var cli = await node.CreateClientAsync(Trigger.Descriptor, "/trigger");

Console.WriteLine("Waiting for /trigger...");
try
{
    await cli.WaitForServiceAsync(TimeSpan.FromSeconds(5));
}
catch (Exception e)
{
    Console.Error.WriteLine($"Service did not appear: {e.Message}");
    await ctx.ShutdownAsync();
    return 1;
}

try
{
    var response = await cli.CallAsync(new Trigger_Request(), TimeSpan.FromSeconds(5));
    Console.WriteLine($"Response: success={response.Success}, message='{response.Message}'");
}
catch (Exception e)
{
    Console.Error.WriteLine($"Service call failed: {e.Message}");
    await ctx.ShutdownAsync();
    return 1;
}

await ctx.ShutdownAsync();
return 0;
