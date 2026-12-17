// Port of swift-ros2 Sources/Examples/ActionClient/main.swift
// Minimal example_interfaces/action/Fibonacci client.
//
// Usage:
//   dotnet run --project examples/ActionClient -- zenoh [tcp/<host>:7447] [domain_id] [order]
//   dotnet run --project examples/ActionClient -- dds   [domain_id] [order]
//   dotnet run --project examples/ActionClient -- rcl   [domain_id] [order]
//   dotnet run --project examples/ActionClient -- dds-unicast <peer> [domain_id] [order]
//   dotnet run --project examples/ActionClient -- rcl-unicast <peer> [domain_id] [order]

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using ExampleInterfaces.Action;

var (transport, rest) = ExampleTransport.Parse(args);
var order = rest.Length > 0 && int.TryParse(rest[0], out var o) ? o : 10;

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("fibonacci_action_client");
var cli = await node.CreateActionClientAsync(Fibonacci.Descriptor, "/fibonacci");

Console.WriteLine("Waiting for /fibonacci server...");
try
{
    await cli.WaitForActionServerAsync(TimeSpan.FromSeconds(5));
}
catch (Exception e)
{
    Console.Error.WriteLine($"Server did not appear: {e.Message}");
    await ctx.ShutdownAsync();
    return 1;
}

Console.WriteLine($"Sending goal order={order}");
var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = order });
var feedbackTask = Task.Run(async () =>
{
    await foreach (var fb in handle.Feedback)
    {
        Console.WriteLine($"Feedback: [{string.Join(", ", fb.Sequence)}]");
    }
});
var result = await handle.ResultAsync();
switch (result.Status)
{
    case ActionGoalStatus.Succeeded: Console.WriteLine($"Succeeded: [{string.Join(", ", result.Result.Sequence)}]"); break;
    case ActionGoalStatus.Canceled: Console.WriteLine("Canceled"); break;
    default: Console.WriteLine($"Aborted: {result.AbortReason ?? "nil"}"); break;
}
await ctx.ShutdownAsync();
return 0;
