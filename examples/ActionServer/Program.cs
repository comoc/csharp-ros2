// Port of swift-ros2 Sources/Examples/ActionServer/main.swift
// Minimal example_interfaces/action/Fibonacci server.
//
// Usage:
//   dotnet run --project examples/ActionServer -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/ActionServer -- dds   [domain_id]
//   dotnet run --project examples/ActionServer -- rcl   [domain_id]
//   dotnet run --project examples/ActionServer -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/ActionServer -- rcl-unicast <peer> [domain_id]

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;
using ExampleInterfaces.Action;

var (transport, _) = ExampleTransport.Parse(args);
var cancel = ExampleTransport.CancelOnCtrlC();

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("fibonacci_action_server");
var srv = await node.CreateActionServerAsync(Fibonacci.Descriptor, "/fibonacci", new FibonacciHandler());
Console.WriteLine($"Action server /fibonacci ready ({srv.Name})");
try
{
    await Task.Delay(-1, cancel);
}
catch (OperationCanceledException)
{
}
await ctx.ShutdownAsync();

internal sealed class FibonacciHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
{
    private int _pendingOrder = 10;

    public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal)
    {
        Console.WriteLine($"Received Fibonacci goal: order={goal.Order}");
        if (goal.Order <= 0) return Task.FromResult(GoalResponse.Reject);
        Interlocked.Exchange(ref _pendingOrder, goal.Order);
        return Task.FromResult(GoalResponse.Accept);
    }

    public override Task<CancelResponse> HandleCancelAsync(
        ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle)
    {
        Console.WriteLine($"Received cancel request for goal={handle.GoalId}");
        return Task.FromResult(CancelResponse.Accept);
    }

    public override async Task<Fibonacci_Result> ExecuteAsync(
        ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken cancellationToken)
    {
        var order = Volatile.Read(ref _pendingOrder);
        var sequence = new List<int> { 0, 1 };
        for (var i = 0; i < Math.Max(0, order - 2); i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (handle.IsCancelRequested) throw new OperationCanceledException();
            sequence.Add(sequence[sequence.Count - 1] + sequence[sequence.Count - 2]);
            await handle.PublishFeedbackAsync(new Fibonacci_Feedback { Sequence = sequence.ToArray() });
            await Task.Delay(200, cancellationToken);
        }
        return new Fibonacci_Result { Sequence = sequence.ToArray() };
    }
}
