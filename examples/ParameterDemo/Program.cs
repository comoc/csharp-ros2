// Port of swift-ros2 Sources/Examples/ParameterDemo/main.swift
// Minimal parameter-server demo. Declares three parameters and idles forever, so external tooling
// (`ros2 param list/get/set/describe`, `rqt_param`) can drive the node from a second terminal.
//
// Usage:
//   dotnet run --project examples/ParameterDemo -- zenoh [tcp/<host>:7447] [domain_id]
//   dotnet run --project examples/ParameterDemo -- dds   [domain_id]
//   dotnet run --project examples/ParameterDemo -- rcl   [domain_id]
//   dotnet run --project examples/ParameterDemo -- dds-unicast <peer> [domain_id]
//   dotnet run --project examples/ParameterDemo -- rcl-unicast <peer> [domain_id]

using System;
using System.Threading.Tasks;
using CSharpROS2;
using CSharpROS2.Messages;

var (transport, _) = ExampleTransport.Parse(args);
var cancel = ExampleTransport.CancelOnCtrlC();

var ctx = await Ros2Context.CreateAsync(transport, Ros2Distro.Jazzy);
var node = await ctx.CreateNodeAsync("parameter_demo");

await node.DeclareParameterAsync("rate", 30L, new Ros2ParameterDescriptor(
    name: "rate",
    type: Ros2ParameterType.Integer,
    description: "publish rate in Hz",
    integerRange: new ClosedRange<long>(1, 120)));

await node.DeclareParameterAsync("greeting", "Hello, ROS 2", new Ros2ParameterDescriptor(
    name: "greeting",
    type: Ros2ParameterType.String,
    description: "greeting message"));

await node.DeclareParameterAsync("enabled", true, new Ros2ParameterDescriptor(
    name: "enabled",
    type: Ros2ParameterType.Bool,
    description: "publish on/off toggle"));

await node.SetOnSetParametersCallbackAsync(proposed =>
{
    // Reject `rate` outside 1..120 even if the descriptor is bypassed.
    foreach (var p in proposed)
    {
        if (p.Name == "rate" && p.Value.Type == Ros2ParameterType.Integer
            && (p.Value.IntegerValue < 1 || p.Value.IntegerValue > 120))
        {
            return Ros2SetParametersResult.Failure("rate must be in [1, 120]");
        }
    }
    return Ros2SetParametersResult.Success();
});

Console.WriteLine("parameter_demo running. Try:");
Console.WriteLine("  ros2 param list /parameter_demo");
Console.WriteLine("  ros2 param get  /parameter_demo rate");
Console.WriteLine("  ros2 param set  /parameter_demo rate 60");
Console.WriteLine("  ros2 param describe /parameter_demo greeting");

try
{
    await Task.Delay(-1, cancel);
}
catch (OperationCanceledException)
{
}

await ctx.ShutdownAsync();
