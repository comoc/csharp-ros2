// Shared argument parsing of the examples (each Swift example repeats it inline).
//
//   <example> zenoh [tcp/<host>:7447] [domain_id] [extra…]
//   <example> dds   [domain_id] [extra…]
//   <example> rcl   [domain_id] [extra…]
//   <example> dds-unicast <peer> [domain_id] [extra…]
//   <example> rcl-unicast <peer> [domain_id] [extra…]

using System;
using System.Linq;
using System.Threading;
using CSharpROS2.Transport;

internal static class ExampleTransport
{
    /// <summary>
    /// The transport the arguments select, and the arguments that follow the transport-specific ones.
    /// Exits with code 2 on bad arguments.
    /// </summary>
    public static (TransportConfig Transport, string[] Remaining) Parse(string[] args)
    {
        var name = args.Length > 0 ? args[0] : "zenoh";
        string? Arg(int i) => args.Length > i ? args[i] : null;
        int Int(int i) => int.TryParse(Arg(i), out var v) ? v : 0;
        switch (name)
        {
            case "zenoh":
                return (TransportConfig.Zenoh(Arg(1) ?? "tcp/127.0.0.1:7447", Int(2)), args.Skip(3).ToArray());
            case "dds":
                return (TransportConfig.DdsMulticast(Int(1)), args.Skip(2).ToArray());
            case "rcl":
                return (TransportConfig.Rcl(Int(1)), args.Skip(2).ToArray());
            case "dds-unicast":
            case "rcl-unicast":
                // <peer address> [domain]: exercises the discovery-XML builder.
                var peer = Arg(1);
                if (peer == null)
                {
                    Console.Error.WriteLine($"{name} needs a peer address");
                    Environment.Exit(2);
                }
                var domainId = Int(2);
                var peers = new[] { new DDSPeer(peer!, (ushort)(7400 + domainId * 250)) };
                var config = name == "rcl-unicast"
                    ? TransportConfig.RclUnicast(peers, domainId)
                    : TransportConfig.DdsUnicast(peers, domainId);
                return (config, args.Skip(3).ToArray());
            default:
                Console.Error.WriteLine(
                    $"Unknown transport '{name}'. Use 'zenoh', 'dds', 'dds-unicast', 'rcl' or 'rcl-unicast'.");
                Environment.Exit(2);
                throw new InvalidOperationException();
        }
    }

    /// <summary>A token cancelled by Ctrl+C (Swift's task cancellation of the examples).</summary>
    public static CancellationToken CancelOnCtrlC()
    {
        var cts = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) =>
        {
            e.Cancel = true;
            cts.Cancel();
        };
        return cts.Token;
    }
}
