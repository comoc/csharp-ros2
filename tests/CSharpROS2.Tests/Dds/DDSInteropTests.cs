// Manual interop check against a real ROS 2 peer (no Swift counterpart). Skipped unless DDS_INTEROP_PEER
// is set: "multicast", or the peer host for unicast discovery (for example a WSL address). Publishes
// std_msgs/String "hello <n>" on /chatter for DDS_INTEROP_SECONDS (default 20) seconds, to be watched with
// `ros2 topic echo /chatter std_msgs/msg/String` on the peer. DDS_INTEROP_INTERFACE optionally binds
// CycloneDDS to one interface (name or address), e.g. the vEthernet (WSL) address.

using System;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Native.Dds;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    public sealed class DDSInteropFactAttribute : FactAttribute
    {
        public DDSInteropFactAttribute()
        {
            if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable("DDS_INTEROP_PEER")))
                Skip = "Set DDS_INTEROP_PEER (\"multicast\" or a peer host) to publish /chatter to a ROS 2 peer";
        }
    }

    [Collection(CycloneDDSCollection.Name)]
    public class DDSInteropTests
    {
        [DDSInteropFact]
        public async Task PublishChatterToARos2Peer()
        {
            var peer = Environment.GetEnvironmentVariable("DDS_INTEROP_PEER")!;
            var seconds = int.TryParse(Environment.GetEnvironmentVariable("DDS_INTEROP_SECONDS"), out var s) ? s : 20;
            var config = peer == "multicast"
                ? TransportConfig.DdsMulticast(0)
                : TransportConfig.DdsUnicast(new[] { new DDSPeer(peer) }, 0);
            var session = new DDSTransportSession(new DDSClient());
            await session.OpenAsync(new TransportConfig(TransportType.Dds, 0, wireMode: Ros2Distro.Jazzy,
                ddsDiscoveryMode: config.DdsDiscoveryMode, ddsUnicastPeers: config.DdsUnicastPeers,
                ddsNetworkInterface: Environment.GetEnvironmentVariable("DDS_INTEROP_INTERFACE")));
            try
            {
                session.RegisterNode("csharp_talker", "/");
                var publisher = session.CreatePublisher("/chatter", "std_msgs/msg/String", null, TransportQoS.Default,
                    "csharp_talker", "/");
                for (int n = 0; n < seconds * 2; n++)
                {
                    publisher.Publish(StringCdr($"hello {n}"), (ulong)DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() * 1_000_000UL, n);
                    await Task.Delay(500);
                }
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>A std_msgs/String sample: encapsulation header, length with the terminator, bytes, NUL.</summary>
        private static byte[] StringCdr(string text)
        {
            var bytes = Encoding.UTF8.GetBytes(text);
            return new byte[] { 0x00, 0x01, 0x00, 0x00 }.Concat(BitConverter.GetBytes(bytes.Length + 1))
                .Concat(bytes).Concat(new byte[] { 0 }).ToArray();
        }
    }
}
