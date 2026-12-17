// Port of swift-ros2 Tests/SwiftROS2DDSTests/DiscoveryConfigFailLoudTests.swift
// A rejected discovery config must surface as an error instead of falling back to an implicit domain
// on the default configuration.

using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DiscoveryConfigFailLoudTests
    {
        [Fact]
        public async Task UnusableDiscoveryConfigSurfacesAsError()
        {
            var session = new DDSTransportSession(new DDSClient());
            // An interface name no NIC can have: CycloneDDS rejects the config at domain creation. Domain 83
            // is used nowhere else, so no other test created it first without the config.
            var config = new TransportConfig(TransportType.Dds, 83, ddsDiscoveryMode: DDSDiscoveryMode.Unicast,
                ddsUnicastPeers: new[] { new DDSPeer("192.0.2.10", 7400) },
                ddsNetworkInterface: "definitely-not-a-nic0");
            var e = await Assert.ThrowsAsync<DDSException>(() => session.OpenAsync(config));
            Assert.Equal(DDSErrorKind.SessionCreationFailed, e.Kind);
            Assert.Contains("discovery configuration", e.Detail);
            Assert.False(session.IsConnected);
        }
    }
}
