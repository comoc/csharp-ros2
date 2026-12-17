// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclDiscoveryEnvTests.swift

using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    /// <summary>
    /// Axis 3 (correctness) byte-shape guard: the RCL path and the wire DDS path build their
    /// CycloneDDS discovery XML through the SAME shared bridge builder
    /// (<c>dds_bridge_build_domain_config_xml</c>), so both backends discover identically.
    /// </summary>
    [Collection(RclNativeCollection.Name)]
    public sealed class RclDiscoveryEnvTests
    {
        [RclFact]
        public void TestDiscoveryURIXMLCarriesPeersAndInterface()
        {
            var xml = new RclClient().MakeDiscoveryURIXML(0, new[] { "192.168.1.85" }, "en0");
            Assert.NotNull(xml);
            Assert.Contains("<Peer address=\"192.168.1.85\"", xml);
            Assert.Contains("<NetworkInterface name=\"en0\"", xml);
            Assert.Contains("SPDP", xml); // SPDPInterval present in the unicast block
            // Must NOT emit <EnableTopicDiscoveryEndpoints> (issue #149).
            Assert.DoesNotContain("EnableTopicDiscoveryEndpoints", xml);
        }

        [RclFact]
        public void TestDiscoveryURIXMLMulticastHasNoPeers()
        {
            var xml = new RclClient().MakeDiscoveryURIXML(0, new string[0], null);
            Assert.NotNull(xml);
            Assert.DoesNotContain("<Peer ", xml);
        }

        /// <summary>
        /// The real env-export path: ApplyDiscoveryEnv sets CYCLONEDDS_URI (carrying Peer +
        /// NetworkInterface), and RestoreDiscoveryEnv puts the prior value back.
        /// </summary>
        [RclFact]
        public void TestApplyDiscoveryEnvExportsAndRestoresCyclonedDDSURI()
        {
            using (new EnvSnapshot("CYCLONEDDS_URI"))
            {
                RclTestSupport.SetEnv("CYCLONEDDS_URI", null); // known-clear starting point
                var client = new RclClient();
                Assert.True(client.ApplyDiscoveryEnv(0, new[] { "192.168.1.85" }, "en0"));
                var uri = RclTestSupport.Env("CYCLONEDDS_URI");
                Assert.NotNull(uri);
                Assert.Contains("<Peer address=\"192.168.1.85\"", uri);
                Assert.Contains("<NetworkInterface name=\"en0\"", uri);

                client.RestoreDiscoveryEnv();
                // Cleared before applying → restore must clear it again.
                Assert.Null(RclTestSupport.Env("CYCLONEDDS_URI"));
            }
        }

        /// <summary>Multicast/default discovery must not touch the process environment.</summary>
        [Fact]
        public void TestApplyDiscoveryEnvIsNoOpForMulticast()
        {
            using (new EnvSnapshot("CYCLONEDDS_URI"))
            {
                Assert.False(new RclClient().ApplyDiscoveryEnv(0, new string[0], null));
            }
        }

        /// <summary>
        /// The route-(b) raw writer must honour the caller's QoS rather than the
        /// best-effort/volatile sensor-data default.
        /// </summary>
        [Fact]
        public void TestMakeBridgeQoSHonoursCallerReliabilityDurabilityHistory()
        {
            var reliable = new RclClient().MakeBridgeQoS(new TransportQoS(
                TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(7)));
            Assert.Equal(RclNative.BridgeReliabilityReliable, reliable.Reliability);
            Assert.Equal(RclNative.BridgeDurabilityTransientLocal, reliable.Durability);
            Assert.Equal(RclNative.BridgeHistoryKeepLast, reliable.HistoryKind);
            Assert.Equal(7, reliable.HistoryDepth);

            var bestEffort = new RclClient().MakeBridgeQoS(new TransportQoS(
                TransportReliability.BestEffort, TransportDurability.Volatile, TransportHistory.KeepAll));
            Assert.Equal(RclNative.BridgeReliabilityBestEffort, bestEffort.Reliability);
            Assert.Equal(RclNative.BridgeDurabilityVolatile, bestEffort.Durability);
            Assert.Equal(RclNative.BridgeHistoryKeepAll, bestEffort.HistoryKind);
        }
    }
}
