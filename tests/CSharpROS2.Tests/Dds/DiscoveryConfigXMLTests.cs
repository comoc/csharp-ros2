// Port of swift-ros2 Tests/SwiftROS2DDSTests/DiscoveryConfigXMLTests.swift
// Guards the shared CycloneDDS discovery-XML builder (dds_bridge_build_domain_config_xml).

using CSharpROS2.Native.Dds;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    public class DiscoveryConfigXMLTests
    {
        private static string? BuildXml(string[] peers, string? networkInterface, int domainId = 0) =>
            DDSNative.BuildDomainConfigXml(domainId, new DDSBridgeDiscoveryConfig(
                peers.Length == 0 ? DDSBridgeDiscoveryMode.Multicast : DDSBridgeDiscoveryMode.Unicast,
                peers, networkInterface));

        /// <summary>
        /// The unicast block carries the static &lt;Peer&gt; and &lt;SPDPInterval&gt;, but no
        /// &lt;EnableTopicDiscoveryEndpoints&gt;, which some CycloneDDS builds reject.
        /// </summary>
        [Fact]
        public void UnicastXMLOmitsEnableTopicDiscoveryEndpoints()
        {
            var xml = BuildXml(new[] { "192.168.1.85" }, "en0");
            Assert.NotNull(xml);
            Assert.Contains("<Peer address=\"192.168.1.85\"", xml);
            Assert.Contains("<SPDPInterval>", xml);
            Assert.DoesNotContain("EnableTopicDiscoveryEndpoints", xml);
        }

        /// <summary>The <c>host:port</c> peer form must reach the XML attribute byte-for-byte.</summary>
        [Fact]
        public void UnicastXMLPreservesPeerPort()
        {
            var xml = BuildXml(new[] { "192.168.1.85:7400", "[fe80::1]:7650" }, null);
            Assert.NotNull(xml);
            Assert.Contains("<Peer address=\"192.168.1.85:7400\"/>", xml);
            Assert.Contains("<Peer address=\"[fe80::1]:7650\"/>", xml);
        }

        /// <summary>Multicast discovery emits no &lt;Peers&gt; block.</summary>
        [Fact]
        public void MulticastXMLHasNoPeersOrTopicDiscoveryElement()
        {
            var xml = BuildXml(new string[0], null);
            Assert.NotNull(xml);
            Assert.DoesNotContain("<Peer ", xml);
            Assert.DoesNotContain("EnableTopicDiscoveryEndpoints", xml);
        }
    }
}
