// Port of swift-ros2 Tests/SwiftROS2TransportTests/TransportConfigTests.swift
// (testTransportTypeRoundTripsThroughCodable is not ported: C# TransportType is not Codable.)

using System;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class TransportConfigTests
    {
        [Fact]
        public void TransportTypeDisplayNames()
        {
            Assert.Equal("Zenoh", TransportType.Zenoh.DisplayName());
            Assert.Equal("DDS", TransportType.Dds.DisplayName());
        }

        [Fact]
        public void DDSDiscoveryModePeerRequirement()
        {
            Assert.False(DDSDiscoveryMode.Multicast.RequiresPeerConfiguration());
            Assert.True(DDSDiscoveryMode.Unicast.RequiresPeerConfiguration());
            Assert.True(DDSDiscoveryMode.Hybrid.RequiresPeerConfiguration());
        }

        [Fact]
        public void DDSPeerLocatorString()
        {
            Assert.Equal("udp/192.168.1.10:7400", new DDSPeer("192.168.1.10", 7400).Locator);
        }

        // The `<Peer address="..."/>` form CycloneDDS consumes MUST carry the port (issue #176).
        [Fact]
        public void DDSPeerDiscoveryAddressCarriesPort()
        {
            Assert.Equal("192.168.1.10:7400", new DDSPeer("192.168.1.10", 7400).DiscoveryAddress);
            Assert.Equal("10.0.0.1:7650", DDSPeer.Peer("10.0.0.1", 1).DiscoveryAddress);
        }

        // A bare IPv6 address must be bracketed.
        [Fact]
        public void DDSPeerDiscoveryAddressBracketsIPv6()
        {
            Assert.Equal("[fe80::1]:7400", new DDSPeer("fe80::1", 7400).DiscoveryAddress);
            Assert.Equal("[fe80::1]:7400", new DDSPeer("[fe80::1]", 7400).DiscoveryAddress);
        }

        [Fact]
        public void DDSPeerDiscoveryAddressesListHostPortThenBareHost()
        {
            Assert.Equal(new[] { "192.168.1.238:38150", "192.168.1.238" }, DDSPeer.Peer("192.168.1.238", 123).DiscoveryAddresses);
            Assert.Equal(new[] { "[fe80::1]:7400", "fe80::1" }, new DDSPeer("fe80::1", 7400).DiscoveryAddresses);
            Assert.Equal(new[] { "[fe80::1]:7400", "fe80::1" }, new DDSPeer("[fe80::1]", 7400).DiscoveryAddresses);
        }

        [Fact]
        public void DDSPeerDiscoveryPortFormula()
        {
            Assert.Equal(7400, DDSPeer.DiscoveryPort(0));
            Assert.Equal(7650, DDSPeer.DiscoveryPort(1));
            Assert.Equal(17900, DDSPeer.DiscoveryPort(42));
        }

        [Fact]
        public void DDSPeerFactoryAppliesDiscoveryPort()
        {
            var peer = DDSPeer.Peer("10.0.0.1", 1);
            Assert.Equal("10.0.0.1", peer.Address);
            Assert.Equal(7650, peer.Port);
        }

        [Fact]
        public void ZenohFactoryDefaults()
        {
            var config = TransportConfig.Zenoh("tcp/localhost:7447");
            Assert.Equal(TransportType.Zenoh, config.Type);
            Assert.Equal(0, config.DomainId);
            Assert.Equal("tcp/localhost:7447", config.ZenohLocator);
            Assert.Null(config.WireMode);
            Assert.Equal(TimeSpan.FromSeconds(10), config.ConnectionTimeout);
            config.Validate();
        }

        [Fact]
        public void DDSMulticastFactoryValidates()
        {
            var config = TransportConfig.DdsMulticast(5);
            Assert.Equal(TransportType.Dds, config.Type);
            Assert.Equal(5, config.DomainId);
            Assert.Equal(DDSDiscoveryMode.Multicast, config.DdsDiscoveryMode);
            config.Validate();
        }

        [Fact]
        public void DDSUnicastFactoryRequiresPeers()
        {
            TransportConfig.DdsUnicast(new[] { new DDSPeer("10.0.0.1") }, 0).Validate();
            var error = Assert.Throws<TransportException>(() => TransportConfig.DdsUnicast(Array.Empty<DDSPeer>(), 0).Validate());
            Assert.Equal(TransportErrorKind.InvalidConfiguration, error.Kind);
        }

        [Fact]
        public void RclUnicastFactoryAndValidate()
        {
            var peer = new DDSPeer("192.168.1.85", DDSPeer.DiscoveryPort(0));
            var cfg = TransportConfig.RclUnicast(new[] { peer }, 0, "en0");
            Assert.Equal(TransportType.Rcl, cfg.Type);
            Assert.Equal(DDSDiscoveryMode.Unicast, cfg.DdsDiscoveryMode);
            Assert.Equal(new[] { peer }, cfg.DdsUnicastPeers);
            Assert.Equal("en0", cfg.DdsNetworkInterface);
            cfg.Validate();
            Assert.Throws<TransportException>(() => TransportConfig.RclUnicast(Array.Empty<DDSPeer>(), 0, null).Validate());
        }

        /// <summary>Interface-only (no static peers) is a valid RCL discovery config.</summary>
        [Fact]
        public void RclUnicastInterfaceOnlyIsValid()
        {
            var cfg = TransportConfig.RclUnicast(Array.Empty<DDSPeer>(), 0, "en0");
            Assert.Equal(TransportType.Rcl, cfg.Type);
            Assert.Equal(DDSDiscoveryMode.Multicast, cfg.DdsDiscoveryMode);
            Assert.Empty(cfg.DdsUnicastPeers);
            Assert.Equal("en0", cfg.DdsNetworkInterface);
            cfg.Validate();
        }

        [Fact]
        public void ValidateRejectsNegativeDomainId() =>
            Assert.Throws<TransportException>(() => new TransportConfig(TransportType.Zenoh, -1, "tcp/x:7447").Validate());

        [Fact]
        public void ValidateRejectsTooLargeDomainId() =>
            Assert.Throws<TransportException>(() => new TransportConfig(TransportType.Zenoh, 233, "tcp/x:7447").Validate());

        [Fact]
        public void ValidateAcceptsBoundaryDomainIds()
        {
            new TransportConfig(TransportType.Zenoh, 0, "tcp/x:7447").Validate();
            new TransportConfig(TransportType.Zenoh, 232, "tcp/x:7447").Validate();
        }

        [Fact]
        public void ValidateRejectsZenohWithoutLocator() =>
            Assert.Throws<TransportException>(() => new TransportConfig(TransportType.Zenoh, zenohLocator: null).Validate());

        [Fact]
        public void ValidateRejectsZenohWithEmptyLocator() =>
            Assert.Throws<TransportException>(() => new TransportConfig(TransportType.Zenoh, zenohLocator: "").Validate());
    }
}
