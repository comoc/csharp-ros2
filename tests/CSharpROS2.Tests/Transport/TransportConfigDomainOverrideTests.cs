// Port of swift-ros2 Tests/SwiftROS2TransportTests/TransportConfigDomainOverrideTests.swift
// `TransportConfig.WithDomainId` and the domain the Zenoh and DDS backends then run on. The RCL
// backend cases are not ported here: that session is outside this port's scope.

using System;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class TransportConfigDomainOverrideTests
    {
        [Fact]
        public void ZenohKeepsEveryFieldButTheDomain()
        {
            var moved = TransportConfig.Zenoh("tcp/192.168.1.238:7447", 0, Ros2Distro.Lyrical, TimeSpan.FromSeconds(3))
                .WithDomainId(123);
            Assert.Equal(123, moved.DomainId);
            Assert.Equal(TransportType.Zenoh, moved.Type);
            Assert.Equal("tcp/192.168.1.238:7447", moved.ZenohLocator);
            Assert.Equal(Ros2Distro.Lyrical, moved.WireMode);
            Assert.Equal(TimeSpan.FromSeconds(3), moved.ConnectionTimeout);
        }

        [Fact]
        public void UnicastPeersOnTheOldDiscoveryPortMoveToTheNewOne()
        {
            var moved = TransportConfig.DdsUnicast(new[]
            {
                new DDSPeer("10.0.0.1"), // default 7400 = domain 0's discovery port
                new DDSPeer("10.0.0.2", 9000), // custom port: kept
            }, 0).WithDomainId(123);
            Assert.Equal(123, moved.DomainId);
            Assert.Equal(DDSDiscoveryMode.Unicast, moved.DdsDiscoveryMode);
            Assert.Equal(new[] { new DDSPeer("10.0.0.1", 38150), new DDSPeer("10.0.0.2", 9000) }, moved.DdsUnicastPeers);
        }

        [Fact]
        public void RclUnicastKeepsInterfaceAndMovesPeers()
        {
            var moved = TransportConfig.RclUnicast(new[] { DDSPeer.Peer("10.0.0.1", 5) }, 5, "en0").WithDomainId(7);
            Assert.Equal(TransportType.Rcl, moved.Type);
            Assert.Equal(7, moved.DomainId);
            Assert.Equal("en0", moved.DdsNetworkInterface);
            Assert.Equal(new[] { DDSPeer.Peer("10.0.0.1", 7) }, moved.DdsUnicastPeers);
        }

        [Fact]
        public void PeersAlreadyOnTheNewDomainsPortAreKept()
        {
            var peer = DDSPeer.Peer("10.0.0.1", 123);
            var moved = TransportConfig.DdsUnicast(new[] { peer }, 0).WithDomainId(123);
            Assert.Equal(new[] { peer }, moved.DdsUnicastPeers);
        }

        [Fact]
        public void SameDomainIsUnchanged()
        {
            var baseConfig = TransportConfig.DdsUnicast(new[] { new DDSPeer("10.0.0.1") }, 0);
            var same = baseConfig.WithDomainId(0);
            Assert.Equal(0, same.DomainId);
            Assert.Equal(baseConfig.DdsUnicastPeers, same.DdsUnicastPeers);
        }

        [Fact]
        public void OutOfRangeDomainIsLeftForValidateToReject()
        {
            var moved = TransportConfig.DdsUnicast(new[] { new DDSPeer("10.0.0.1") }, 0).WithDomainId(300);
            Assert.Equal(300, moved.DomainId);
            Assert.Equal(new[] { new DDSPeer("10.0.0.1") }, moved.DdsUnicastPeers);
            Assert.Throws<TransportException>(() => moved.Validate());
        }

        [Fact]
        public async System.Threading.Tasks.Task ZenohKeyExpressionsCarryTheOverriddenDomain()
        {
            var client = new MockZenohClient();
            var session = new ZenohTransportSession(client);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: Ros2Distro.Jazzy,
                connectionTimeout: TimeSpan.FromSeconds(1)).WithDomainId(123));
            session.CreatePublisher("/e2e/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            session.CreateSubscriber("/e2e/chatter", "std_msgs/msg/String", "RIHS01_def", TransportQoS.SensorData,
                (_, __) => { });
            Assert.Equal(new[] { "123/e2e/imu/sensor_msgs::msg::dds_::Imu_/RIHS01_abc" }, client.PublisherDeclarations);
            Assert.Single(client.Subscriptions);
            Assert.StartsWith("123/e2e/chatter/", client.Subscriptions[0].Key);
            Assert.NotEmpty(client.LivelinessDeclarations);
            foreach (var token in client.LivelinessDeclarations) Assert.StartsWith("@ros2_lv/123/", token);
            session.Close();
        }

        [Fact]
        public async System.Threading.Tasks.Task DDSParticipantAndPeersFollowTheOverriddenDomain()
        {
            var client = new MockDDSClient();
            var session = new DDSTransportSession(client);
            await session.OpenAsync(TransportConfig.DdsUnicast(new[] { new DDSPeer("192.168.1.238") }, 0).WithDomainId(123));
            Assert.Single(client.SessionCreations);
            Assert.Equal(123, client.SessionCreations[0].DomainId);
            Assert.Equal(new[] { "192.168.1.238:38150", "192.168.1.238" }, client.SessionCreations[0].Config.UnicastPeers);
            session.Close();
        }
    }
}
