// Port of swift-ros2 Tests/SwiftROS2TransportTests/RclTransportSessionTests.swift

using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class RclTransportSessionTests
    {
        private static async Task<RclTransportSession> OpenSession(MockRclClient? client = null, int domainId = 0)
        {
            var s = new RclTransportSession(client ?? new MockRclClient());
            await s.OpenAsync(TransportConfig.Rcl(domainId));
            return s;
        }

        private static TransportException AssertTransportError(TransportErrorKind kind, Action action)
        {
            var e = Assert.Throws<TransportException>(action);
            Assert.Equal(kind, e.Kind);
            return e;
        }

        private static readonly Action<byte[], ulong> NoHandler = (_, __) => { };

        [Fact]
        public async Task OpenCreatesContext()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client, 5);
            Assert.True(client.ContextCreated);
            Assert.Equal(5, client.LastDomainId);
            Assert.True(s.IsConnected);
            Assert.Equal(TransportType.Rcl, s.TransportType);
            Assert.Equal("rcl-5", s.SessionId);
        }

        [Fact]
        public async Task RclOpenForwardsUnicastDiscoveryToClient()
        {
            var client = new MockRclClient();
            var session = new RclTransportSession(client);
            var peer = new DDSPeer("192.168.1.85", DDSPeer.DiscoveryPort(0));
            await session.OpenAsync(TransportConfig.RclUnicast(new[] { peer }, 0, "en0"));
            // Same two entries as the wire DDS path: host:port and the bare host.
            Assert.Equal(new[] { "192.168.1.85:7400", "192.168.1.85" }, client.LastUnicastPeerAddresses);
            Assert.Equal("en0", client.LastNetworkInterface);
        }

        // `.dds` must be accepted: the runtime-rmw path routes DDS configs here and the client picks
        // rmw_cyclonedds_cpp from the forwarded transport type.
        [Fact]
        public async Task OpenAcceptsDdsConfigAndForwardsTransportType()
        {
            var client = new MockRclClient();
            var s = new RclTransportSession(client);
            await s.OpenAsync(TransportConfig.DdsMulticast(3));
            Assert.Equal(TransportType.Dds, client.LastTransportType);
            Assert.True(client.ZenohLocatorRecorded, "createContext was never called");
            Assert.Null(client.RecordedZenohLocator); // a .dds config must not carry a zenoh locator
            Assert.True(s.IsConnected);
            Assert.Equal("rcl-3", s.SessionId);
        }

        [Fact]
        public async Task OpenFailsWhenUnavailable()
        {
            var client = new MockRclClient { IsAvailable = false };
            var s = new RclTransportSession(client);
            var e = await Assert.ThrowsAsync<TransportException>(() => s.OpenAsync(TransportConfig.Rcl(0)));
            Assert.Equal(TransportErrorKind.UnsupportedFeature, e.Kind);
        }

        [Fact]
        public async Task RegisterNodeCreatesRclNode()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            Assert.Single(client.NodesCreated);
            Assert.Equal("imu_node", client.NodesCreated[0].Name);
            Assert.Equal("/ios", client.NodesCreated[0].Namespace);
        }

        [Fact]
        public async Task UnregisterNodeDestroysRclNode()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            s.UnregisterNode("imu_node", "/ios");
            Assert.Single(client.NodesDestroyed);
            Assert.Equal("imu_node", client.NodesDestroyed[0].Name);
        }

        // MARK: - Subscriber

        [Fact]
        public async Task CreateSubscriberRequiresNode()
        {
            var s = await OpenSession();
            AssertTransportError(TransportErrorKind.SubscriberCreationFailed,
                () => s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, NoHandler));
        }

        [Fact]
        public async Task CreateSubscriberAttachesToCurrentNodeAndPassesQoS()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var qos = new TransportQoS(TransportReliability.BestEffort, TransportDurability.TransientLocal,
                TransportHistory.KeepLast(5));
            var sub = s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, qos, NoHandler);
            Assert.Single(client.SubscriptionsCreated);
            Assert.Equal("/imu", client.SubscriptionsCreated[0].Topic);
            Assert.Equal("sensor_msgs/msg/Imu", client.SubscriptionsCreated[0].TypeName);
            Assert.Equal(qos, client.SubscriptionsCreated[0].Qos);
            // Node attachment by identity.
            Assert.Same(client.NodeHandles[0], client.SubscriptionsCreated[0].Node);
            Assert.Equal("/imu", sub.Topic);
            Assert.True(sub.IsActive);
        }

        [Fact]
        public async Task CreateSubscriberForwardsTypeHashToClient()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", "RIHS01_deadbeef", TransportQoS.SensorData, NoHandler);
            Assert.Equal("RIHS01_deadbeef", client.SubscriptionsCreated[0].TypeHash);
        }

        [Fact]
        public async Task SubscriberHandlerReceivesDataAndTimestamp()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var received = new List<(byte[], ulong)>();
            s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData,
                (data, ts) => received.Add((data, ts)));
            var cdr = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xBE, 0xEF };
            client.SubscriptionsCreated[0].Fire(cdr, 42);
            Assert.Single(received);
            Assert.Equal(cdr, received[0].Item1);
            Assert.Equal(42UL, received[0].Item2);
        }

        [Fact]
        public async Task SubscriberCloseDestroysExactlyOnce()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var sub = s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, NoHandler);
            sub.Close();
            sub.Close(); // idempotent
            Assert.False(sub.IsActive);
            Assert.Single(client.SubscriptionsDestroyed);
            Assert.Equal("/imu", client.SubscriptionsDestroyed[0].Topic);
        }

        [Fact]
        public async Task CloseDestroysSubscribersBeforeNodesAndContext()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, NoHandler);
            s.Close();
            Assert.Equal(new[] { "subscription:/imu", "node:imu_node", "context" }, client.TeardownEvents);
        }

        [Fact]
        public async Task CreateSubscriberDuringCloseDestroysSubscriptionAndThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            // Interleave Close() into the preflight-create-append window.
            client.OnCreateSubscription = () =>
            {
                try { s.Close(); } catch { }
            };
            AssertTransportError(TransportErrorKind.NotConnected,
                () => s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, NoHandler));
            Assert.Single(client.SubscriptionsDestroyed);
            Assert.Equal("/imu", client.SubscriptionsDestroyed[0].Topic);
        }

        [Fact]
        public async Task CreateSubscriberSurfacesUnsupportedTypeError()
        {
            var client = new MockRclClient
            {
                CreateSubscriptionShouldThrow = TransportException.SubscriberCreationFailed("unsupported type: foo_msgs/msg/Bar"),
            };
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var e = AssertTransportError(TransportErrorKind.SubscriberCreationFailed,
                () => s.CreateSubscriber("/bar", "foo_msgs/msg/Bar", null, TransportQoS.SensorData, NoHandler));
            Assert.Contains("unsupported type", e.Detail);
        }

        [Fact]
        public async Task CloseDestroysNodesAndContext()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            s.Close();
            Assert.True(client.ContextDestroyed);
            Assert.Single(client.NodesDestroyed);
            Assert.False(s.IsConnected);
        }

        [Fact]
        public void RegisterNodeBeforeOpenThrows()
        {
            var s = new RclTransportSession(new MockRclClient());
            AssertTransportError(TransportErrorKind.NotConnected, () => s.RegisterNode("n", "/"));
        }

        [Fact]
        public void CloseWithoutOpenSkipsDestroyContext()
        {
            var client = new MockRclClient();
            var s = new RclTransportSession(client);
            s.Close();
            Assert.False(client.ContextDestroyed);
        }

        [Fact]
        public async Task CreatePublisherRequiresNode()
        {
            var s = await OpenSession();
            AssertTransportError(TransportErrorKind.PublisherCreationFailed,
                () => s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData));
        }

        [Fact]
        public async Task CreatePublisherAttachesToCurrentNode()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var pub = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            Assert.Single(client.PublishersCreated);
            Assert.Equal("/imu", client.PublishersCreated[0].Topic);
            Assert.Equal("sensor_msgs/msg/Imu", client.PublishersCreated[0].TypeName);
            Assert.True(pub.IsActive);
        }

        [Fact]
        public async Task PublishForwardsSerializedBytes()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var pub = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            var cdr = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xDE, 0xAD };
            pub.Publish(cdr, 123, 1);
            Assert.Equal(new[] { cdr }, client.PublishedPayloads);
        }

        [Fact]
        public async Task PublishRejectsShortData()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var pub = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            AssertTransportError(TransportErrorKind.PublishFailed, () => pub.Publish(new byte[] { 0x00 }, 0, 0));
        }

        [Fact]
        public async Task PublishAfterCloseThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var pub = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            pub.Close();
            Assert.False(pub.IsActive);
            AssertTransportError(TransportErrorKind.PublisherClosed,
                () => pub.Publish(new byte[] { 0x00, 0x01, 0x00, 0x00 }, 0, 0));
        }

        // rcl allows multiple publishers on one topic.
        [Fact]
        public async Task TwoLivePublishersOnSameTopicAllowed()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var first = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            var second = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            Assert.True(first.IsActive);
            Assert.True(second.IsActive);
            Assert.Equal(2, client.PublishersCreated.Count);
        }

        [Fact]
        public async Task CreatePublisherAfterCloseReusesTopic()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var first = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            first.Close();
            var second = s.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            Assert.True(second.IsActive);
        }

        [Fact]
        public async Task TwoNodesCanCreatePublishersOnSameTopic()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("node_a", "/");
            s.RegisterNode("node_b", "/");
            s.CreatePublisher("/parameter_events", "rcl_interfaces/msg/ParameterEvent", null, TransportQoS.SensorData,
                "node_a", "/");
            s.CreatePublisher("/parameter_events", "rcl_interfaces/msg/ParameterEvent", null, TransportQoS.SensorData,
                "node_b", "/");
            Assert.Equal(2, client.PublishersCreated.Count);
            Assert.Same(client.NodeHandles[0], client.PublisherHandles[0].Node);
            Assert.Same(client.NodeHandles[1], client.PublisherHandles[1].Node);
        }

        // MARK: - Multi-node entity binding (node.multi)

        [Fact]
        public async Task CreatePublisherBindsToNamedNodeNotLastRegistered()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("node_a", "/");
            s.RegisterNode("node_b", "/"); // current node is now node_b
            s.CreatePublisher("/t", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, "node_a", "/");
            Assert.Same(client.NodeHandles[0], client.PublisherHandles[0].Node);
            Assert.NotSame(client.NodeHandles[1], client.PublisherHandles[0].Node);
        }

        [Fact]
        public async Task CreatePublisherWithNilNodeFallsBackToCurrentNode()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("only", "/");
            s.CreatePublisher("/t", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            Assert.Same(client.NodeHandles[0], client.PublisherHandles[0].Node);
        }

        [Fact]
        public async Task CreateSubscriberBindsToNamedNode()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("node_a", "/");
            s.RegisterNode("node_b", "/");
            s.CreateSubscriber("/t", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, "node_a", "/", NoHandler);
            Assert.Same(client.NodeHandles[0], client.SubscriptionsCreated[0].Node);
        }

        /// <summary>An unknown (name, namespace) must error, not silently bind to the last-registered node.</summary>
        [Fact]
        public async Task CreatePublisherWithUnknownNodeThrowsInsteadOfMisrouting()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("node_a", "/");
            Assert.ThrowsAny<Exception>(
                () => s.CreatePublisher("/t", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, "ghost", "/"));
            Assert.Empty(client.PublisherHandles);
        }

        [Fact]
        public async Task MatchedSubscriptionsFollowsTheRclCount()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.RegisterNode("imu_node", "/ios");
            var pub = s.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);
            var topic = client.PublishersCreated[client.PublishersCreated.Count - 1].Topic;
            Assert.Null(pub.MatchedSubscriptions);
            client.SetPublisherMatchedCount(topic, 0);
            Assert.False(pub.MatchedSubscriptions);
            client.SetPublisherMatchedCount(topic, 1);
            Assert.True(pub.MatchedSubscriptions);
            pub.Close();
            Assert.Null(pub.MatchedSubscriptions);
        }
    }
}
