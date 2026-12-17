// Port of swift-ros2 Tests/SwiftROS2TransportTests/DDSTransportSessionTests.swift

using System;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class DDSTransportSessionTests
    {
        private static async Task<(DDSTransportSession Session, MockDDSClient Client)> OpenSession(MockDDSClient? client = null)
        {
            client ??= new MockDDSClient();
            var session = new DDSTransportSession(client);
            await session.OpenAsync(TransportConfig.DdsMulticast(0));
            return (session, client);
        }

        // MARK: - open / close

        [Fact]
        public async Task OpenWithMismatchedTransportTypeThrows()
        {
            var session = new DDSTransportSession(new MockDDSClient());
            var e = await Assert.ThrowsAsync<TransportException>(() => session.OpenAsync(TransportConfig.Zenoh("tcp/x:7447")));
            Assert.Equal(TransportErrorKind.InvalidConfiguration, e.Kind);
        }

        [Fact]
        public async Task OpenFailsWhenDDSUnavailable()
        {
            var client = new MockDDSClient { IsAvailable = false };
            var session = new DDSTransportSession(client);
            var e = await Assert.ThrowsAsync<TransportException>(() => session.OpenAsync(TransportConfig.DdsMulticast()));
            Assert.Equal(TransportErrorKind.UnsupportedFeature, e.Kind);
        }

        [Fact]
        public async Task OpenCreatesSessionThroughClient()
        {
            var (session, client) = await OpenSession();
            Assert.True(session.IsConnected);
            Assert.Single(client.SessionCreations);
            Assert.Equal(0, client.SessionCreations[0].DomainId);
            Assert.Equal(DDSBridgeDiscoveryMode.Multicast, client.SessionCreations[0].Config.Mode);
        }

        [Fact]
        public async Task OpenForwardsUnicastPeers()
        {
            var client = new MockDDSClient();
            var session = new DDSTransportSession(client);
            var peers = new[] { DDSPeer.Peer("10.0.0.5", 1), DDSPeer.Peer("10.0.0.6", 1) };
            await session.OpenAsync(TransportConfig.DdsUnicast(peers, 1));
            Assert.Equal(DDSBridgeDiscoveryMode.Unicast, client.SessionCreations[0].Config.Mode);
            // Each peer keeps its configured port and is also listed as the bare host.
            Assert.Equal(new[] { "10.0.0.5:7650", "10.0.0.5", "10.0.0.6:7650", "10.0.0.6" },
                client.SessionCreations[0].Config.UnicastPeers);
        }

        [Fact]
        public async Task CloseDestroysSession()
        {
            var (session, client) = await OpenSession();
            session.Close();
            Assert.Equal(1, client.SessionDestructions);
            Assert.False(session.IsConnected);
        }

        // MARK: - createPublisher

        [Fact]
        public async Task CreatePublisherRegistersWriter()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/ios/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            Assert.True(pub.IsActive);
            Assert.Single(client.Writers);
            Assert.Equal("rt/ios/imu", client.Writers[0].Topic);
            Assert.Equal("sensor_msgs::msg::dds_::Imu_", client.Writers[0].Type);
            Assert.Equal("typehash=RIHS01_abc;", client.Writers[0].UserData);
        }

        [Fact]
        public async Task CreatePublisherRejectsEmptyTopic()
        {
            var (session, _) = await OpenSession();
            Assert.Throws<TransportException>(() => session.CreatePublisher("", "x", null, TransportQoS.SensorData));
        }

        [Fact]
        public async Task CreatePublisherRejectsDuplicateTopic()
        {
            var (session, _) = await OpenSession();
            session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData);
            var e = Assert.Throws<TransportException>(() =>
                session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData));
            Assert.Equal(TransportErrorKind.PublisherCreationFailed, e.Kind);
        }

        [Fact]
        public async Task PublishRequiresMinimum4ByteCDRHeader()
        {
            var (session, _) = await OpenSession();
            var pub = session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData);
            Assert.Throws<TransportException>(() => pub.Publish(new byte[] { 0x00, 0x01, 0x00 }, 0, 0));
        }

        [Fact]
        public async Task PublishWritesRawCDR()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData);
            var payload = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x68, 0x69 };
            pub.Publish(payload, 42, 0);
            Assert.Single(client.Writes);
            Assert.Equal(payload, client.Writes[0].Data);
            Assert.Equal(42UL, client.Writes[0].Timestamp);
        }

        // MARK: - createSubscriber

        [Fact]
        public async Task CreateSubscriberRegistersReader()
        {
            var (session, client) = await OpenSession();
            session.CreateSubscriber("/x", "std_msgs/msg/String", "RIHS01_abc", TransportQoS.SensorData, (_, __) => { });
            // The other reader is the session's own `ros_discovery_info` reader.
            var readers = client.Readers.Where(r => r.Topic != "ros_discovery_info").ToList();
            Assert.Single(readers);
            Assert.Equal("rt/x", readers[0].Topic);
            Assert.Equal("std_msgs::msg::dds_::String_", readers[0].Type);
            Assert.Equal("typehash=RIHS01_abc;", readers[0].UserData);
        }

        [Fact]
        public async Task SubscriberHandlerReceivesDeliveredSamples()
        {
            var (session, client) = await OpenSession();
            (byte[] Data, ulong Ts)? captured = null;
            session.CreateSubscriber("/x", "std_msgs/msg/String", null, TransportQoS.SensorData,
                (data, ts) => captured = (data, ts));
            client.Deliver("rt/x", new byte[] { 0xAB, 0xCD }, 99);

            Assert.Equal(new byte[] { 0xAB, 0xCD }, captured?.Data);
            Assert.Equal(99UL, captured?.Ts);
        }

        [Fact]
        public async Task CloseDestroysOutstandingWritersAndReaders()
        {
            var (session, client) = await OpenSession();
            session.CreatePublisher("/p", "std_msgs/msg/String", null, TransportQoS.SensorData);
            session.CreateSubscriber("/s", "std_msgs/msg/String", null, TransportQoS.SensorData, (_, __) => { });
            session.Close();
            Assert.Equal(1, client.DestroyedWriters);
            Assert.Equal(2, client.DestroyedReaders); // the subscriber and the ros_discovery_info reader
        }

        [Fact]
        public async Task MatchedSubscriptionsFollowsTheWriterMatchedCount()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            var ddsTopic = client.Writers.Last().Topic;
            Assert.Null(pub.MatchedSubscriptions);
            client.SetMatchedCount(ddsTopic, 0);
            Assert.Equal(false, pub.MatchedSubscriptions);
            client.SetMatchedCount(ddsTopic, 2);
            Assert.Equal(true, pub.MatchedSubscriptions);
            pub.Close();
            Assert.Null(pub.MatchedSubscriptions);
        }
    }
}
