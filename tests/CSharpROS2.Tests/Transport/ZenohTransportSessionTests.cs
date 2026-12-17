// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohTransportSessionTests.swift

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohTransportSessionTests
    {
        // MARK: - Helpers

        private static async Task<(ZenohTransportSession Session, MockZenohClient Client)> OpenSession(
            Ros2Distro? wireMode = Ros2Distro.Jazzy, MockZenohClient? client = null)
        {
            client ??= new MockZenohClient();
            var session = new ZenohTransportSession(client);
            var config = TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: wireMode,
                connectionTimeout: TimeSpan.FromSeconds(1));
            await session.OpenAsync(config);
            return (session, client);
        }

        private static TransportException AssertTransportError(TransportErrorKind kind, Action action)
        {
            var e = Assert.Throws<TransportException>(action);
            Assert.Equal(kind, e.Kind);
            return e;
        }

        private static async Task AssertTransportErrorAsync(TransportErrorKind kind, Func<Task> action)
        {
            var e = await Assert.ThrowsAsync<TransportException>(action);
            Assert.Equal(kind, e.Kind);
        }

        private static byte[] Bytes(params byte[] b) => b;

        // MARK: - open / close

        [Fact]
        public async Task OpenWithMismatchedTransportTypeThrows()
        {
            var session = new ZenohTransportSession(new MockZenohClient());
            await AssertTransportErrorAsync(TransportErrorKind.InvalidConfiguration,
                () => session.OpenAsync(TransportConfig.DdsMulticast()));
        }

        [Fact]
        public async Task OpenWithoutLocatorThrows()
        {
            var session = new ZenohTransportSession(new MockZenohClient());
            await AssertTransportErrorAsync(TransportErrorKind.InvalidConfiguration,
                () => session.OpenAsync(new TransportConfig(TransportType.Zenoh, zenohLocator: null)));
        }

        [Fact]
        public async Task OpenSucceedsThroughMock()
        {
            var (session, client) = await OpenSession();
            Assert.Equal(new[] { "tcp/127.0.0.1:7447" }, client.OpenedLocators);
            Assert.True(session.IsConnected);
            Assert.Equal(TransportType.Zenoh, session.TransportType);
        }

        [Fact]
        public async Task OpenWiresExplicitWireMode()
        {
            var (session, _) = await OpenSession(Ros2Distro.Humble);
            Assert.Equal(Ros2Distro.Humble, session.ResolvedWireMode);
        }

        [Fact]
        public async Task OpenDefaultsToJazzyWhenNoWireModeGiven()
        {
            var session = new ZenohTransportSession(new MockZenohClient());
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: null,
                connectionTimeout: TimeSpan.FromSeconds(1)));
            Assert.Equal(Ros2Distro.Jazzy, session.ResolvedWireMode);
        }

        [Fact]
        public async Task OpenPropagatesConnectionFailure()
        {
            var client = new MockZenohClient
            {
                OpenShouldThrow = new ZenohException(ZenohErrorKind.SessionCreationFailed, "boom"),
            };
            var session = new ZenohTransportSession(client);
            await AssertTransportErrorAsync(TransportErrorKind.ConnectionFailed,
                () => session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447",
                    connectionTimeout: TimeSpan.FromSeconds(1))));
        }

        [Fact]
        public async Task CloseClearsResolvedWireMode()
        {
            var (session, client) = await OpenSession();
            session.Close();
            Assert.Equal(1, client.ClosedCount);
            Assert.Null(session.ResolvedWireMode);
        }

        [Fact]
        public void CloseOfNeverOpenedSessionIsANoOp()
        {
            var client = new MockZenohClient
            {
                CloseShouldThrow = new ZenohException(ZenohErrorKind.SessionCloseFailed, "Session not open"),
            };
            var session = new ZenohTransportSession(client);
            session.Close();
            Assert.Equal(0, client.ClosedCount);
        }

        [Fact]
        public async Task CloseAfterFailedOpenIsANoOp()
        {
            var client = new MockZenohClient
            {
                OpenShouldThrow = new ZenohException(ZenohErrorKind.SessionCreationFailed, "boom"),
                CloseShouldThrow = new ZenohException(ZenohErrorKind.SessionCloseFailed, "Session not open"),
            };
            var session = new ZenohTransportSession(client);
            await AssertTransportErrorAsync(TransportErrorKind.ConnectionFailed,
                () => session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447",
                    connectionTimeout: TimeSpan.FromSeconds(1))));
            session.Close();
            Assert.Equal(0, client.ClosedCount);
        }

        [Fact]
        public async Task CloseFailureOfAnOpenSessionIsStillReported()
        {
            var (session, client) = await OpenSession();
            client.CloseShouldThrow = new ZenohException(ZenohErrorKind.SessionCloseFailed, "Error code: -1");
            AssertTransportError(TransportErrorKind.SessionClosed, session.Close);
        }

        // MARK: - createPublisher

        [Fact]
        public async Task CreatePublisherDeclaresPublisherAndLiveliness()
        {
            var (session, client) = await OpenSession(Ros2Distro.Jazzy);
            var pub = session.CreatePublisher("/ios/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            Assert.True(pub.IsActive);
            Assert.Single(client.PublisherDeclarations);
            Assert.Equal("0/ios/imu/sensor_msgs::msg::dds_::Imu_/RIHS01_abc", client.PublisherDeclarations[0]);
            Assert.Single(client.LivelinessDeclarations);
            Assert.StartsWith("@ros2_lv/0/", client.LivelinessDeclarations[0]);
        }

        [Fact]
        public async Task PublishGoesThroughTheDeclaredPublisher()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            pub.Publish(Bytes(0, 1, 0, 0, 42), 1, 0);
            Assert.Single(client.Puts);
            Assert.Equal(client.PublisherDeclarations[0], client.Puts[0].Key);
        }

        [Fact]
        public async Task VolatilePublisherHasNoCache()
        {
            var (session, client) = await OpenSession();
            session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            Assert.Equal(new ZenohPublisherOptions(true, 0, 0), client.PublisherOptions.Last());
        }

        /// <summary>zenoh-pico's DROP fails a put whenever another thread sends, so reliable topics block.</summary>
        [Fact]
        public async Task ReliablePublisherBlocksOnCongestion()
        {
            foreach (var history in new[] { TransportHistory.KeepLast(10), TransportHistory.KeepAll })
            {
                var (session, client) = await OpenSession();
                var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, history);
                session.CreatePublisher("/joy", "sensor_msgs/msg/Joy", "RIHS01_abc", qos);
                Assert.True(client.PublisherOptions.Last().BlockOnCongestion, history.ToString());
            }
        }

        [Fact]
        public async Task BestEffortPublisherDropsOnCongestion()
        {
            var (session, client) = await OpenSession();
            session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.BestEffort);
            Assert.Equal(new ZenohPublisherOptions(false, 0, 0), client.PublisherOptions.Last());
        }

        [Fact]
        public async Task ReliableTransientLocalPublisherCachesDepthAndSendsHeartbeats()
        {
            var (session, client) = await OpenSession();
            var latched = new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal,
                TransportHistory.KeepLast(1));
            session.CreatePublisher("/tf_static", "tf2_msgs/msg/TFMessage", "RIHS01_abc", latched);
            Assert.Equal(new ZenohPublisherOptions(true, 1, 500), client.PublisherOptions.Last());
        }

        [Fact]
        public async Task BestEffortTransientLocalPublisherCachesWithoutHeartbeats()
        {
            var (session, client) = await OpenSession();
            var qos = new TransportQoS(TransportReliability.BestEffort, TransportDurability.TransientLocal,
                TransportHistory.KeepLast(5));
            session.CreatePublisher("/camera_info", "sensor_msgs/msg/CameraInfo", "RIHS01_abc", qos);
            Assert.Equal(new ZenohPublisherOptions(false, 5, 0), client.PublisherOptions.Last());
        }

        [Fact]
        public async Task KeepAllTransientLocalPublisherCachesAThousandSamples()
        {
            var (session, client) = await OpenSession();
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal,
                TransportHistory.KeepAll);
            session.CreatePublisher("/events", "std_msgs/msg/String", "RIHS01_abc", qos);
            Assert.Equal(new ZenohPublisherOptions(true, 1000, 500), client.PublisherOptions.Last());
        }

        [Fact]
        public async Task MatchedSubscriptionsFollowsTheZenohMatchingStatus()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            var handle = client.PublisherHandles.First();
            handle.Matching = false;
            Assert.False(pub.MatchedSubscriptions);
            handle.Matching = true;
            Assert.True(pub.MatchedSubscriptions);
            handle.Matching = null;
            Assert.Null(pub.MatchedSubscriptions);
        }

        /// <summary>
        /// A session whose router is gone reports unknown matching, unhealthy, a recoverable publish
        /// error, and refuses new entities.
        /// </summary>
        [Fact]
        public async Task SessionThatLostItsRouterReportsUnknownMatchingAndUnhealthy()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            var handle = client.PublisherHandles.First();
            handle.Matching = false;
            Assert.False(pub.MatchedSubscriptions);
            Assert.True(session.CheckHealth());

            handle.Matching = null;
            client.HealthOverride = false;
            client.PutShouldThrow = new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");

            Assert.Null(pub.MatchedSubscriptions);
            Assert.False(session.CheckHealth());
            Assert.False(session.IsConnected);
            var e = AssertTransportError(TransportErrorKind.SessionUnhealthy, () => pub.Publish(Bytes(1), 0, 0));
            Assert.True(e.IsRecoverable);
            AssertTransportError(TransportErrorKind.NotConnected,
                () => session.CreatePublisher("/x", "y", null, TransportQoS.SensorData));
        }

        [Fact]
        public async Task ClosedPublisherReportsUnknownAndClosesTheHandle()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/conduit/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            var handle = client.PublisherHandles.First();
            pub.Close();
            Assert.Null(pub.MatchedSubscriptions);
            Assert.Equal(1, handle.CloseCount);
        }

        [Fact]
        public void CreatePublisherWithoutOpenThrowsNotConnected()
        {
            var session = new ZenohTransportSession(new MockZenohClient());
            AssertTransportError(TransportErrorKind.NotConnected,
                () => session.CreatePublisher("/x", "y", null, TransportQoS.SensorData));
        }

        [Fact]
        public async Task PublishSendsAttachmentAndPayload()
        {
            var (session, client) = await OpenSession();
            var pub = session.CreatePublisher("/ios/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData);
            var payload = Bytes(0x00, 0x01, 0x00, 0x00, 0xDE, 0xAD, 0xBE, 0xEF);
            pub.Publish(payload, 1_000_000_000, 7);

            Assert.Single(client.Puts);
            var put = client.Puts[0];
            Assert.Equal(payload, put.Payload);
            Assert.Equal(33, put.Attachment?.Length);
        }

        [Fact]
        public async Task PublishAfterCloseThrowsPublisherClosed()
        {
            var (session, _) = await OpenSession();
            var pub = session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData);
            pub.Close();
            AssertTransportError(TransportErrorKind.PublisherClosed, () => pub.Publish(Array.Empty<byte>(), 0, 0));
        }

        [Fact]
        public async Task CloseSessionAlsoClosesPublishers()
        {
            var (session, _) = await OpenSession();
            var pub = session.CreatePublisher("/x", "std_msgs/msg/String", null, TransportQoS.SensorData);
            session.Close();
            Assert.False(pub.IsActive);
        }

        // MARK: - createSubscriber

        [Fact]
        public async Task CreateSubscriberRegistersKeyExpr()
        {
            var (session, client) = await OpenSession(Ros2Distro.Jazzy);
            byte[]? bytes = null;
            var sub = session.CreateSubscriber("/ios/imu", "sensor_msgs/msg/Imu", "RIHS01_abc", TransportQoS.SensorData,
                (data, _) => bytes = data);
            Assert.True(sub.IsActive);
            Assert.Single(client.Subscriptions);

            client.Deliver(new ZenohSample("ignored", Bytes(0x01, 0x02), null), client.Subscriptions[0].Key);
            Assert.Equal(Bytes(0x01, 0x02), bytes);
        }

        // MARK: - createSubscriber: Lyrical buffer endpoints

        private const string LyricalCloudKey = "0/e2e/points/sensor_msgs::msg::dds_::PointCloud2_/RIHS01_cloud";

        private static async Task<(ITransportSubscriber Sub, MockZenohClient Client, List<byte[]> Received)> SubscribeCloud(
            Ros2Distro wireMode, TransportQoS? qos = null)
        {
            var (session, client) = await OpenSession(wireMode);
            var received = new List<byte[]>();
            var sub = session.CreateSubscriber("/e2e/points", "sensor_msgs/msg/PointCloud2", "RIHS01_cloud",
                qos ?? TransportQoS.SensorData, (data, _) =>
                {
                    lock (received) received.Add(data);
                });
            return (sub, client, received);
        }

        [Fact]
        public async Task LyricalSubscriberAlsoListensOnTheCPUBufferGroupKey()
        {
            var (_, client, received) = await SubscribeCloud(Ros2Distro.Lyrical);
            Assert.Equal(new[] { LyricalCloudKey, LyricalCloudKey + "/_buf_cpu" }, client.Subscriptions.Select(s => s.Key));

            client.Deliver(new ZenohSample(LyricalCloudKey + "/_buf_cpu", Bytes(0x01), null), LyricalCloudKey + "/_buf_cpu");
            client.Deliver(new ZenohSample(LyricalCloudKey, Bytes(0x02), null), LyricalCloudKey);
            Assert.Equal(new[] { Bytes(0x01), Bytes(0x02) }, received);
        }

        [Fact]
        public async Task LyricalSubscriberAnnouncesItselfAsACPUOnlySubscription()
        {
            var (_, client, _) = await SubscribeCloud(Ros2Distro.Lyrical);
            Assert.Single(client.LivelinessDeclarations);
            var token = client.LivelinessDeclarations[0];
            Assert.StartsWith("@ros2_lv/0/mock-session-id/", token);
            Assert.EndsWith(
                "/MS/%/%/swift_ros2_node/%e2e%points/sensor_msgs::msg::dds_::PointCloud2_/RIHS01_cloud/"
                + "::,10:,:,:,,/backends:cpu:", token);
        }

        [Fact]
        public async Task RollingSubscriberUsesTheCPUBufferGroupKeyToo()
        {
            var (_, client, _) = await SubscribeCloud(Ros2Distro.Rolling);
            Assert.Equal(new[] { LyricalCloudKey, LyricalCloudKey + "/_buf_cpu" }, client.Subscriptions.Select(s => s.Key));
            Assert.Single(client.LivelinessDeclarations);
        }

        [Fact]
        public async Task LyricalTransientLocalSubscriberStaysOnTheTopicKey()
        {
            var (_, client, _) = await SubscribeCloud(Ros2Distro.Lyrical,
                new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(1)));
            Assert.Equal(new[] { LyricalCloudKey }, client.Subscriptions.Select(s => s.Key));
            var token = client.LivelinessDeclarations.First();
            Assert.Contains("/MS/", token);
            Assert.DoesNotContain("backends", token);
        }

        [Fact]
        public async Task PreLyricalSubscriberUsesOnlyTheTopicKey()
        {
            foreach (var distro in new[] { Ros2Distro.Jazzy, Ros2Distro.Kilted })
            {
                var (_, client, _) = await SubscribeCloud(distro);
                Assert.Equal(new[] { LyricalCloudKey }, client.Subscriptions.Select(s => s.Key));
                // Announced, but not as a buffer-aware subscription.
                Assert.Single(client.LivelinessDeclarations);
                Assert.DoesNotContain("backends", client.LivelinessDeclarations[0]);
            }
        }

        [Fact]
        public async Task ClosingALyricalSubscriberClosesBothSubscriptionsAndItsToken()
        {
            var client = new MockZenohClient();
            var (session, _) = await OpenSession(Ros2Distro.Lyrical, client);
            var sub = session.CreateSubscriber("/e2e/points", "sensor_msgs/msg/PointCloud2", "RIHS01_cloud",
                TransportQoS.SensorData, (_, __) => { });
            sub.Close();
            Assert.False(sub.IsActive);
            Assert.Equal(new[] { 1, 1 }, client.SubscriberHandles.Select(h => h.CloseCount));
            Assert.Equal(new[] { 1 }, client.LivelinessHandles.Select(h => h.CloseCount));
        }

        [Fact]
        public async Task FailedCPUBufferGroupSubscriptionClosesTheTopicSubscription()
        {
            var client = new MockZenohClient { SubscribeFailsAfter = 1 };
            var (session, _) = await OpenSession(Ros2Distro.Lyrical, client);
            Assert.ThrowsAny<Exception>(() => session.CreateSubscriber("/e2e/points", "sensor_msgs/msg/PointCloud2",
                "RIHS01_cloud", TransportQoS.SensorData, (_, __) => { }));
            Assert.Equal(new[] { 1 }, client.SubscriberHandles.Select(h => h.CloseCount));
            Assert.Empty(client.LivelinessDeclarations);
        }

        // MARK: - createSubscriber: transient-local late joiner

        private const string TfStaticKey = "0/tf_static/tf2_msgs::msg::dds_::TFMessage_/RIHS01_tf";

        private static readonly TransportQoS Latched =
            new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(1));

        private static async Task<(ITransportSubscriber Sub, MockZenohClient Client, List<byte[]> Received)> SubscribeTFStatic(
            Ros2Distro wireMode = Ros2Distro.Jazzy, TransportQoS? qos = null, MockZenohClient? client = null)
        {
            client ??= new MockZenohClient();
            var (session, _) = await OpenSession(wireMode, client);
            var received = new List<byte[]>();
            var sub = session.CreateSubscriber("/tf_static", "tf2_msgs/msg/TFMessage", "RIHS01_tf", qos ?? Latched,
                (data, _) =>
                {
                    lock (received) received.Add(data);
                });
            return (sub, client, received);
        }

        private static ZenohSample TfSample(byte tag, long seq) =>
            new ZenohSample(TfStaticKey, new[] { tag },
                new ZenohWireCodec(Ros2Distro.Jazzy).BuildAttachment(seq, seq * 1000, Enumerable.Repeat((byte)7, 16).ToArray()));

        [Fact]
        public async Task TransientLocalSubscriberQueriesThePublisherCaches()
        {
            foreach (var distro in new[] { Ros2Distro.Humble, Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical })
            {
                var (_, client, _) = await SubscribeTFStatic(distro);
                var query = client.HistoryQueries.First();
                const string humbleKey = "0/tf_static/tf2_msgs::msg::dds_::TFMessage_/TypeHashNotSupported";
                var key = distro == Ros2Distro.Humble ? humbleKey : TfStaticKey;
                Assert.Equal(new[] { key }, client.Subscriptions.Select(s => s.Key));
                Assert.Equal(key + "/@adv/**", query.KeyExpr);
                Assert.Equal("_anyke;_max=1", query.Parameters);
                Assert.Equal(ZenohTransportSession.HistoryQueryTimeoutMs, query.TimeoutMs);
            }
        }

        [Fact]
        public async Task KeepAllTransientLocalSubscriberAsksForTheWholeCache()
        {
            var (_, client, _) = await SubscribeTFStatic(qos:
                new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepAll));
            Assert.Equal("_anyke", client.HistoryQueries.First().Parameters);
        }

        [Fact]
        public async Task VolatileSubscriberDoesNotQueryHistory()
        {
            var (_, client, _) = await SubscribeTFStatic(qos: TransportQoS.SensorData);
            Assert.Empty(client.HistoryQueries);
        }

        [Fact]
        public async Task CachedSamplesArriveBeforeLiveOnesWithoutDuplicates()
        {
            var (_, client, received) = await SubscribeTFStatic();
            var query = client.HistoryQueries.First();

            client.Deliver(TfSample(2, 2), TfStaticKey);
            query.Reply(TfSample(1, 1));
            query.Reply(TfSample(2, 2));
            query.ReplyError("ignored");
            Assert.Empty(received);

            query.Finish();
            Assert.Equal(new[] { Bytes(1), Bytes(2) }, received);

            client.Deliver(TfSample(3, 3), TfStaticKey);
            Assert.Equal(new[] { Bytes(1), Bytes(2), Bytes(3) }, received);
        }

        [Fact]
        public async Task AFailedHistoryQueryLeavesTheLiveSubscription()
        {
            var client = new MockZenohClient
            {
                GetHistoryShouldThrow = new ZenohException(ZenohErrorKind.SessionDisconnected, "lost"),
            };
            var (sub, _, received) = await SubscribeTFStatic(client: client);
            Assert.True(sub.IsActive);
            client.Deliver(TfSample(1, 1), TfStaticKey);
            Assert.Equal(new[] { Bytes(1) }, received);
        }

        [Fact]
        public async Task ClosedTransientLocalSubscriberIgnoresALateHistory()
        {
            var (sub, client, received) = await SubscribeTFStatic();
            var query = client.HistoryQueries.First();
            sub.Close();
            query.Reply(TfSample(1, 1));
            query.Finish();
            Assert.Empty(received);
        }

        // MARK: - Node identity

        /// <summary>The node part of a token: <c>&lt;node_id&gt;/&lt;entity_id&gt;/&lt;kind&gt;/%/&lt;node_ns&gt;/&lt;node_name&gt;</c>.</summary>
        private static (string NodeId, string EntityId, string Kind, string Node) NodePart(string token)
        {
            var parts = token.Split('/');
            return (parts[3], parts[4], parts[5], parts.Length > 8 ? $"{parts[7]}/{parts[8]}" : "");
        }

        [Fact]
        public async Task TopicsAreAnnouncedUnderTheirNode()
        {
            var (session, client) = await OpenSession(Ros2Distro.Lyrical);
            session.CreatePublisher("/e2e_s3/chatter", "std_msgs/msg/String", "RIHS01_str",
                new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, TransportHistory.KeepLast(10)),
                "ref_node", "/e2e_s3");
            session.CreateSubscriber("/e2e_s3/imu_in", "sensor_msgs/msg/Imu", "RIHS01_imu",
                new TransportQoS(TransportReliability.BestEffort, TransportDurability.Volatile, TransportHistory.KeepLast(5)),
                "ref_node", "/e2e_s3", (_, __) => { });
            session.CreateServiceServer("/e2e_s3/trigger", "std_srvs/srv/Trigger", null, null, "RIHS01_trigger",
                new TransportQoS(), "ref_node", "/e2e_s3", req => Task.FromResult(req));

            var tokens = client.LivelinessDeclarations;
            Assert.Equal(3, tokens.Count);
            Assert.Equal(
                $"@ros2_lv/0/mock-session-id/{NodePart(tokens[0]).NodeId}/{NodePart(tokens[0]).EntityId}/MP/%/%e2e_s3/"
                + "ref_node/%e2e_s3%chatter/std_msgs::msg::dds_::String_/RIHS01_str/::,10:,:,:,,",
                tokens[0]);
            Assert.EndsWith(
                "/MS/%/%e2e_s3/ref_node/%e2e_s3%imu_in/sensor_msgs::msg::dds_::Imu_/RIHS01_imu/2::,5:,:,:,,"
                + "/backends:cpu:", tokens[1]);
            Assert.Contains("/SS/%/%e2e_s3/ref_node/%e2e_s3%trigger/", tokens[2]);
            // One node: one node id, a distinct entity id per entity.
            Assert.Single(tokens.Select(t => NodePart(t).NodeId).Distinct());
            Assert.Equal(3, tokens.Select(t => NodePart(t).EntityId).Distinct().Count());
        }

        [Fact]
        public async Task TopicsOfAnotherNodeGetAnotherNodeId()
        {
            var (session, client) = await OpenSession();
            foreach (var node in new[] { "a", "b", "a" })
                session.CreatePublisher("/chatter", "std_msgs/msg/String", "RIHS01_str", TransportQoS.SensorData, node, "/");
            var ids = client.LivelinessDeclarations.Select(t => NodePart(t).NodeId).ToList();
            Assert.Equal(ids[0], ids[2]);
            Assert.NotEqual(ids[0], ids[1]);
            Assert.Equal(new[] { "%/a", "%/b", "%/a" }, client.LivelinessDeclarations.Select(t => NodePart(t).Node));
        }

        [Fact]
        public async Task TopicWithoutANodeBelongsToTheDefaultNode()
        {
            var (session, client) = await OpenSession();
            session.CreatePublisher("/e2e/imu", "sensor_msgs/msg/Imu", "RIHS01_imu", TransportQoS.SensorData);
            Assert.Contains("/MP/%/%/swift_ros2_node/%e2e%imu/", client.LivelinessDeclarations[0]);
        }

        [Fact]
        public async Task RegisteredNodeDeclaresItsNodeTokenOnce()
        {
            var (session, client) = await OpenSession(Ros2Distro.Lyrical);
            session.RegisterNode("ref_node", "/e2e_s3");
            session.RegisterNode("ref_node", "/e2e_s3/");
            session.CreatePublisher("/e2e_s3/chatter", "std_msgs/msg/String", "RIHS01_str", TransportQoS.SensorData,
                "ref_node", "/e2e_s3");

            Assert.Equal(2, client.LivelinessDeclarations.Count);
            var nodeToken = client.LivelinessDeclarations[0];
            var nodeId = NodePart(nodeToken).NodeId;
            Assert.Equal($"@ros2_lv/0/mock-session-id/{nodeId}/{nodeId}/NN/%/%e2e_s3/ref_node", nodeToken);
            Assert.Equal(nodeId, NodePart(client.LivelinessDeclarations[1]).NodeId);

            // The token goes with the last registration.
            session.UnregisterNode("ref_node", "/e2e_s3");
            Assert.Equal(0, client.LivelinessHandles[0].CloseCount);
            session.UnregisterNode("ref_node", "/e2e_s3");
            Assert.Equal(1, client.LivelinessHandles[0].CloseCount);
            session.UnregisterNode("ref_node", "/e2e_s3");
            Assert.Equal(1, client.LivelinessHandles[0].CloseCount);

            // A node registered again under the same name is a new node.
            session.RegisterNode("ref_node", "/e2e_s3");
            Assert.Equal(3, client.LivelinessDeclarations.Count);
            Assert.NotEqual(nodeId, NodePart(client.LivelinessDeclarations[2]).NodeId);
        }

        [Fact]
        public async Task RootNamespaceNodeToken()
        {
            var (session, client) = await OpenSession();
            session.RegisterNode("talker", "/");
            var nodeId = NodePart(client.LivelinessDeclarations[0]).NodeId;
            Assert.Equal(new[] { $"@ros2_lv/0/mock-session-id/{nodeId}/{nodeId}/NN/%/%/talker" },
                client.LivelinessDeclarations);
        }

        [Fact]
        public void RegisterNodeOnAClosedSessionDeclaresNothing()
        {
            var client = new MockZenohClient();
            var session = new ZenohTransportSession(client);
            session.RegisterNode("talker", "/");
            Assert.Empty(client.LivelinessDeclarations);
        }

        [Fact]
        public async Task ClosingTheSessionWithdrawsNodeTokens()
        {
            var (session, client) = await OpenSession();
            session.RegisterNode("talker", "/");
            session.Close();
            Assert.Equal(new[] { 1 }, client.LivelinessHandles.Select(h => h.CloseCount));
        }

        // MARK: - Type hash in topic keys

        /// <summary>On Jazzy and later a type without a hash omits the hash segment, as services do.</summary>
        [Fact]
        public async Task TopicWithoutAHashOmitsTheHashSegmentLikeAService()
        {
            foreach (var distro in new[] { Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical })
            {
                var (session, client) = await OpenSession(distro);
                session.CreatePublisher("/e2e_s3/raw", "pkg/msg/Raw", null, TransportQoS.SensorData);
                session.CreateSubscriber("/e2e_s3/raw", "pkg/msg/Raw", null, TransportQoS.SensorData, (_, __) => { });
                session.CreateServiceServer("/e2e_s3/srv", "pkg/srv/Srv", null, null, new TransportQoS(),
                    req => Task.FromResult(req));

                Assert.Equal(new[] { "0/e2e_s3/raw/pkg::msg::dds_::Raw_" }, client.PublisherDeclarations);
                Assert.Equal("0/e2e_s3/raw/pkg::msg::dds_::Raw_", client.Subscriptions.First().Key);
                Assert.Equal(new[] { "0/e2e_s3/srv/pkg::srv::dds_::Srv_" }, client.QueryableDeclarations.Select(q => q.Key));
                var tokens = client.LivelinessDeclarations;
                Assert.EndsWith("/MP/%/%/swift_ros2_node/%e2e_s3%raw/pkg::msg::dds_::Raw_/::,10:,:,:,,", tokens[0]);
                Assert.Contains("/MS/%/%/swift_ros2_node/%e2e_s3%raw/pkg::msg::dds_::Raw_/::,10:,:,:,,", tokens[1]);
                Assert.EndsWith("/SS/%/%/swift_ros2_node/%e2e_s3%srv/pkg::srv::dds_::Srv_/::,10:,:,:,,", tokens[2]);
                Assert.DoesNotContain(tokens, t => t.Contains("TypeHashNotSupported"));
            }
        }

        /// <summary>Humble keys and announces every topic with <c>TypeHashNotSupported</c>.</summary>
        [Fact]
        public async Task HumbleTopicUsesThePlaceholderHash()
        {
            foreach (var hash in new[] { "RIHS01_abc", null })
            {
                var (session, client) = await OpenSession(Ros2Distro.Humble);
                session.CreatePublisher("/e2e_s3/imu", "sensor_msgs/msg/Imu", hash, TransportQoS.SensorData);
                Assert.Equal(new[] { "0/e2e_s3/imu/sensor_msgs::msg::dds_::Imu_/TypeHashNotSupported" },
                    client.PublisherDeclarations);
                Assert.EndsWith("/sensor_msgs::msg::dds_::Imu_/TypeHashNotSupported/::,10:,:,:,,",
                    client.LivelinessDeclarations[0]);
            }
        }

        // MARK: - Publisher GID

        /// <summary>Every publisher sends the GID rmw_zenoh_cpp derives from its MP token.</summary>
        [Fact]
        public async Task EveryPublisherSendsTheGidOfItsToken()
        {
            var (session, client) = await OpenSession(Ros2Distro.Lyrical);
            var publishers = new List<ITransportPublisher>();
            foreach (var (topic, node) in new[] { ("/e2e_s3/dup", "a"), ("/e2e_s3/dup", "b"), ("/e2e_s3/imu", "a") })
            {
                var pub = session.CreatePublisher(topic, "std_msgs/msg/String", "RIHS01_str", TransportQoS.SensorData,
                    node, "/e2e_s3");
                pub.Publish(Bytes(0, 1, 0, 0), 1, 0);
                publishers.Add(pub);
            }
            var gids = client.Puts.Select(p => p.Attachment!.Skip(17).Take(16).ToArray()).ToList();
            Assert.Equal(3, gids.Count);
            Assert.Equal(3, gids.Select(Convert.ToBase64String).Distinct().Count());
            Assert.Equal(client.LivelinessDeclarations.Select(ZenohWireCodec.EntityGid), gids);
        }

        /// <summary>A GID manager given to the session gives every publisher its GID.</summary>
        [Fact]
        public async Task GidManagerGivesEveryPublisherItsGid()
        {
            var client = new MockZenohClient();
            var gidManager = new GIDManager();
            var session = new ZenohTransportSession(client, gidManager: gidManager);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: Ros2Distro.Jazzy));
            foreach (var topic in new[] { "/a", "/b" })
            {
                var pub = session.CreatePublisher(topic, "std_msgs/msg/String", "RIHS01_str", TransportQoS.SensorData);
                pub.Publish(Bytes(0, 1, 0, 0), 1, 0);
            }
            Assert.Equal(new[] { gidManager.GetOrCreateGid(), gidManager.GetOrCreateGid() },
                client.Puts.Select(p => p.Attachment!.Skip(17).Take(16).ToArray()));
        }
    }
}
