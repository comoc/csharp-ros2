// Port of swift-ros2 Tests/SwiftROS2TransportTests/DDSTopicGraphTests.swift
// The wire DDS topic graph: `DCPSPublication` writers, attributed to nodes through
// `ros_discovery_info` records and the in-process registry.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;
using NodeEntities = CSharpROS2.Transport.ParticipantEntitiesInfo.NodeEntities;
using Rel = CSharpROS2.Transport.DDSDiscoveredPublication.ReliabilityKind;
using Dur = CSharpROS2.Transport.DDSDiscoveredPublication.DurabilityKind;

namespace CSharpROS2.Tests.Transport
{
    public class DDSTopicGraphTests
    {
        private const string StringType = "std_msgs::msg::dds_::String_";

        // MARK: - Topics, types and QoS

        [Fact]
        public async Task OnlyRTTopicsAreListedWithROSNamesAndTypes()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(new[]
                {
                    Publication(participant, 1, "rt/kachaka/mapping/map", "nav_msgs::msg::dds_::OccupancyGrid_"),
                    Publication(participant, 2, "rq/add_two_intsRequest", "example_interfaces::srv::dds_::AddTwoInts_Request_"),
                    Publication(participant, 3, "rr/add_two_intsReply", "example_interfaces::srv::dds_::AddTwoInts_Response_"),
                    Publication(participant, 4, "ros_discovery_info", ParticipantEntitiesInfo.DdsTypeName),
                    Publication(participant, 5, "chatter", StringType),
                    Publication(participant, 6, "rt/", StringType),
                    Publication(participant, 7, "rt/fibonacci/_action/feedback", "example_interfaces::action::dds_::Fibonacci_FeedbackMessage_"),
                    Publication(participant, 8, "rt/fibonacci/_action/status", "action_msgs::msg::dds_::GoalStatusArray_"),
                    Publication(participant, 9, "rt/odd", "NotADDSName"),
                }, new[] { participant });

                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new HashSet<string>
                {
                    "/kachaka/mapping/map nav_msgs/msg/OccupancyGrid",
                    "/fibonacci/_action/feedback example_interfaces/action/Fibonacci_FeedbackMessage",
                    "/fibonacci/_action/status action_msgs/msg/GoalStatusArray",
                    "/odd NotADDSName",
                }, endpoints.Select(e => $"{e.TopicName} {e.TypeName}").ToHashSet());
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task QoSMapsToWhatAReaderCanRequest()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                var cases = new[]
                {
                    (Rel.Reliable, Dur.Volatile), (Rel.Reliable, Dur.TransientLocal), (Rel.Reliable, Dur.Transient),
                    (Rel.Reliable, Dur.Persistent), (Rel.BestEffort, Dur.Volatile), (Rel.Unknown, Dur.Unknown),
                };
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    cases.Select((qos, index) => Publication(participant, (uint)(index + 1), $"rt/qos{index}", StringType,
                        qos.Item1, qos.Item2)).ToArray(),
                    new[] { participant });

                var byTopic = (await session.PublisherEndpointsAsync()).ToDictionary(e => e.TopicName);
                var expected = new[]
                {
                    (TransportReliability.Reliable, TransportDurability.Volatile),
                    (TransportReliability.Reliable, TransportDurability.TransientLocal),
                    (TransportReliability.Reliable, TransportDurability.TransientLocal),
                    (TransportReliability.Reliable, TransportDurability.TransientLocal),
                    (TransportReliability.BestEffort, TransportDurability.Volatile),
                    (TransportReliability.BestEffort, TransportDurability.Volatile),
                };
                for (int index = 0; index < expected.Length; index++)
                {
                    var endpoint = byTopic[$"/qos{index}"];
                    Assert.Equal(expected[index].Item1, endpoint.Reliability);
                    Assert.Equal(expected[index].Item2, endpoint.Durability);
                }
            }
            finally
            {
                session.Close();
            }
        }

        // MARK: - Node attribution

        [Fact]
        public async Task UnattributedWriterKeepsTheUnknownStrings()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(participant, 1, "rt/chatter", StringType) }, new[] { participant });

                var endpoint = (await session.PublisherEndpointsAsync()).First();
                Assert.Equal("_NODE_NAME_UNKNOWN_", endpoint.NodeName);
                Assert.Equal("_NODE_NAMESPACE_UNKNOWN_", endpoint.NodeNamespace);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task RemoteWriterIsAttributedFromItsRecord()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                var writer = Guid(participant, 0x103);
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(new[]
                {
                    Publication(participant, 0x103, "rt/ns/chatter", StringType),
                    Publication(participant, 0x203, "rt/ns/other", StringType),
                }, new[] { participant });
                DeliverRecord(client, new ParticipantEntitiesInfo(participant, new[]
                {
                    new NodeEntities("/ns", "talker", new[] { Guid(participant, 0x104) }, new[] { writer }),
                }), 16);

                var byTopic = (await session.PublisherEndpointsAsync()).ToDictionary(e => e.TopicName);
                Assert.Equal("talker", byTopic["/ns/chatter"].NodeName);
                Assert.Equal("/ns", byTopic["/ns/chatter"].NodeNamespace);
                Assert.Equal("_NODE_NAME_UNKNOWN_", byTopic["/ns/other"].NodeName); // a writer the record does not list
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public Task HumbleRecordWith24ByteGidsAttributesOnAJazzySession() => AssertRecordAttributes(Ros2Distro.Jazzy, 24);

        [Fact]
        public Task JazzyRecordWith16ByteGidsAttributesOnAHumbleSession() => AssertRecordAttributes(Ros2Distro.Humble, 16);

        [Fact]
        public Task HumbleRecordAttributesOnAHumbleSession() => AssertRecordAttributes(Ros2Distro.Humble, 24);

        [Fact]
        public async Task ANewerRecordReplacesTheParticipantsPreviousOne()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                var writer = Guid(participant, 0x103);
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(participant, 0x103, "rt/chatter", StringType) }, new[] { participant });
                DeliverRecord(client, new ParticipantEntitiesInfo(participant,
                    new[] { new NodeEntities("/", "a", null, new[] { writer }) }), 16);
                DeliverRecord(client, new ParticipantEntitiesInfo(participant,
                    new[] { new NodeEntities("/", "b", null, new[] { writer }) }), 16);

                Assert.Equal("b", (await session.PublisherEndpointsAsync()).First().NodeName);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task MalformedRecordsAreIgnored()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                var writer = Guid(participant, 0x103);
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(participant, 0x103, "rt/chatter", StringType) }, new[] { participant });
                var record = new ParticipantEntitiesInfo(participant,
                    new[] { new NodeEntities("/", "talker", null, new[] { writer }) });
                var encoded = record.Encode(16);
                // Trailing bytes, a truncated record and garbage.
                client.Deliver(ParticipantEntitiesInfo.TopicName, encoded.Concat(new byte[] { 1, 2, 3, 4 }).ToArray(), 0);
                client.Deliver(ParticipantEntitiesInfo.TopicName, encoded.Take(encoded.Length - 5).ToArray(), 0);
                client.Deliver(ParticipantEntitiesInfo.TopicName, new byte[] { 0xFF, 0x00 }, 0);

                Assert.Equal("_NODE_NAME_UNKNOWN_", (await session.PublisherEndpointsAsync()).First().NodeName);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task RecordsOfParticipantsThatLeftArePruned()
        {
            var (session, client) = await OpenSession();
            try
            {
                var staying = RemoteParticipant();
                var leaving = RemoteParticipant();
                var readerOnly = RemoteParticipant();
                foreach (var participant in new[] { staying, leaving, readerOnly })
                {
                    DeliverRecord(client, new ParticipantEntitiesInfo(participant,
                        new[] { new NodeEntities("/", "n", null, new[] { Guid(participant, 0x103) }) }), 16);
                }
                AssertParticipants(session, staying, leaving, readerOnly);

                // `readerOnly` has no writer listed but is still a participant of the domain.
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(staying, 0x103, "rt/chatter", StringType) }, new[] { staying, readerOnly });
                await session.PublisherEndpointsAsync();
                AssertParticipants(session, staying, readerOnly);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>
        /// A participant discovered after the snapshot was read, whose record arrives before the read prunes,
        /// keeps its record: the snapshot could not have listed it.
        /// </summary>
        [Fact]
        public async Task ARecordReceivedDuringTheSnapshotReadIsNotPruned()
        {
            var (session, client) = await OpenSession();
            try
            {
                var newcomer = RemoteParticipant();
                var writer = Guid(newcomer, 0x103);
                var record = new ParticipantEntitiesInfo(newcomer,
                    new[] { new NodeEntities("/", "late", null, new[] { writer }) });
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot();
                client.OnDiscoverySnapshot = () =>
                {
                    client.OnDiscoverySnapshot = null;
                    client.Deliver(ParticipantEntitiesInfo.TopicName, record.Encode(16), 0);
                };

                await session.PublisherEndpointsAsync();
                AssertParticipants(session, newcomer);

                // The next read lists the newcomer's writer under its node.
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(newcomer, 0x103, "rt/chatter", StringType) }, new[] { newcomer });
                Assert.Equal("late", (await session.PublisherEndpointsAsync()).First().NodeName);

                // Once a later snapshot no longer lists it, its record goes.
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot();
                await session.PublisherEndpointsAsync();
                AssertParticipants(session);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task AWritersParticipantCountsAsPresentEvenWhenNotListed()
        {
            var (session, client) = await OpenSession();
            try
            {
                var participant = RemoteParticipant();
                DeliverRecord(client, new ParticipantEntitiesInfo(participant,
                    new[] { new NodeEntities("/", "talker", null, new[] { Guid(participant, 0x103) }) }), 16);
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(participant, 0x103, "rt/chatter", StringType) }, Array.Empty<byte[]>());

                Assert.Equal("talker", (await session.PublisherEndpointsAsync()).First().NodeName);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task OwnWritersAreAttributedThroughTheRegistryWithoutARecord()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("talker", "/ns");
                session.CreatePublisher("/ns/chatter", "std_msgs/msg/String", null, TransportQoS.Default, "talker", "/ns");
                var writer = client.CreatedWriterHandles.First(h => h.Topic == "rt/ns/chatter").Guid;
                var participant = client.ParticipantGuidValue!;
                // The mock does not loop the session's own record back to its reader.
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(writer, participant, "rt/ns/chatter") }, new[] { participant });

                var endpoint = (await session.PublisherEndpointsAsync()).First();
                Assert.Equal("/ns/chatter", endpoint.TopicName);
                Assert.Equal("talker", endpoint.NodeName);
                Assert.Equal("/ns", endpoint.NodeNamespace);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task WritersOfAnotherSessionInTheProcessAreAttributed()
        {
            var (observer, observerClient) = await OpenSession();
            try
            {
                var (other, otherClient) = await OpenSession();
                other.RegisterNode("sensor", "/robot");
                other.CreatePublisher("/robot/imu", "sensor_msgs/msg/Imu", null, TransportQoS.Default, "sensor", "/robot");
                var writer = otherClient.CreatedWriterHandles.First(h => h.Topic == "rt/robot/imu").Guid;
                var otherParticipant = otherClient.ParticipantGuidValue!;
                observerClient.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(writer, otherParticipant, "rt/robot/imu", "sensor_msgs::msg::dds_::Imu_") },
                    new[] { otherParticipant });

                Assert.Equal("sensor", (await observer.PublisherEndpointsAsync()).First().NodeName);

                // Once the other session closes, its writers are no longer attributed from it.
                other.Close();
                Assert.False(DDSInProcessNodeRegistry.Shared.Contains(other.Graph));
                Assert.Equal("_NODE_NAME_UNKNOWN_", (await observer.PublisherEndpointsAsync()).First().NodeName);
            }
            finally
            {
                observer.Close();
            }
        }

        // MARK: - The ros_discovery_info reader

        [Fact]
        public async Task ReaderIsOpenedAtOpenAndClosedAtClose()
        {
            var (session, client) = await OpenSession();
            var reader = client.Readers.First(r => r.Topic == "ros_discovery_info");
            Assert.Equal(ParticipantEntitiesInfo.DdsTypeName, reader.Type);
            Assert.Equal(DDSBridgeQoSConfig.ReliabilityKind.Reliable, reader.Qos.Reliability);
            Assert.Equal(DDSBridgeQoSConfig.DurabilityKind.TransientLocal, reader.Qos.Durability);
            Assert.Equal(DDSBridgeQoSConfig.HistoryKindValue.KeepAll, reader.Qos.HistoryKind);
            Assert.Equal(ParticipantEntitiesInfo.UserData(Ros2Distro.Jazzy), reader.UserData);
            var handle = client.CreatedReaderHandles.First(h => h.Topic == "ros_discovery_info");
            Assert.True(handle.IsActive);
            Assert.True(DDSInProcessNodeRegistry.Shared.Contains(session.Graph));

            session.Close();
            Assert.False(handle.IsActive);
            Assert.False(DDSInProcessNodeRegistry.Shared.Contains(session.Graph));
        }

        [Fact]
        public async Task ReaderIsNotRecordedAsANodeEndpoint()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("talker", "/");
                var record = ParticipantEntitiesInfo.Decode(client.LastWritten("ros_discovery_info")!, 16);
                Assert.Equal(new[] { new NodeEntities("/", "talker") }, record.Nodes);
            }
            finally
            {
                session.Close();
            }
        }

        // MARK: - Threading and errors

        /// <summary>
        /// Adaptation of Swift's graph-queue test: there is no dispatch queue in C#; reads run on the thread
        /// pool, one at a time.
        /// </summary>
        [Fact]
        public async Task ReadsRunOnTheThreadPoolOneAtATime()
        {
            var (session, client) = await OpenSession();
            try
            {
                int active = 0, maxActive = 0;
                bool? onPool = null;
                client.OnDiscoverySnapshot = () =>
                {
                    onPool = Thread.CurrentThread.IsThreadPoolThread;
                    var now = Interlocked.Increment(ref active);
                    lock (client) maxActive = Math.Max(maxActive, now);
                    Thread.Sleep(20);
                    Interlocked.Decrement(ref active);
                };

                await Task.WhenAll(Enumerable.Range(0, 5).Select(_ => session.PublisherEndpointsAsync()));
                Assert.True(onPool);
                Assert.Equal(1, maxActive);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task NotConnectedBeforeOpenAndAfterClose()
        {
            var unopened = new DDSTransportSession(new MockDDSClient());
            await AssertThrowsNotConnected(() => unopened.PublisherEndpointsAsync());

            var (session, _) = await OpenSession();
            session.Close();
            await AssertThrowsNotConnected(() => session.PublisherEndpointsAsync());
        }

        [Fact]
        public async Task ClientErrorsMap()
        {
            var (session, client) = await OpenSession();
            try
            {
                client.DiscoverySnapshotError = new DDSException(DDSErrorKind.NotConnected);
                await AssertThrowsNotConnected(() => session.PublisherEndpointsAsync());

                client.DiscoverySnapshotError = new DDSException(DDSErrorKind.DiscoveryFailed, "builtin reader");
                var e = await Assert.ThrowsAsync<TransportException>(() => session.PublisherEndpointsAsync());
                Assert.Equal(TransportErrorKind.SessionUnhealthy, e.Kind);
                Assert.Contains("builtin reader", e.Detail);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>A client without discovery access (Swift's protocol defaults) lists nothing.</summary>
        private sealed class Plain : IDDSClient
        {
            public bool IsAvailable => true;
            public void CreateSession(int domainId, DDSBridgeDiscoveryConfig discoveryConfig) { }
            public void DestroySession() { }
            public bool IsConnected() => true;
            public string? GetSessionId() => "plain";
            public IDDSWriterHandle CreateRawWriter(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData) =>
                new MockDDSWriterHandle(topicName);
            public void WriteRawCDR(IDDSWriterHandle writer, byte[] data, ulong timestamp) { }
            public void DestroyWriter(IDDSWriterHandle writer) { }
            public int? PublicationMatchedCount(IDDSWriterHandle writer) => null;
            public IDDSReaderHandle CreateRawReader(string topicName, string typeName, DDSBridgeQoSConfig qos,
                string? userData, Action<byte[], ulong> handler) => new MockDDSReaderHandle(topicName);
            public void DestroyReader(IDDSReaderHandle reader) { }
            public bool IsPublicationMatched(IDDSWriterHandle writer) => true;
            public bool IsSubscriptionMatched(IDDSReaderHandle reader) => true;
            public byte[]? ParticipantGUID() => null;
            public byte[]? WriterGUID(IDDSWriterHandle writer) => null;
            public byte[]? ReaderGUID(IDDSReaderHandle reader) => null;
            public DDSDiscoverySnapshot DiscoverySnapshot() => new DDSDiscoverySnapshot();
        }

        [Fact]
        public async Task DefaultClientReportsNoPublishers()
        {
            var session = new DDSTransportSession(new Plain());
            await session.OpenAsync(TransportConfig.DdsMulticast());
            try
            {
                Assert.Empty(await session.PublisherEndpointsAsync());
            }
            finally
            {
                session.Close();
            }
        }

        // MARK: - Record decoding

        [Fact]
        public void DecodeReceivedAcceptsEitherGidSizeAndAnnouncedPadding()
        {
            var participant = RemoteParticipant();
            var info = new ParticipantEntitiesInfo(participant, new[]
            {
                new NodeEntities("/ns", "n", new[] { Guid(participant, 4) }, new[] { Guid(participant, 3) }),
            });
            var padded24 = new ParticipantEntitiesInfo(participant.Concat(Pad8).ToArray(), new[]
            {
                new NodeEntities("/ns", "n", new[] { Guid(participant, 4).Concat(Pad8).ToArray() },
                    new[] { Guid(participant, 3).Concat(Pad8).ToArray() }),
            });

            Assert.Equal(info, ParticipantEntitiesInfo.DecodeReceived(info.Encode(16), 16));
            Assert.Equal(info, ParticipantEntitiesInfo.DecodeReceived(info.Encode(16), 24));
            Assert.Equal(padded24, ParticipantEntitiesInfo.DecodeReceived(info.Encode(24), 16));
            Assert.Equal(padded24, ParticipantEntitiesInfo.DecodeReceived(info.Encode(24), 24));

            // Padding announced in the encapsulation options is allowed, other trailing bytes are not.
            var withPadding = info.Encode(16).Concat(new byte[] { 0, 0 }).ToArray();
            withPadding[3] = 2;
            Assert.Equal(info, ParticipantEntitiesInfo.DecodeReceived(withPadding, 16));
            Assert.Null(ParticipantEntitiesInfo.DecodeReceived(info.Encode(16).Concat(new byte[] { 0, 0 }).ToArray(), 16));
            Assert.Null(ParticipantEntitiesInfo.DecodeReceived(new byte[] { 0, 1, 0, 0, 1 }, 16));
        }

        // MARK: - Helpers

        private static readonly byte[] Pad8 = new byte[8];

        private static async Task<(DDSTransportSession, MockDDSClient)> OpenSession(Ros2Distro distro = Ros2Distro.Jazzy)
        {
            var prefix = RandomPrefix();
            var client = new MockDDSClient
            {
                EntityGuidPrefix = prefix,
                ParticipantGuidValue = prefix.Concat(new byte[] { 0x00, 0x00, 0x01, 0xC1 }).ToArray(),
            };
            var session = new DDSTransportSession(client);
            await session.OpenAsync(new TransportConfig(TransportType.Dds, wireMode: distro));
            return (session, client);
        }

        private static async Task AssertRecordAttributes(Ros2Distro sessionDistro, int gidSize)
        {
            var (session, client) = await OpenSession(sessionDistro);
            try
            {
                var participant = RemoteParticipant();
                var writer = Guid(participant, 0x103);
                client.DiscoverySnapshotValue = new DDSDiscoverySnapshot(
                    new[] { Publication(participant, 0x103, "rt/chatter", StringType) }, new[] { participant });
                DeliverRecord(client, new ParticipantEntitiesInfo(participant,
                    new[] { new NodeEntities("/h", "talker", null, new[] { writer }) }), gidSize);

                var endpoint = (await session.PublisherEndpointsAsync()).First();
                Assert.Equal("talker", endpoint.NodeName);
                Assert.Equal("/h", endpoint.NodeNamespace);
            }
            finally
            {
                session.Close();
            }
        }

        private static void AssertParticipants(DDSTransportSession session, params byte[][] expected) =>
            Assert.True(session.DiscoveryInfo.ParticipantsWithRecords.SetEquals(expected),
                "unexpected participants with records");

        private static void DeliverRecord(MockDDSClient client, ParticipantEntitiesInfo info, int gidSize) =>
            client.Deliver(ParticipantEntitiesInfo.TopicName, info.Encode(gidSize), 0);

        private static async Task AssertThrowsNotConnected(Func<Task> body)
        {
            var e = await Assert.ThrowsAsync<TransportException>(body);
            Assert.Equal(TransportErrorKind.NotConnected, e.Kind);
        }

        private static byte[] RandomPrefix()
        {
            var prefix = new byte[12];
            using (var rng = RandomNumberGenerator.Create()) rng.GetBytes(prefix);
            return prefix;
        }

        /// <summary>A remote participant's GUID: a random 12-byte prefix and the participant entity id.</summary>
        private static byte[] RemoteParticipant() => RandomPrefix().Concat(new byte[] { 0x00, 0x00, 0x01, 0xC1 }).ToArray();

        /// <summary>The GUID of entity <paramref name="entityId"/> of <paramref name="participant"/>.</summary>
        private static byte[] Guid(byte[] participant, uint entityId) =>
            participant.Take(12).Concat(new[] { (byte)(entityId >> 24), (byte)(entityId >> 16), (byte)(entityId >> 8), (byte)entityId }).ToArray();

        private static DDSDiscoveredPublication Publication(byte[] participant, uint entityId, string topic, string type,
            Rel reliability = Rel.Reliable, Dur durability = Dur.Volatile) =>
            new DDSDiscoveredPublication(Guid(participant, entityId), participant, topic, type, reliability, durability);

        private static DDSDiscoveredPublication Publication(byte[] guid, byte[] participant, string topic,
            string type = StringType) =>
            new DDSDiscoveredPublication(guid, participant, topic, type, Rel.Reliable, Dur.Volatile);
    }
}
