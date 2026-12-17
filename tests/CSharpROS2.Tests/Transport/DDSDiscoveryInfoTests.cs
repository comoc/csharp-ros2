// Port of swift-ros2 Tests/SwiftROS2TransportTests/DDSDiscoveryInfoTests.swift
// The `ros_discovery_info` record (`rmw_dds_common/msg/ParticipantEntitiesInfo`) and when the wire
// DDS session publishes it.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;
using NodeEntities = CSharpROS2.Transport.ParticipantEntitiesInfo.NodeEntities;

namespace CSharpROS2.Tests.Transport
{
    public class DDSDiscoveryInfoTests
    {
        // MARK: - Encoding (golden bytes)

        // Each golden sample is a `ros_discovery_info` record that an rmw_cyclonedds_cpp participant
        // published: an rclpy node `/golden/golden_node` with one publisher, one subscription and the default
        // parameter services, captured with a raw CycloneDDS reader.

        /// <summary>Jazzy (rmw_cyclonedds_cpp 2.2.3, CycloneDDS 0.10.5): 16-byte gids.</summary>
        [Fact]
        public void EncodeMatchesJazzyGolden()
        {
            var info = GoldenInfo("0110eeaabf19d1f7cb203cb1",
                new[] { "0904", "0b04", "0d04", "0f04", "1104", "1304", "1504", "1704" },
                new[] { "0603", "0703", "0803", "0a03", "0c03", "0e03", "1003", "1203", "1403", "1603" });
            var golden = Bytes(
                "000100000110eeaabf19d1f7cb203cb1000001c101000000080000002f676f6c64656e000c000000676f6c64656e5f6e",
                "6f646500080000000110eeaabf19d1f7cb203cb1000009040110eeaabf19d1f7cb203cb100000b040110eeaabf19d1f7",
                "cb203cb100000d040110eeaabf19d1f7cb203cb100000f040110eeaabf19d1f7cb203cb1000011040110eeaabf19d1f7",
                "cb203cb1000013040110eeaabf19d1f7cb203cb1000015040110eeaabf19d1f7cb203cb1000017040a0000000110eeaa",
                "bf19d1f7cb203cb1000006030110eeaabf19d1f7cb203cb1000007030110eeaabf19d1f7cb203cb1000008030110eeaa",
                "bf19d1f7cb203cb100000a030110eeaabf19d1f7cb203cb100000c030110eeaabf19d1f7cb203cb100000e030110eeaa",
                "bf19d1f7cb203cb1000010030110eeaabf19d1f7cb203cb1000012030110eeaabf19d1f7cb203cb1000014030110eeaa",
                "bf19d1f7cb203cb100001603");
            AssertGolden(info, golden, Ros2Distro.Jazzy);
        }

        /// <summary>Lyrical (rmw_cyclonedds_cpp 4.1.5, CycloneDDS 11.0.1): same shape as Jazzy.</summary>
        [Fact]
        public void EncodeMatchesLyricalGolden()
        {
            var info = GoldenInfo("01100d0203c4ee6832d7e272",
                new[] { "0e04", "1204", "1604", "1a04", "1e04", "2204", "2604", "2a04" },
                new[] { "0803", "0a03", "0d03", "1103", "1503", "1903", "1d03", "2103", "2503", "2803" });
            var golden = Bytes(
                "0001000001100d0203c4ee6832d7e272000001c101000000080000002f676f6c64656e000c000000676f6c64656e5f6e",
                "6f6465000800000001100d0203c4ee6832d7e27200000e0401100d0203c4ee6832d7e2720000120401100d0203c4ee68",
                "32d7e2720000160401100d0203c4ee6832d7e27200001a0401100d0203c4ee6832d7e27200001e0401100d0203c4ee68",
                "32d7e2720000220401100d0203c4ee6832d7e2720000260401100d0203c4ee6832d7e27200002a040a00000001100d02",
                "03c4ee6832d7e2720000080301100d0203c4ee6832d7e27200000a0301100d0203c4ee6832d7e27200000d0301100d02",
                "03c4ee6832d7e2720000110301100d0203c4ee6832d7e2720000150301100d0203c4ee6832d7e2720000190301100d02",
                "03c4ee6832d7e27200001d0301100d0203c4ee6832d7e2720000210301100d0203c4ee6832d7e2720000250301100d02",
                "03c4ee6832d7e27200002803");
            AssertGolden(info, golden, Ros2Distro.Lyrical);
        }

        /// <summary>Humble (CycloneDDS 0.9): 24-byte gids, the 16-byte GUID zero-padded.</summary>
        [Fact]
        public void EncodeMatchesHumbleGolden()
        {
            var info = GoldenInfo("0110a00a450b8a2a9318281b",
                new[] { "0904", "0b04", "0d04", "0f04", "1104", "1304", "1504" },
                new[] { "0603", "0703", "0803", "0a03", "0c03", "0e03", "1003", "1203", "1403" });
            var golden = Bytes(
                "000100000110a00a450b8a2a9318281b000001c1000000000000000001000000080000002f676f6c64656e000c000000",
                "676f6c64656e5f6e6f646500070000000110a00a450b8a2a9318281b0000090400000000000000000110a00a450b8a2a",
                "9318281b00000b0400000000000000000110a00a450b8a2a9318281b00000d0400000000000000000110a00a450b8a2a",
                "9318281b00000f0400000000000000000110a00a450b8a2a9318281b0000110400000000000000000110a00a450b8a2a",
                "9318281b0000130400000000000000000110a00a450b8a2a9318281b000015040000000000000000090000000110a00a",
                "450b8a2a9318281b0000060300000000000000000110a00a450b8a2a9318281b0000070300000000000000000110a00a",
                "450b8a2a9318281b0000080300000000000000000110a00a450b8a2a9318281b00000a0300000000000000000110a00a",
                "450b8a2a9318281b00000c0300000000000000000110a00a450b8a2a9318281b00000e0300000000000000000110a00a",
                "450b8a2a9318281b0000100300000000000000000110a00a450b8a2a9318281b0000120300000000000000000110a00a",
                "450b8a2a9318281b000014030000000000000000");
            AssertGolden(info, golden, Ros2Distro.Humble);
        }

        /// <summary>The record an rmw_cyclonedds_cpp participant publishes before it has a node.</summary>
        [Fact]
        public void EncodeEmptyRecord()
        {
            var gid = Bytes("0110eeaabf19d1f7cb203cb1000001c1");
            var info = new ParticipantEntitiesInfo(gid);
            Assert.Equal(Bytes("00010000", "0110eeaabf19d1f7cb203cb1000001c1", "00000000"), info.Encode(16));
            Assert.Equal(Bytes("00010000", "0110eeaabf19d1f7cb203cb1000001c1", "0000000000000000", "00000000"),
                info.Encode(24));
        }

        [Fact]
        public void GidSizeAndUserDataFollowTheDistribution()
        {
            Assert.Equal(24, ParticipantEntitiesInfo.GidSize(Ros2Distro.Humble));
            Assert.Null(ParticipantEntitiesInfo.UserData(Ros2Distro.Humble));
            foreach (var distro in new[] { Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical })
            {
                Assert.Equal(16, ParticipantEntitiesInfo.GidSize(distro));
                Assert.Equal("typehash=RIHS01_91a0593bacdcc50ea9bdcf849a938b128412cc1ea821245c663bcd26f83c295e;",
                    ParticipantEntitiesInfo.UserData(distro));
            }
        }

        // MARK: - Session announcements

        [Fact]
        public async Task OpenPublishesAnEmptyRecordOnALatchedWriter()
        {
            var (session, client) = await OpenSession();
            try
            {
                var writer = client.Writers.First(w => w.Topic == "ros_discovery_info");
                Assert.Equal("rmw_dds_common::msg::dds_::ParticipantEntitiesInfo_", writer.Type);
                Assert.Equal(DDSBridgeQoSConfig.ReliabilityKind.Reliable, writer.Qos.Reliability);
                Assert.Equal(DDSBridgeQoSConfig.DurabilityKind.TransientLocal, writer.Qos.Durability);
                Assert.Equal(DDSBridgeQoSConfig.HistoryKindValue.KeepLast, writer.Qos.HistoryKind);
                Assert.Equal(1, writer.Qos.HistoryDepth);
                Assert.Equal(ParticipantEntitiesInfo.UserData(Ros2Distro.Jazzy), writer.UserData);

                Assert.Equal(new ParticipantEntitiesInfo(ParticipantGid), LatestRecord(client));
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task HumbleSessionUses24ByteGidsAndNoTypeHash()
        {
            var (session, client) = await OpenSession(Ros2Distro.Humble);
            try
            {
                session.RegisterNode("talker", "/e2e");
                session.CreatePublisher("/e2e/chatter", "std_msgs/msg/String", null, TransportQoS.Default, "talker", "/e2e");

                var writer = client.Writers.First(w => w.Topic == "ros_discovery_info");
                Assert.Null(writer.UserData);
                var data = client.LastWritten("ros_discovery_info");
                Assert.NotNull(data);
                // header 4, gid 24, node count 4, "/e2e" 12, "talker" 12, reader count 4, writer count 4, gid 24
                Assert.Equal(88, data!.Length);
                var record = ParticipantEntitiesInfo.Decode(data, 24);
                Assert.Equal(ParticipantGid.Concat(Pad8).ToArray(), record.ParticipantGid);
                Assert.Single(record.Nodes);
                Assert.Equal(new[] { WriterGUIDs(client, "rt/e2e/chatter")[0].Concat(Pad8).ToArray() },
                    record.Nodes[0].WriterGids);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task WithoutAParticipantGUIDNothingIsAnnounced()
        {
            var client = new MockDDSClient();
            var session = new DDSTransportSession(client);
            await session.OpenAsync(TransportConfig.DdsMulticast());
            session.RegisterNode("talker", "/");
            session.CreatePublisher("/chatter", "std_msgs/msg/String", null, TransportQoS.Default, "talker", "/");
            session.Close();

            Assert.DoesNotContain(client.Writers, w => w.Topic == "ros_discovery_info");
            Assert.Empty(client.AllWrites("ros_discovery_info"));
        }

        [Fact]
        public async Task NodesAndTheirTopicEndpointsAreAnnounced()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("talker", "/e2e_200");
                Assert.Equal(new[] { new NodeEntities("/e2e_200", "talker") }, LatestRecord(client).Nodes);

                var pub = session.CreatePublisher("/e2e_200/chatter", "std_msgs/msg/String", null, TransportQoS.Default,
                    "talker", "/e2e_200");
                var sub = session.CreateSubscriber("/e2e_200/heard", "std_msgs/msg/String", null, TransportQoS.Default,
                    "talker", "/e2e_200", (_, __) => { });
                var writerGid = WriterGUIDs(client, "rt/e2e_200/chatter");
                var readerGid = ReaderGUIDs(client, "rt/e2e_200/heard");
                Assert.Equal(new[] { new NodeEntities("/e2e_200", "talker", readerGid, writerGid) },
                    LatestRecord(client).Nodes);

                pub.Close();
                Assert.Equal(new[] { new NodeEntities("/e2e_200", "talker", readerGid) }, LatestRecord(client).Nodes);
                sub.Close();
                Assert.Equal(new[] { new NodeEntities("/e2e_200", "talker") }, LatestRecord(client).Nodes);

                session.UnregisterNode("talker", "/e2e_200");
                Assert.Empty(LatestRecord(client).Nodes);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ServiceAndActionEndpointsAreAnnouncedInOneRecordEach()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("server", "/");

                var writes = client.AllWrites("ros_discovery_info").Count;
                session.CreateServiceServer("/trigger", "std_srvs/srv/Trigger", null, null, TransportQoS.Default,
                    "server", "/", Task.FromResult);
                Assert.Equal(writes + 1, client.AllWrites("ros_discovery_info").Count);
                var node = LatestRecord(client).Nodes.First();
                Assert.Equal(ReaderGUIDs(client, "rq/triggerRequest"), node.ReaderGids);
                Assert.Equal(WriterGUIDs(client, "rr/triggerReply"), node.WriterGids);

                writes = client.AllWrites("ros_discovery_info").Count;
                session.CreateActionServer("/fibonacci", "example_interfaces/action/Fibonacci", NoHashes,
                    TransportQoS.Default, "server", "/", NoopActionHandlers);
                Assert.Equal(writes + 1, client.AllWrites("ros_discovery_info").Count);
                node = LatestRecord(client).Nodes.First();
                Assert.Equal(1 + 3, node.ReaderGids.Count);
                Assert.Equal(1 + 5, node.WriterGids.Count);

                session.CreateActionClient("/fibonacci", "example_interfaces/action/Fibonacci", NoHashes,
                    TransportQoS.Default, "server", "/");
                session.CreateServiceClient("/trigger", "std_srvs/srv/Trigger", null, null, TransportQoS.Default,
                    "server", "/");
                node = LatestRecord(client).Nodes.First();
                Assert.Equal(1 + 3 + 5 + 1, node.ReaderGids.Count);
                Assert.Equal(1 + 5 + 3 + 1, node.WriterGids.Count);
                Assert.Equal(20, new HashSet<byte[]>(node.ReaderGids.Concat(node.WriterGids), ByteArrayComparer.Instance).Count);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task EndpointsWithoutARegisteredNodeAreNotListed()
        {
            var (session, client) = await OpenSession();
            try
            {
                var writes = client.AllWrites("ros_discovery_info").Count;
                session.CreatePublisher("/plain", "std_msgs/msg/String", null, TransportQoS.Default);
                session.CreatePublisher("/orphan", "std_msgs/msg/String", null, TransportQoS.Default, "unregistered", "/");

                Assert.Equal(writes, client.AllWrites("ros_discovery_info").Count);
                Assert.Empty(LatestRecord(client).Nodes);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task FailedCreateRecordsNothing()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("server", "/");
                var writes = client.AllWrites("ros_discovery_info").Count;

                client.FailReaderAfter = 0;
                Assert.ThrowsAny<Exception>(() => session.CreateServiceServer("/trigger", "std_srvs/srv/Trigger", null,
                    null, TransportQoS.Default, "server", "/", Task.FromResult));

                Assert.Equal(1, client.DestroyedWriters); // the reply writer is rolled back
                Assert.Equal(writes, client.AllWrites("ros_discovery_info").Count);
                Assert.Equal(new[] { new NodeEntities("/", "server") }, LatestRecord(client).Nodes);
            }
            finally
            {
                client.FailReaderAfter = null;
                session.Close();
            }
        }

        [Fact]
        public async Task NamespacesAreNormalized()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.RegisterNode("a", "");
                session.RegisterNode("b", "ns/");
                Assert.Equal(new[] { "/", "/ns" }, LatestRecord(client).Nodes.Select(n => n.Namespace));

                session.UnregisterNode("b", "/ns");
                Assert.Equal(new[] { "a" }, LatestRecord(client).Nodes.Select(n => n.Name));
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task CloseDestroysTheDiscoveryWriterBeforeTheEntities()
        {
            var (session, client) = await OpenSession();
            session.RegisterNode("talker", "/");
            session.CreatePublisher("/chatter", "std_msgs/msg/String", null, TransportQoS.Default, "talker", "/");
            var writes = client.AllWrites("ros_discovery_info").Count;

            session.Close();

            Assert.Equal(0, client.OpenWriterCount("ros_discovery_info"));
            // Closing the publisher does not announce a record any more.
            Assert.Equal(writes, client.AllWrites("ros_discovery_info").Count);
        }

        // MARK: - Helpers

        private static readonly byte[] ParticipantGid =
            Enumerable.Repeat((byte)0xCD, 12).Concat(new byte[] { 0x00, 0x00, 0x01, 0xC1 }).ToArray();

        private static readonly byte[] Pad8 = new byte[8];

        private static readonly TransportActionServerHandlers NoopActionHandlers = new TransportActionServerHandlers(
            (_, __) => Task.FromResult((false, 0, 0u)),
            _ => Task.FromResult(Array.Empty<byte>()),
            _ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>())));

        private static readonly ActionRoleTypeHashes NoHashes =
            new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);

        private static async Task<(DDSTransportSession, MockDDSClient)> OpenSession(Ros2Distro distro = Ros2Distro.Jazzy)
        {
            var client = new MockDDSClient { ParticipantGuidValue = ParticipantGid };
            var session = new DDSTransportSession(client);
            await session.OpenAsync(new TransportConfig(TransportType.Dds, wireMode: distro));
            return (session, client);
        }

        private static ParticipantEntitiesInfo LatestRecord(MockDDSClient client)
        {
            var data = client.LastWritten("ros_discovery_info");
            Assert.NotNull(data);
            return ParticipantEntitiesInfo.Decode(data!, 16);
        }

        private static void AssertGolden(ParticipantEntitiesInfo info, byte[] golden, Ros2Distro distro)
        {
            var gidSize = ParticipantEntitiesInfo.GidSize(distro);
            Assert.Equal(Hex(golden), Hex(info.Encode(gidSize)));

            var decoded = ParticipantEntitiesInfo.Decode(golden, gidSize);
            var padding = new byte[gidSize - 16];
            var padded = new ParticipantEntitiesInfo(info.ParticipantGid.Concat(padding).ToArray(),
                info.Nodes.Select(n => new NodeEntities(n.Namespace, n.Name,
                    n.ReaderGids.Select(g => g.Concat(padding).ToArray()),
                    n.WriterGids.Select(g => g.Concat(padding).ToArray()))));
            Assert.Equal(padded, decoded);
        }

        /// <summary>The captured node: <c>/golden/golden_node</c>, its gids given by entity id.</summary>
        private static ParticipantEntitiesInfo GoldenInfo(string prefix, string[] readers, string[] writers)
        {
            byte[] Gid(string entityId) => Bytes(prefix, entityId);
            return new ParticipantEntitiesInfo(Gid("000001c1"), new[]
            {
                new NodeEntities("/golden", "golden_node", readers.Select(r => Gid("0000" + r)),
                    writers.Select(w => Gid("0000" + w))),
            });
        }

        internal static byte[] Bytes(params string[] hexChunks)
        {
            var hex = string.Concat(hexChunks);
            var data = new byte[hex.Length / 2];
            for (int i = 0; i < data.Length; i++) data[i] = Convert.ToByte(hex.Substring(i * 2, 2), 16);
            return data;
        }

        private static string Hex(byte[] data) => string.Concat(data.Select(b => b.ToString("x2")));

        /// <summary>The GUIDs of the writers created on <paramref name="topic"/>, oldest first.</summary>
        internal static List<byte[]> WriterGUIDs(MockDDSClient client, string topic) =>
            client.CreatedWriterHandles.Where(h => h.Topic == topic).Select(h => h.Guid).ToList();

        /// <summary>The GUIDs of the readers created on <paramref name="topic"/>, oldest first.</summary>
        internal static List<byte[]> ReaderGUIDs(MockDDSClient client, string topic) =>
            client.CreatedReaderHandles.Where(h => h.Topic == topic).Select(h => h.Guid).ToList();
    }
}
