// Port of swift-ros2 Tests/SwiftROS2DDSTests/DiscoveryInfoAnnouncementTests.swift
// A wire DDS session announces its nodes on `ros_discovery_info` through the real CycloneDDS bridge,
// with the participant and endpoint GUIDs that DDS discovery reports for them.

using System;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Native.Dds;
using CSharpROS2.Tests.Zenoh;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DiscoveryInfoAnnouncementTests
    {
        [Fact]
        public async Task SessionAnnouncesItsNodeAndEndpointGUIDs()
        {
            const int domainId = 74;
            var observer = new DDSClient();
            observer.CreateSession(domainId, new DDSBridgeDiscoveryConfig(DDSBridgeDiscoveryMode.Multicast));
            var samples = new ReceivedSamples();
            var reader = observer.CreateRawReader(ParticipantEntitiesInfo.TopicName, ParticipantEntitiesInfo.DdsTypeName,
                new DDSBridgeQoSConfig(DDSBridgeQoSConfig.ReliabilityKind.Reliable,
                    DDSBridgeQoSConfig.DurabilityKind.TransientLocal, historyDepth: 1),
                null, (data, _) => samples.Append(data));
            var session = new DDSTransportSession(new DDSClient());
            try
            {
                await session.OpenAsync(new TransportConfig(TransportType.Dds, domainId, wireMode: Ros2Distro.Jazzy));
                // The session id is the participant GUID in hex.
                var participantGid = Bytes(session.SessionId);
                Assert.Equal(16, participantGid.Length);

                ParticipantEntitiesInfo? Latest() => samples.All
                    .Select(d =>
                    {
                        try
                        {
                            return ParticipantEntitiesInfo.Decode(d, 16);
                        }
                        catch (Exception)
                        {
                            return null;
                        }
                    })
                    .LastOrDefault(r => r != null && r.ParticipantGid.SequenceEqual(participantGid));

                session.RegisterNode("announcer", "/discovery_test");
                var publisher = session.CreatePublisher("/discovery_test/chatter", "std_msgs/msg/String", null,
                    TransportQoS.Default, "announcer", "/discovery_test");
                await ZenohTestSupport.WaitUntil("the publisher is announced",
                    () => Latest()?.Nodes.FirstOrDefault()?.WriterGids.Count == 1);

                var node = Latest()!.Nodes.First();
                Assert.Equal("/discovery_test", node.Namespace);
                Assert.Equal("announcer", node.Name);
                Assert.Empty(node.ReaderGids);
                var writerGid = node.WriterGids.First();
                // An endpoint GUID shares its participant's prefix.
                Assert.Equal(participantGid.Take(12), writerGid.Take(12));
                Assert.NotEqual(participantGid, writerGid);

                publisher.Close();
                await ZenohTestSupport.WaitUntil("the closed publisher is withdrawn",
                    () => Latest()?.Nodes.FirstOrDefault()?.WriterGids.Count == 0);

                session.UnregisterNode("announcer", "/discovery_test");
                await ZenohTestSupport.WaitUntil("the node is withdrawn", () => Latest()?.Nodes.Count == 0);
            }
            finally
            {
                session.Close();
                observer.DestroyReader(reader);
                observer.DestroySession();
            }
        }

        private static byte[] Bytes(string hex)
        {
            var result = new byte[hex.Length / 2];
            for (int i = 0; i < result.Length; i++) result[i] = Convert.ToByte(hex.Substring(i * 2, 2), 16);
            return result;
        }
    }
}
