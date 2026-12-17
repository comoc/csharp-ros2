// Port of swift-ros2 Tests/SwiftROS2DDSTests/DDSClientDiscoveryTests.swift
// `DDSClient.DiscoverySnapshot()` against the real CycloneDDS: the builtin `DCPSPublication` and
// `DCPSParticipant` readers behind the topic graph. Domain 80 is used only by the DDSClient tests.

using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Tests.Zenoh;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;
using static CSharpROS2.Tests.Dds.DdsTestSupport;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DDSClientDiscoveryTests
    {
        private const int DomainId = 80;

        private static HashSet<byte[]> GuidSet(IEnumerable<byte[]> guids) =>
            new HashSet<byte[]>(guids, ByteArrayComparer.Instance);

        [Fact]
        public void SnapshotWithoutSessionThrowsNotConnected()
        {
            var e = Assert.Throws<DDSException>(() => new DDSClient().DiscoverySnapshot());
            Assert.Equal(DDSErrorKind.NotConnected, e.Kind);
        }

        [Fact]
        public void SnapshotListsLocalWritersWithGUIDsAndQoS()
        {
            var client = new DDSClient();
            client.CreateSession(DomainId, Multicast);
            try
            {
                var participant = client.ParticipantGUID();
                Assert.NotNull(participant);

                const string latchedTopic = "rt/swift_ros2_snapshot_test/latched";
                const string bestEffortTopic = "rt/swift_ros2_snapshot_test/best_effort";
                var latched = client.CreateRawWriter(latchedTopic, StringType, new DDSBridgeQoSConfig(
                    DDSBridgeQoSConfig.ReliabilityKind.Reliable, DDSBridgeQoSConfig.DurabilityKind.TransientLocal,
                    historyDepth: 1), null);
                var bestEffort = client.CreateRawWriter(bestEffortTopic, StringType, DefaultQoS, null);
                var latchedGUID = client.WriterGUID(latched)!;
                var bestEffortGUID = client.WriterGUID(bestEffort)!;
                Assert.NotNull(latchedGUID);
                Assert.NotNull(bestEffortGUID);

                // Local endpoints are listed at once; the first call creates the builtin readers.
                var snapshot = client.DiscoverySnapshot();
                var byGUID = new Dictionary<byte[], DDSDiscoveredPublication>(ByteArrayComparer.Instance);
                foreach (var p in snapshot.Publications)
                    if (!byGUID.ContainsKey(p.EndpointGUID)) byGUID[p.EndpointGUID] = p;
                Assert.Equal(new DDSDiscoveredPublication(latchedGUID, participant!, latchedTopic, StringType,
                    DDSDiscoveredPublication.ReliabilityKind.Reliable, DDSDiscoveredPublication.DurabilityKind.TransientLocal),
                    byGUID[latchedGUID]);
                Assert.Equal(new DDSDiscoveredPublication(bestEffortGUID, participant!, bestEffortTopic, StringType,
                    DDSDiscoveredPublication.ReliabilityKind.BestEffort, DDSDiscoveredPublication.DurabilityKind.Volatile),
                    byGUID[bestEffortGUID]);
                Assert.Contains(snapshot.ParticipantGUIDs, g => g.SequenceEqual(participant!));

                // A destroyed writer leaves the next snapshot.
                client.DestroyWriter(bestEffort);
                var after = client.DiscoverySnapshot();
                Assert.DoesNotContain(after.Publications, p => p.EndpointGUID.SequenceEqual(bestEffortGUID));
                Assert.Contains(after.Publications, p => p.EndpointGUID.SequenceEqual(latchedGUID));
                client.DestroyWriter(latched);
            }
            finally
            {
                client.DestroySession();
            }
        }

        /// <summary>
        /// More writers than the first read batch holds: the read grows its buffers and later reads and takes
        /// keep using the grown size.
        /// </summary>
        [Fact]
        public void SnapshotListsMoreWritersThanOneBatchOnEveryCall()
        {
            var client = new DDSClient();
            client.CreateSession(DomainId, Multicast);
            try
            {
                var writers = Enumerable.Range(0, 300).Select(i => client.CreateRawWriter(
                    $"rt/swift_ros2_snapshot_test/many_{i}", StringType, DefaultQoS, null)).ToList();
                var guids = GuidSet(writers.Select(w => client.WriterGUID(w)).Where(g => g != null)!);
                Assert.Equal(300, guids.Count);

                for (int call = 0; call < 3; call++)
                {
                    var listed = GuidSet(client.DiscoverySnapshot().Publications.Select(p => p.EndpointGUID));
                    Assert.True(guids.IsSubsetOf(listed), $"call {call}");
                }
                foreach (var writer in writers.Take(150)) client.DestroyWriter(writer);
                var remaining = GuidSet(client.DiscoverySnapshot().Publications.Select(p => p.EndpointGUID));
                remaining.IntersectWith(guids);
                Assert.Equal(150, remaining.Count);
                foreach (var writer in writers.Skip(150)) client.DestroyWriter(writer);
            }
            finally
            {
                client.DestroySession();
            }
        }

        /// <summary>
        /// More disposed writers than one take batch: every disposed one leaves the list and the writers that
        /// stay are listed.
        /// </summary>
        [Fact]
        public void SnapshotTakesMoreDisposedWritersThanOneBatch()
        {
            var client = new DDSClient();
            client.CreateSession(DomainId, Multicast);
            try
            {
                // The first call creates the builtin readers with their first batch size.
                client.DiscoverySnapshot();

                var writers = Enumerable.Range(0, 600).Select(i => client.CreateRawWriter(
                    $"rt/swift_ros2_snapshot_test/disposed_{i}", StringType, DefaultQoS, null)).ToList();
                var guids = writers.Select(w => client.WriterGUID(w)).Where(g => g != null).Select(g => g!).ToList();
                Assert.Equal(600, guids.Count);
                // Disposed before any read sees them alive, so the take runs on the first batch size.
                foreach (var writer in writers.Take(590)) client.DestroyWriter(writer);

                for (int call = 0; call < 2; call++)
                {
                    var listed = GuidSet(client.DiscoverySnapshot().Publications.Select(p => p.EndpointGUID));
                    var seen = GuidSet(guids);
                    seen.IntersectWith(listed);
                    Assert.True(seen.SetEquals(guids.Skip(590)), $"call {call}");
                }
                foreach (var writer in writers.Skip(590)) client.DestroyWriter(writer);
            }
            finally
            {
                client.DestroySession();
            }
        }

        [Fact]
        public async Task SnapshotListsAnotherParticipantInTheProcess()
        {
            var observer = new DDSClient();
            observer.CreateSession(DomainId, Multicast);
            try
            {
                var other = new DDSClient();
                other.CreateSession(DomainId, Multicast);
                var otherParticipant = other.ParticipantGUID()!;
                Assert.NotNull(otherParticipant);
                var writer = other.CreateRawWriter("rt/swift_ros2_snapshot_test/other", StringType,
                    DefaultQoS, null);
                var writerGUID = other.WriterGUID(writer)!;
                Assert.NotNull(writerGUID);

                DDSDiscoverySnapshot? TrySnapshot()
                {
                    try
                    {
                        return observer.DiscoverySnapshot();
                    }
                    catch (DDSException)
                    {
                        return null;
                    }
                }

                await ZenohTestSupport.WaitUntil("the observer lists the other participant's writer", () =>
                    (TrySnapshot()?.Publications ?? new List<DDSDiscoveredPublication>()).Any(p =>
                        p.EndpointGUID.SequenceEqual(writerGUID) && p.ParticipantGUID.SequenceEqual(otherParticipant)));
                Assert.Contains(observer.DiscoverySnapshot().ParticipantGUIDs, g => g.SequenceEqual(otherParticipant));

                // Deleting the participant disposes its endpoints and itself.
                other.DestroyWriter(writer);
                other.DestroySession();
                await ZenohTestSupport.WaitUntil("the other participant leaves the snapshot", () =>
                {
                    var snapshot = TrySnapshot();
                    return snapshot != null
                        && !snapshot.ParticipantGUIDs.Any(g => g.SequenceEqual(otherParticipant))
                        && !snapshot.Publications.Any(p => p.EndpointGUID.SequenceEqual(writerGUID));
                });
            }
            finally
            {
                observer.DestroySession();
            }
        }
    }
}
