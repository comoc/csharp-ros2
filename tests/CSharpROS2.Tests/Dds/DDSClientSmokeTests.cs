// Port of swift-ros2 Tests/SwiftROS2DDSTests/DDSClientSmokeTests.swift (real CycloneDDS).

using System;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Tests.Zenoh;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Dds.DdsTestSupport;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DDSClientSmokeTests
    {
        private static readonly DDSBridgeQoSConfig Latched = new DDSBridgeQoSConfig(
            DDSBridgeQoSConfig.ReliabilityKind.Reliable, DDSBridgeQoSConfig.DurabilityKind.TransientLocal, historyDepth: 1);

        /// <summary>A <c>std_msgs/String</c> sample of a two-letter string.</summary>
        private static byte[] Sample(string text) =>
            new byte[] { 0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00 }.Concat(Encoding.UTF8.GetBytes(text))
                .Concat(new byte[] { 0x00, 0x00 }).ToArray();

        [Fact]
        public void WriteWithForeignHandleThrows()
        {
            var client = new DDSClient();
            var e = Assert.Throws<DDSException>(() =>
                client.WriteRawCDR(new ForeignWriterHandle(), new byte[] { 0x00, 0x01, 0x00, 0x00 }, 0));
            Assert.Equal(DDSErrorKind.WriteFailed, e.Kind);
        }

        [Fact]
        public void DestroyReaderWithForeignHandleIsNoOp()
        {
            // The client must silently no-op on a handle it did not create.
            new DDSClient().DestroyReader(new ForeignReaderHandle());
        }

        [Fact]
        public void CreateReaderWithoutSessionThrows()
        {
            var client = new DDSClient();
            var e = Assert.Throws<DDSException>(() => client.CreateRawReader("rt/test", StringType,
                DefaultQoS, null, (_, __) => { }));
            Assert.Equal(DDSErrorKind.NotConnected, e.Kind);
        }

        /// <summary><c>IsPublicationMatched</c> / <c>IsSubscriptionMatched</c> follow CycloneDDS's matched status.</summary>
        [Fact]
        public async Task MatchedStatusFollowsLocalEndpoints()
        {
            var client = new DDSClient();
            // A domain at or below 101 keeps its fixed UDP ports (7400 + 250 × id) out of the ephemeral
            // range, where Windows reserves blocks no socket can bind.
            client.CreateSession(77, Multicast);
            try
            {
                const string topic = "rt/swift_ros2_matched_status_test";
                var writer = client.CreateRawWriter(topic, StringType, DefaultQoS, null);
                Assert.False(client.IsPublicationMatched(writer));

                var reader = client.CreateRawReader(topic, StringType, DefaultQoS, null, (_, __) => { });
                await ZenohTestSupport.WaitUntil("matched",
                    () => client.IsPublicationMatched(writer) && client.IsSubscriptionMatched(reader));

                client.DestroyWriter(writer);
                Assert.False(client.IsPublicationMatched(writer)); // a closed writer reports unmatched
                await ZenohTestSupport.WaitUntil("unmatched", () => !client.IsSubscriptionMatched(reader));

                client.DestroyReader(reader);
                Assert.False(client.IsSubscriptionMatched(reader)); // a closed reader reports unmatched
                Assert.False(client.IsSubscriptionMatched(new ForeignReaderHandle()));
            }
            finally
            {
                client.DestroySession();
            }
        }

        /// <summary>
        /// A transient-local reader created after a local writer published gets the cached sample while it is
        /// being created, exactly once.
        /// </summary>
        [Fact]
        public async Task LateTransientLocalReaderGetsTheCachedSampleOnce()
        {
            var client = new DDSClient();
            // Domain 80: used only by the DDSClient tests.
            client.CreateSession(80, Multicast);
            try
            {
                const string topic = "rt/swift_ros2_replay_test";
                var writer = client.CreateRawWriter(topic, StringType, Latched, null);
                var sample = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x68, 0x69, 0x00, 0x00 };
                client.WriteRawCDR(writer, sample, 1);

                var received = new ReceivedSamples();
                var reader = client.CreateRawReader(topic, StringType, Latched, null, (data, _) => received.Append(data));

                Assert.Equal(new[] { sample }, received.All); // delivered while the reader was created
                await Task.Delay(300);
                Assert.Equal(new[] { sample }, received.All); // and not again
                client.DestroyReader(reader);
                client.DestroyWriter(writer);
            }
            finally
            {
                client.DestroySession();
            }
        }

        /// <summary>
        /// The handler of a late transient-local reader gets the cached sample on the creating thread, after
        /// the client lock is released, so it can call back into the client.
        /// </summary>
        [Fact]
        public void LateReaderHandlerCanCallTheClient()
        {
            var client = new DDSClient();
            client.CreateSession(80, Multicast);
            const string topic = "rt/swift_ros2_replay_reentrant_create";
            var writer = client.CreateRawWriter(topic, StringType, Latched, null);
            client.WriteRawCDR(writer, Sample("hi"), 1);

            IDDSReaderHandle? created = null;
            var finished = RunDetached(() =>
            {
                IDDSReaderHandle? reader = null;
                try
                {
                    reader = client.CreateRawReader(topic, StringType, Latched, null, (_, __) =>
                    {
                        try
                        {
                            created = client.CreateRawReader("rt/swift_ros2_replay_reentrant_other", StringType,
                                DefaultQoS, null, (_, ___) => { });
                        }
                        catch (DDSException)
                        {
                        }
                    });
                }
                catch (DDSException)
                {
                }
                if (reader != null) client.DestroyReader(reader);
            });
            // A stuck creating thread holds the client lock: leave the session alone.
            Assert.True(finished, "a handler that calls the client deadlocked CreateRawReader");
            Assert.NotNull(created); // the handler created a second reader
            client.DestroyReader(created!);
            client.DestroyWriter(writer);
            client.DestroySession();
        }

        /// <summary>
        /// A latched reader's handler that publishes to its own topic gets its own sample too: the write is
        /// delivered to the reader on the same thread while the reader drains.
        /// </summary>
        [Fact]
        public async Task LateReaderHandlerThatPublishesToItsOwnTopicGetsBothSamples()
        {
            var client = new DDSClient();
            client.CreateSession(80, Multicast);
            const string topic = "rt/swift_ros2_replay_reentrant_write";
            var writer = client.CreateRawWriter(topic, StringType, Latched, null);
            var first = Sample("hi");
            var second = Sample("yo");
            client.WriteRawCDR(writer, first, 1);

            var received = new ReceivedSamples();
            IDDSReaderHandle? created = null;
            var finished = RunDetached(() =>
            {
                try
                {
                    created = client.CreateRawReader(topic, StringType, Latched, null, (data, _) =>
                    {
                        received.Append(data);
                        if (data.SequenceEqual(first))
                        {
                            try
                            {
                                client.WriteRawCDR(writer, second, 2);
                            }
                            catch (DDSException)
                            {
                            }
                        }
                    });
                }
                catch (DDSException)
                {
                }
            });
            Assert.True(finished, "a handler that writes to its own topic deadlocked CreateRawReader");
            Assert.NotNull(created);
            await ZenohTestSupport.WaitUntil("both samples arrive", () => received.All.Count >= 2);
            await Task.Delay(300);
            Assert.Equal(new[] { first, second }, received.All);

            client.DestroyReader(created!);
            client.DestroyWriter(writer);
            client.DestroySession();
        }
    }
}
