// Port of swift-ros2 Tests/SwiftROS2DDSTests/SessionCloseTests.swift
// Closing a wire DDS session deletes its participant. The domains stay at or below 101: above it their
// fixed UDP ports fall in the ephemeral range, where Windows reserves blocks no socket can bind.

using System;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Tests.Zenoh;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Dds.DdsTestSupport;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class SessionCloseTests
    {
        /// <summary>A std_msgs/String "hi": encapsulation header, length, bytes.</summary>
        private static readonly byte[] Payload = { 0, 1, 0, 0, 3, 0, 0, 0, 0x68, 0x69, 0 };

        /// <summary>
        /// Deleting the participant deletes the endpoints it still owns: a writer in another session loses its
        /// match on a reader whose session was closed without closing the reader first.
        /// </summary>
        [Fact]
        public async Task ClosingASessionDeletesItsParticipant()
        {
            const string topic = "rt/swift_ros2_session_close_test";
            var observer = new DDSClient();
            observer.CreateSession(71, Multicast);
            try
            {
                var writer = observer.CreateRawWriter(topic, StringType, DefaultQoS, null);
                var closing = new DDSClient();
                closing.CreateSession(71, Multicast);
                var reader = closing.CreateRawReader(topic, StringType, DefaultQoS, null, (_, __) => { });
                await ZenohTestSupport.WaitUntil("matched", () => observer.IsPublicationMatched(writer), 5);

                closing.DestroySession();
                await ZenohTestSupport.WaitUntil("unmatched", () => !observer.IsPublicationMatched(writer), 5);
                // Releases the bridge's reader record; its entity went with the participant.
                closing.DestroyReader(reader);
                observer.DestroyWriter(writer);
            }
            finally
            {
                observer.DestroySession();
            }
        }

        /// <summary>Sessions can be opened and closed many times: every close returns promptly and every new pair exchanges data.</summary>
        [Fact]
        public void RepeatedOpenAndCloseKeepsWorking()
        {
            const string topic = "rt/swift_ros2_session_reopen_test";
            var qos = new DDSBridgeQoSConfig(DDSBridgeQoSConfig.ReliabilityKind.Reliable);
            for (int round = 0; round < 20; round++)
            {
                var publisher = new DDSClient();
                var subscriber = new DDSClient();
                publisher.CreateSession(72, Multicast);
                subscriber.CreateSession(72, Multicast);
                using var received = new SemaphoreSlim(0);
                var reader = subscriber.CreateRawReader(topic, StringType, qos, null, (_, __) =>
                {
                    try
                    {
                        received.Release();
                    }
                    catch (ObjectDisposedException)
                    {
                    }
                });
                var writer = publisher.CreateRawWriter(topic, StringType, qos, null);

                var delivered = false;
                var deadline = Stopwatch.StartNew();
                while (!delivered && deadline.Elapsed < TimeSpan.FromSeconds(5))
                {
                    publisher.WriteRawCDR(writer, Payload, 0);
                    delivered = received.Wait(50);
                }
                Assert.True(delivered, $"round {round}: no sample delivered");

                publisher.DestroyWriter(writer);
                subscriber.DestroyReader(reader);
                var start = Stopwatch.StartNew();
                publisher.DestroySession();
                subscriber.DestroySession();
                Assert.True(start.Elapsed < TimeSpan.FromSeconds(2), $"round {round}: closing took too long");
            }
        }
    }
}
