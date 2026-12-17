// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohLargeMessageTests.swift
// Receiving messages larger than one batch over wire Zenoh. zenoh-pico drops a received message
// whose fragments add up to more than its compile-time Z_FRAG_MAX_SIZE; csros2_zenoh is built with
// 64 MiB. (testSubscriberRecoversAfterTheRouterDropsALargeMessage is not ported: it needs the
// ThrottlingTCPProxy test fixture.)

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Native.Zenoh;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohLargeMessageTests
    {
        /// <summary>The reassembly limit csros2_zenoh builds zenoh-pico with (64 MiB).</summary>
        private const ulong RequiredFragmentLimit = 64UL * 1024 * 1024;

        /// <summary>A build-configuration guard: the linked library reassembles 64 MiB messages.</summary>
        [Fact]
        public void LinkedZenohPicoReassemblesMessagesUpTo64MiB() =>
            Assert.True(ZenohClient.MaxFragmentedMessageSize >= RequiredFragmentLimit,
                $"zenoh-pico reassembles only {ZenohClient.MaxFragmentedMessageSize} bytes");

        /// <summary>Two sessions through a real router. Requires ZENOH_ROUTER.</summary>
        [ZenohRouterFact]
        public async Task MessagesLargerThanOneBatchArriveThroughTheRouter()
        {
            var keyExpr = $"swift_ros2_test/large_message/{Guid.NewGuid()}";
            // Just above the old 4096 limit, a few dozen fragments, and a 1280x720 rgb8 image.
            var sizes = new[] { 4200, 100_000, 1280 * 720 * 3 };
            var payloads = sizes.Select(Payload).ToList();
            await SendAndReceive(keyExpr, payloads, 10, false);
        }

        /// <summary>Many large messages in a row from a reliable Block publisher all arrive, intact and in order.</summary>
        [ZenohRouterFact]
        public async Task RepeatedLargeMessagesAllArriveThroughTheRouter()
        {
            var keyExpr = $"swift_ros2_test/large_message_burst/{Guid.NewGuid()}";
            var sizes = Enumerable.Repeat(300_000, 20).Concat(Enumerable.Repeat(1280 * 720 * 3, 3)).ToList();
            var payloads = sizes.Select((s, i) => Payload(s + i % 7)).ToList();
            await SendAndReceive(keyExpr, payloads, 60, true);
        }

        private static async Task SendAndReceive(string keyExpr, List<byte[]> payloads, double timeout, bool checkHealth)
        {
            var router = ZenohTestSupport.Router!;
            using var subscriberSession = new ZenohClient();
            subscriberSession.Open(router);
            var received = new List<byte[]>();
            var subscriber = subscriberSession.Subscribe(keyExpr, s =>
            {
                lock (received) received.Add(s.Payload);
            });
            using var publisherSession = new ZenohClient();
            publisherSession.Open(router);
            var publisher = publisherSession.DeclarePublisher(keyExpr, new ZenohPublisherOptions(true));
            try
            {
                await ZenohTestSupport.WaitUntil("the publisher never matched the subscriber",
                    () => publisher.MatchingStatus() == true);
                foreach (var payload in payloads) publisher.Put(payload, null);
                await ZenohTestSupport.WaitUntil($"received fewer than {payloads.Count} messages",
                    () => { lock (received) return received.Count == payloads.Count; }, timeout);
                List<byte[]> got;
                lock (received) got = received.ToList();
                Assert.Equal(payloads.Select(p => p.Length), got.Select(p => p.Length));
                for (int i = 0; i < got.Count; i++)
                    Assert.True(got[i].AsSpan().SequenceEqual(payloads[i]), $"the {payloads[i].Length}-byte payload arrived corrupted");
                if (checkHealth) Assert.True(subscriberSession.IsSessionHealthy());
            }
            finally
            {
                ZenohTransportSessionTestHelpers.TryIgnore(publisher.Close);
                ZenohTransportSessionTestHelpers.TryIgnore(subscriber.Close);
            }
        }

        /// <summary>
        /// <paramref name="size"/> bytes of a repeating 0...250 ramp, starting at a size-dependent offset.
        /// 251 is prime, so the ramp does not line up with the fragments.
        /// </summary>
        private static byte[] Payload(int size)
        {
            var output = new byte[size];
            int v = size % 251;
            for (int i = 0; i < size; i++)
            {
                output[i] = (byte)v;
                v = v == 250 ? 0 : v + 1;
            }
            return output;
        }
    }
}
