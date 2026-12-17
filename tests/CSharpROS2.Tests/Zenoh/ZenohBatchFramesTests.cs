// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohBatchFramesTests.swift
// A batch from the router that holds more than one FRAME. zenohd starts a new FRAME in a batch
// whenever the reliability changes; zenoh-pico used to read every byte after a FRAME header as that
// frame's messages and drop the session. The batches come from FakeZenohRouter: no router needed.

using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Native.Zenoh;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohBatchFramesTests
    {
        [Fact]
        public async Task SamplesInEveryFrameOfABatchArriveAndTheSessionStays()
        {
            using var router = new FakeZenohRouter();
            using var client = new ZenohClient();
            client.Open(router.Locator);
            router.WaitForSession();

            const string key = "swift_ros2_test/batch_frames";
            var received = new List<byte>();
            var subscriber = client.Subscribe(key, sample =>
            {
                lock (received) received.AddRange(sample.Payload);
            });
            try
            {
                // One batch: best effort (2 samples), reliable (1), best effort again (1).
                var batch = FakeZenohRouter.Frame(false, 0)
                    .Concat(FakeZenohRouter.Push(key, new byte[] { 1 }))
                    .Concat(FakeZenohRouter.Push(key, new byte[] { 2 }))
                    .Concat(FakeZenohRouter.Frame(true, 0))
                    .Concat(FakeZenohRouter.Push(key, new byte[] { 3 }))
                    .Concat(FakeZenohRouter.Frame(false, 1))
                    .Concat(FakeZenohRouter.Push(key, new byte[] { 4 }))
                    .ToArray();
                router.Send(batch);
                // A later batch still arrives: the session kept reading.
                router.Send(FakeZenohRouter.Frame(true, 1).Concat(FakeZenohRouter.Push(key, new byte[] { 5 })).ToArray());

                await ZenohTestSupport.WaitUntil("did not receive all five samples",
                    () => { lock (received) return received.Count == 5; });
                lock (received) Assert.Equal(new byte[] { 1, 2, 3, 4, 5 }, received.ToArray());
                Assert.True(client.IsSessionHealthy());
            }
            finally
            {
                ZenohTransportSessionTestHelpers.TryIgnore(subscriber.Close);
            }
        }
    }
}
