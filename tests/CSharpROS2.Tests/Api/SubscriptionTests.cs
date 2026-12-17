// Port of swift-ros2 Tests/SwiftROS2Tests/SubscriptionDecodeFailureTests.swift and SubscriptionDeliveryTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Cdr;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;
using StringMsg = StdMsgs.Msg.String;

namespace CSharpROS2.Tests.Api
{
    /// <summary>A test message that records every decode under its tag.</summary>
    public sealed class SeqMsg : IRos2Message
    {
        private static readonly Ros2MessageTypeInfo s_typeInfo = new Ros2MessageTypeInfo("swift_ros2_test/msg/Seq");

        public string Tag { get; set; } = "";
        public uint Seq { get; set; }

        public SeqMsg() { }

        public SeqMsg(string tag, uint seq)
        {
            Tag = tag;
            Seq = seq;
        }

        public Ros2MessageTypeInfo GetTypeInfo(Ros2Distro distro) => s_typeInfo;

        public void Encode(CdrEncoder encoder)
        {
            encoder.WriteString(Tag);
            encoder.WriteUInt32(Seq);
        }

        public void Decode(CdrDecoder decoder)
        {
            Tag = decoder.ReadString();
            Seq = decoder.ReadUInt32();
            DecodeLog.Shared.Record(Tag, Seq);
        }

        /// <summary>The message as a CDR payload with its encapsulation header.</summary>
        public byte[] Cdr
        {
            get
            {
                var encoder = new CdrEncoder();
                encoder.WriteEncapsulationHeader();
                Encode(encoder);
                return encoder.ToArray();
            }
        }
    }

    /// <summary>Every SeqMsg decode, by tag. Tests use a fresh tag each, so they can run in parallel.</summary>
    internal sealed class DecodeLog
    {
        public static readonly DecodeLog Shared = new DecodeLog();
        private readonly object _lock = new object();
        private readonly Dictionary<string, List<uint>> _byTag = new Dictionary<string, List<uint>>();

        public void Record(string tag, uint seq)
        {
            lock (_lock)
            {
                if (!_byTag.TryGetValue(tag, out var l)) _byTag[tag] = l = new List<uint>();
                l.Add(seq);
            }
        }

        public List<uint> Decoded(string tag)
        {
            lock (_lock) return _byTag.TryGetValue(tag, out var l) ? l.ToList() : new List<uint>();
        }
    }

    /// <summary>A thread-safe list.</summary>
    internal sealed class Recorder<T>
    {
        private readonly object _lock = new object();
        private readonly List<T> _items = new List<T>();
        public void Append(T item) { lock (_lock) _items.Add(item); }
        public List<T> Value { get { lock (_lock) return _items.ToList(); } }
    }

    public class SubscriptionDecodeFailureTests
    {
        /// <summary>Collects the log lines and drives the clock of a DecodeFailureReporter.</summary>
        private sealed class Harness
        {
            private readonly object _lock = new object();
            private readonly List<string> _lines = new List<string>();
            private ulong _nowNs = 1_000_000_000;

            public List<string> Lines { get { lock (_lock) return _lines.ToList(); } }

            public void Advance(double seconds)
            {
                lock (_lock) _nowNs += (ulong)(seconds * 1_000_000_000);
            }

            public DecodeFailureReporter Reporter(double interval = 10) => new DecodeFailureReporter(
                "/ns/chatter", "example_interfaces/msg/String", TimeSpan.FromSeconds(interval),
                () => { lock (_lock) return _nowNs; },
                line => { lock (_lock) _lines.Add(line); });
        }

        private sealed class Boom : Exception
        {
            public Boom() : base("boom") { }
        }

        // MARK: - Reporter

        [Fact]
        public void FirstFailureIsLoggedWithTopicTypeAndError()
        {
            var harness = new Harness();
            var reporter = harness.Reporter();
            reporter.Record(new Boom());
            Assert.Equal(1, reporter.Count);
            var line = Assert.Single(harness.Lines);
            Assert.Contains("/ns/chatter", line);
            Assert.Contains("example_interfaces/msg/String", line);
            Assert.Contains("boom", line);
        }

        [Fact]
        public void FailuresInsideTheIntervalAreCountedButNotLogged()
        {
            var harness = new Harness();
            var reporter = harness.Reporter();
            reporter.Record(new Boom());
            harness.Advance(3);
            reporter.Record(new Boom());
            harness.Advance(3);
            reporter.Record(new Boom());
            Assert.Equal(3, reporter.Count);
            Assert.Single(harness.Lines);
        }

        [Fact]
        public void NextLogAfterTheIntervalCarriesTheSuppressedCount()
        {
            var harness = new Harness();
            var reporter = harness.Reporter();
            reporter.Record(new Boom());
            reporter.Record(new Boom());
            reporter.Record(new Boom());
            harness.Advance(10);
            reporter.Record(new Boom());
            Assert.Equal(4, reporter.Count);
            Assert.Equal(2, harness.Lines.Count);
            Assert.Contains("3 failures since the last report", harness.Lines[1]);
            Assert.Contains("4 in total", harness.Lines[1]);
        }

        [Fact]
        public void LogsAgainEachIntervalWhileFailuresContinue()
        {
            var harness = new Harness();
            var reporter = harness.Reporter(5);
            for (int i = 0; i < 4; i++)
            {
                reporter.Record(new Boom());
                harness.Advance(5);
            }
            Assert.Equal(4, harness.Lines.Count);
            Assert.Equal(4, reporter.Count);
        }

        // MARK: - Subscription

        private static async Task<(Ros2Node, MockTransportSession)> MakeNode()
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/mock:7447"), session);
            return (await ctx.CreateNodeAsync("n", "/ns"), session);
        }

        [Fact]
        public async Task MalformedPayloadIsCountedAndNotDelivered()
        {
            var (node, session) = await MakeNode();
            var sub = await node.CreateSubscriptionAsync<StringMsg>("chatter");
            Assert.Equal(0, sub.DecodeFailureCount);

            // Too short for the 4-byte CDR encapsulation header.
            session.Subscribers[0].Handler(new byte[] { 0x00, 0x01 }, 0);
            // A valid header followed by a string whose length prefix overruns the buffer.
            session.Subscribers[0].Handler(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00 }, 0);
            Assert.Equal(2, sub.DecodeFailureCount);

            // A good message still arrives afterwards and is not counted as a failure.
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            pub.Publish(new StringMsg { Data = "ok" });
            var got = await sub.Messages.Take(1);
            Assert.Equal("ok", Assert.Single(got).Data);
            Assert.Equal(2, sub.DecodeFailureCount);
            sub.Cancel();
        }

        [Fact]
        public void SubscriptionRecordsFailuresIntoItsReporter()
        {
            var harness = new Harness();
            var sub = new Ros2Subscription<StringMsg>("/ns/chatter", decodeFailures: harness.Reporter());
            sub.ReceiveDecodeFailure(new Boom());
            Assert.Equal(1, sub.DecodeFailureCount);
            Assert.Single(harness.Lines);
        }
    }

    /// <summary>
    /// SubscriptionDelivery and the handler overload, driven through MockTransportSession. The mock
    /// subscriber's handler stands in for the transport's receive thread.
    /// </summary>
    public class SubscriptionDeliveryTests
    {
        private static string NewTag() => Guid.NewGuid().ToString();

        private static async Task<(Ros2Node, MockTransportSession)> MakeNode()
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/mock:7447"), session);
            return (await ctx.CreateNodeAsync("n", "/ns"), session);
        }

        private static async Task WaitUntil(Func<bool> condition, string message = "condition never held")
        {
            Assert.True(await Eventually(condition), message);
        }

        // MARK: - LatestOnly

        [Fact]
        public async Task BurstWhileTheHandlerIsBlockedDeliversTheFirstAndTheNewestOnly()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            using var gate = new SemaphoreSlim(0);
            using var entered = new SemaphoreSlim(0);
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                message =>
                {
                    delivered.Append(message.Seq);
                    if (message.Seq == 0)
                    {
                        entered.Release();
                        gate.Wait(DefaultTimeout);
                    }
                });
            var feed = session.Subscribers[0].Handler;

            feed(new SeqMsg(tag, 0).Cdr, 0);
            Assert.True(entered.Wait(DefaultTimeout));

            // The handler is blocked: every feed only swaps the slot and returns at once.
            TimeSpan slowest = TimeSpan.Zero;
            for (uint seq = 1; seq <= 200; seq++)
            {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                feed(new SeqMsg(tag, seq).Cdr, 0);
                if (sw.Elapsed > slowest) slowest = sw.Elapsed;
            }
            Assert.True(slowest < TimeSpan.FromSeconds(0.5), "a feed waited on the blocked handler");
            gate.Release();

            await WaitUntil(() => delivered.Value.LastOrDefault() == 200);
            Assert.Equal(new uint[] { 0, 200 }, delivered.Value);
            // The superseded payloads were never decoded.
            Assert.Equal(new uint[] { 0, 200 }, DecodeLog.Shared.Decoded(tag));
            sub.Cancel();
        }

        [Fact]
        public async Task HandlerRunsSeriallyAndInArrivalOrder()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            int inFlight = 0, maxInFlight = 0;
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                message =>
                {
                    var now = Interlocked.Increment(ref inFlight);
                    int seen;
                    while ((seen = Volatile.Read(ref maxInFlight)) < now
                           && Interlocked.CompareExchange(ref maxInFlight, now, seen) != seen) { }
                    delivered.Append(message.Seq);
                    if (message.Seq % 7 == 0) Thread.Sleep(1);
                    Interlocked.Decrement(ref inFlight);
                });
            var feed = session.Subscribers[0].Handler;

            const int threads = 4;
            const uint perThread = 300;
            Parallel.For(0, threads, t =>
            {
                for (uint i = 0; i < perThread; i++) feed(new SeqMsg(tag, (uint)t * 10_000 + i).Cdr, 0);
            });
            // A sentinel fed after every thread finished is the newest message, so it is delivered last.
            const uint sentinel = 99_999;
            feed(new SeqMsg(tag, sentinel).Cdr, 0);
            await WaitUntil(() => delivered.Value.LastOrDefault() == sentinel);

            Assert.Equal(1, Volatile.Read(ref maxInFlight));
            for (int t = 0; t < threads; t++)
            {
                var b = (uint)t * 10_000;
                var mine = delivered.Value.Where(v => v >= b && v < b + 10_000).ToList();
                Assert.Equal(mine.OrderBy(v => v), mine);
                Assert.Equal(mine.Count, mine.Distinct().Count());
            }
            sub.Cancel();
        }

        [Fact]
        public async Task SingleFeederSeesStrictlyIncreasingSequenceAndTheLastMessage()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                message =>
                {
                    delivered.Append(message.Seq);
                    Thread.Sleep(2);
                });
            var feed = session.Subscribers[0].Handler;
            for (uint seq = 0; seq < 500; seq++) feed(new SeqMsg(tag, seq).Cdr, 0);
            await WaitUntil(() => delivered.Value.LastOrDefault() == 499);
            var seen = delivered.Value;
            Assert.Equal(seen.OrderBy(v => v), seen);
            Assert.Equal(seen.Count, seen.Distinct().Count());
            Assert.True(seen.Count < 500, "nothing was coalesced");
            sub.Cancel();
        }

        [Fact]
        public async Task MessagesStreamIsFinishedAtCreation()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly);
            session.Subscribers[0].Handler(new SeqMsg(tag, 1).Cdr, 0);
            int count = 0;
            using var cts = new CancellationTokenSource(DefaultTimeout);
            await foreach (var _ in sub.Messages.WithCancellation(cts.Token)) count++;
            Assert.Equal(0, count);
            sub.Cancel();
        }

        [Fact]
        public async Task LatestOnlyReaderKeepsOneSampleAndPassesReliabilityAndDurabilityThrough()
        {
            var (node, session) = await MakeNode();
            var latest = await node.CreateSubscriptionAsync<SeqMsg>("latched", QosProfile.Latched, SubscriptionDelivery.LatestOnly);
            var deep = await node.CreateSubscriptionAsync<SeqMsg>("deep",
                new QosProfile(QosReliability.Reliable, QosDurability.TransientLocal, QosHistory.KeepAll),
                SubscriptionDelivery.LatestOnly);
            var stream = await node.CreateSubscriptionAsync<SeqMsg>("stream", QosProfile.ReliableSensor, SubscriptionDelivery.Stream);

            var qos = session.Subscribers.Select(s => s.Qos).ToList();
            Assert.Equal(new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(1)), qos[0]);
            Assert.Equal(new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(1)), qos[1]);
            Assert.Equal(new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, TransportHistory.KeepLast(10)), qos[2]);
            latest.Cancel();
            deep.Cancel();
            stream.Cancel();
        }

        [Fact]
        public async Task OnMessageAfterABurstDeliversOnlyTheNewest()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly);
            for (uint seq = 1; seq <= 10; seq++) session.Subscribers[0].Handler(new SeqMsg(tag, seq).Cdr, 0);
            // Nothing is decoded while no handler is attached.
            Assert.Empty(DecodeLog.Shared.Decoded(tag));

            var delivered = new Recorder<uint>();
            sub.OnMessage(m => delivered.Append(m.Seq));
            await WaitUntil(() => delivered.Value.SequenceEqual(new uint[] { 10 }));

            session.Subscribers[0].Handler(new SeqMsg(tag, 11).Cdr, 0);
            await WaitUntil(() => delivered.Value.SequenceEqual(new uint[] { 10, 11 }));
            Assert.Equal(new uint[] { 10, 11 }, DecodeLog.Shared.Decoded(tag));
            sub.Cancel();
        }

        [Fact]
        public async Task OnMessageReplacesTheHandler()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var first = new Recorder<uint>();
            var second = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                m => first.Append(m.Seq));
            session.Subscribers[0].Handler(new SeqMsg(tag, 1).Cdr, 0);
            await WaitUntil(() => first.Value.SequenceEqual(new uint[] { 1 }));

            sub.OnMessage(m => second.Append(m.Seq));
            session.Subscribers[0].Handler(new SeqMsg(tag, 2).Cdr, 0);
            await WaitUntil(() => second.Value.SequenceEqual(new uint[] { 2 }));
            Assert.Equal(new uint[] { 1 }, first.Value);
            sub.Cancel();
        }

        // MARK: - Handler at creation

        [Fact]
        public async Task SampleDeliveredDuringCreateSubscriberReachesTheLatestOnlyHandler()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            session.OnCreateSubscriber = handler => handler(new SeqMsg(tag, 42).Cdr, 0);
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.Latched, SubscriptionDelivery.LatestOnly,
                m => delivered.Append(m.Seq));
            await WaitUntil(() => delivered.Value.SequenceEqual(new uint[] { 42 }));
            sub.Cancel();
        }

        [Fact]
        public async Task SampleDeliveredDuringCreateSubscriberReachesTheStreamHandler()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            session.OnCreateSubscriber = handler => handler(new SeqMsg(tag, 7).Cdr, 0);
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.Latched, SubscriptionDelivery.Stream,
                m => delivered.Append(m.Seq));
            // Stream calls the handler inline, so it already ran inside CreateSubscriber.
            Assert.Equal(new uint[] { 7 }, delivered.Value);
            sub.Cancel();
        }

        // MARK: - Cancel()

        [Fact]
        public async Task CancelFromInsideTheHandlerReturnsAndStopsDelivery()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            Ros2Subscription<SeqMsg>? subscription = null;
            var delivered = new Recorder<uint>();
            int cancelled = 0;
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                m =>
                {
                    delivered.Append(m.Seq);
                    Volatile.Read(ref subscription)?.Cancel();
                    Volatile.Write(ref cancelled, 1);
                });
            Volatile.Write(ref subscription, sub);
            var feed = session.Subscribers[0].Handler;

            feed(new SeqMsg(tag, 1).Cdr, 0);
            await WaitUntil(() => Volatile.Read(ref cancelled) == 1);
            Assert.False(session.Subscribers[0].IsActive, "Cancel() did not close the transport subscriber");

            for (uint seq = 2; seq <= 20; seq++) feed(new SeqMsg(tag, seq).Cdr, 0);
            await Task.Delay(100);
            Assert.Equal(new uint[] { 1 }, delivered.Value);
        }

        [Fact]
        public async Task AtMostOneHandlerCallStartsAfterCancelReturns()
        {
            for (int round = 0; round < 20; round++)
            {
                var tag = NewTag();
                var (node, session) = await MakeNode();
                int calls = 0;
                var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                    _ => Interlocked.Increment(ref calls));
                var feed = session.Subscribers[0].Handler;
                int stop = 0;
                var feeder = new Thread(() =>
                {
                    uint seq = 0;
                    while (Volatile.Read(ref stop) == 0)
                    {
                        feed(new SeqMsg(tag, seq).Cdr, 0);
                        seq = unchecked(seq + 1);
                    }
                }) { IsBackground = true };
                feeder.Start();
                await WaitUntil(() => Volatile.Read(ref calls) >= 3);

                sub.Cancel();
                var atCancel = Volatile.Read(ref calls);
                await Task.Delay(20);
                Volatile.Write(ref stop, 1);
                await Task.Delay(20);
                Assert.True(Volatile.Read(ref calls) - atCancel <= 1, $"round {round}");
                feeder.Join(DefaultTimeout);
            }
        }

        // MARK: - Decode failures

        [Fact]
        public async Task DecodeFailuresAreCountedAndDeliveryGoesOn()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.LatestOnly,
                m => delivered.Append(m.Seq));
            var feed = session.Subscribers[0].Handler;

            feed(new byte[] { 0x00, 0x01 }, 0);
            await WaitUntil(() => sub.DecodeFailureCount == 1);
            feed(new SeqMsg(tag, 5).Cdr, 0);
            await WaitUntil(() => delivered.Value.SequenceEqual(new uint[] { 5 }));
            Assert.Equal(1, sub.DecodeFailureCount);
            sub.Cancel();
        }

        // MARK: - Stream

        [Fact]
        public async Task StreamWithAHandlerStillBuffersTheNewestHundredMessages()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var delivered = new Recorder<uint>();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq", QosProfile.SensorData, SubscriptionDelivery.Stream,
                m => delivered.Append(m.Seq));
            for (uint seq = 1; seq <= 150; seq++) session.Subscribers[0].Handler(new SeqMsg(tag, seq).Cdr, 0);
            // The handler ran on the feeding thread, once per message.
            Assert.Equal(Enumerable.Range(1, 150).Select(i => (uint)i), delivered.Value);
            Assert.Equal(150, DecodeLog.Shared.Decoded(tag).Count);

            sub.Cancel();
            var buffered = new List<uint>();
            using var cts = new CancellationTokenSource(DefaultTimeout);
            await foreach (var m in sub.Messages.WithCancellation(cts.Token)) buffered.Add(m.Seq);
            Assert.Equal(Enumerable.Range(51, 100).Select(i => (uint)i), buffered);
        }

        [Fact]
        public async Task CreateSubscriptionWithoutDeliveryKeepsTheStreamBehavior()
        {
            var tag = NewTag();
            var (node, session) = await MakeNode();
            var sub = await node.CreateSubscriptionAsync<SeqMsg>("seq");
            Assert.Equal(TransportHistory.KeepLast(10), session.Subscribers[0].Qos.History);
            session.Subscribers[0].Handler(new SeqMsg(tag, 3).Cdr, 0);
            var got = await sub.Messages.Take(1);
            Assert.Equal(3u, Assert.Single(got).Seq);
            sub.Cancel();
        }
    }
}
