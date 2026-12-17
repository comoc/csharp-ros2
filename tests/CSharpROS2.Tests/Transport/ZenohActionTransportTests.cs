// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohActionTransportTests.swift
// End-to-end action flows over the Zenoh transport via MockZenohClient.
//
// Note: the C# Zenoh action client applies feedback / status samples to its pending table
// synchronously on the subscriber callback (no event pump), so the ordering tests below check
// the same guarantees without a drain barrier.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohActionTransportTests
    {
        private static readonly DateTime Epoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);

        private static async Task<(MockZenohClient, ZenohTransportSession)> OpenAsync()
        {
            var mock = new MockZenohClient();
            var session = new ZenohTransportSession(mock);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId: 0));
            return (mock, session);
        }

        private static ActionRoleTypeHashes DefaultHashes() =>
            new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);

        private static TransportActionServerHandlers DefaultHandlers() => new TransportActionServerHandlers(
            (_, _) => Task.FromResult((true, 0, 0u)),
            _ => Task.FromResult(Array.Empty<byte>()),
            _ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>())));

        private static ITransportActionServer MakeServer(ZenohTransportSession session) =>
            session.CreateActionServer("/fibonacci", "example_interfaces/action/Fibonacci", DefaultHashes(),
                TransportQoS.Default, DefaultHandlers());

        private static ITransportActionClient MakeClient(ZenohTransportSession session) =>
            session.CreateActionClient("/fibonacci", "example_interfaces/action/Fibonacci", DefaultHashes(),
                TransportQoS.Default);

        /// <summary>Sends one goal that the mock server accepts.</summary>
        private static async Task<SendGoalAck> SendAcceptedGoal(ITransportActionClient client, MockZenohClient mock,
            byte[] goalId)
        {
            mock.GetReplyHandler = (keyExpr, _) => keyExpr.Contains("/_action/send_goal/")
                ? ActionFrameDecoder.EncodeSendGoalResponse(true, 0, 0)
                : null;
            var ack = await client.SendGoalAsync(goalId, Array.Empty<byte>(), TimeSpan.FromSeconds(2));
            Assert.True(ack.Accepted);
            return ack;
        }

        private static async Task<List<T>> Drain<T>(AsyncQueue<T> queue)
        {
            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(5));
            var output = new List<T>();
            await foreach (var item in queue.WithCancellation(cts.Token)) output.Add(item);
            return output;
        }

        private static byte[] Frame(byte[] goalId, params byte[] body) =>
            new byte[] { 0, 1, 0, 0 }.Concat(goalId).Concat(body).ToArray();

        private static byte[] Rep(byte b) => Enumerable.Repeat(b, 16).ToArray();

        [Fact]
        public async Task CloseWalksActionServersAndClients()
        {
            var (_, session) = await OpenAsync();
            var server = MakeServer(session);
            var client = MakeClient(session);
            Assert.True(server.IsActive);
            Assert.True(client.IsActive);

            session.Close();

            Assert.False(server.IsActive);
            Assert.False(client.IsActive);
        }

        [Fact]
        public async Task ServerSendGoalQueryRoutesToHandler()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var accepted = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
                byte[]? seenGoalId = null, seenGoal = null;
                var server = session.CreateActionServer("/fibonacci", "example_interfaces/action/Fibonacci",
                    DefaultHashes(), TransportQoS.Default, new TransportActionServerHandlers(
                        (goalId, goalCDR) =>
                        {
                            seenGoalId = goalId;
                            seenGoal = goalCDR;
                            accepted.TrySetResult(true);
                            return Task.FromResult((true, 7, 11u));
                        },
                        _ => Task.FromResult(Array.Empty<byte>()),
                        _ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>()))));
                Assert.True(server.IsActive);

                var goalId = Rep(0xAA);
                // Shaped as rmw_zenoh_cpp emits it: [header | uuid[16] | bare goal (order = 5)].
                var frame = Frame(goalId, 5, 0, 0, 0);
                var key = ((ZenohTransportActionServerImpl)server).SendGoalKeyExpr;
                var replies = await mock.DeliverQueryAsync(key, frame);

                Assert.True(await Task.WhenAny(accepted.Task, Task.Delay(20000)) == accepted.Task);
                Assert.Equal(16, seenGoalId!.Length);
                // The bare wire body reaches the umbrella behind exactly one header.
                Assert.Equal(new byte[] { 0, 1, 0, 0, 5, 0, 0, 0 }, seenGoal);
                Assert.Single(replies);
                var resp = ActionFrameDecoder.DecodeSendGoalResponse(replies[0]);
                Assert.True(resp.Accepted);
                Assert.Equal(7, resp.StampSec);
                Assert.Equal(11u, resp.StampNanosec);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerPublishFeedbackEmitsToFeedbackKey()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var impl = (ZenohTransportActionServerImpl)MakeServer(session);
                var goalId = Rep(0xAA);
                // The umbrella hands over feedback with its own encapsulation header.
                impl.PublishFeedback(goalId, new byte[] { 0, 1, 0, 0, 0x77 });
                var writes = mock.PutsFor(impl.FeedbackKeyExpr);
                Assert.Single(writes);
                // Exactly one header on the wire: [header | uuid[16] | bare feedback].
                Assert.Equal(Frame(goalId, 0x77), writes[0].Payload);
                var (parsedId, fb) = ActionFrameDecoder.DecodeFeedbackMessage(writes[0].Payload);
                Assert.Equal(goalId, parsedId);
                Assert.Equal(new byte[] { 0, 1, 0, 0, 0x77 }, fb);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerDeclaresLivelinessToken()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                MakeServer(session);
                Assert.Equal(3, mock.DeclaredLivelinessTokens.Count(t => t.Contains("/SS/")));
                Assert.Equal(2, mock.DeclaredLivelinessTokens.Count(t => t.Contains("/MP/")));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ClientSendGoalAcceptedYieldsFeedback()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                var goalId = Rep(0xAA);
                byte[]? sentGoalFrame = null;
                mock.GetReplyHandler = (keyExpr, payload) =>
                {
                    if (!keyExpr.Contains("/_action/send_goal/")) return null;
                    sentGoalFrame = payload;
                    return ActionFrameDecoder.EncodeSendGoalResponse(true, 99, 0);
                };

                var ack = await client.SendGoalAsync(goalId, new byte[] { 0, 1, 0, 0, 5, 0, 0, 0 }, TimeSpan.FromSeconds(2));
                Assert.True(ack.Accepted);
                Assert.Equal(99, ack.StampSec);
                // No inner encapsulation header: a real rmw server reads order = 5, not 256.
                Assert.Equal(Frame(goalId, 5, 0, 0, 0), sentGoalFrame);

                var feedbackKey = ((ZenohTransportActionClientImpl)client).FeedbackKeyExpr;
                mock.DeliverSubscriberSample(feedbackKey, Frame(goalId, 0x77), null);

                using var cts = new CancellationTokenSource(5000);
                var (has, received) = await ack.Feedback.ReadAsync(cts.Token);
                Assert.True(has);
                Assert.Equal(new byte[] { 0, 1, 0, 0, 0x77 }, received);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ClientGetResultBlocksUntilReply()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                mock.GetReplyHandler = (keyExpr, _) => keyExpr.Contains("/_action/get_result/")
                    ? ActionFrameDecoder.EncodeGetResultResponse(4, new byte[] { 0, 1, 0, 0, 4, 0xAA, 0xBB })
                    : null;
                var ack = await client.GetResultAsync(Rep(0xAA), TimeSpan.FromSeconds(2));
                Assert.Equal(4, ack.Status);
                // ResultCDR is the whole response: [header | status | result].
                Assert.Equal(new byte[] { 0, 1, 0, 0, 4, 0xAA, 0xBB }, ack.ResultCDR);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ClientStatusFiltersByGoalId()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                var myGoal = Rep(0xAA);
                var otherGoal = Rep(0xBB);
                var ack = await SendAcceptedGoal(client, mock, myGoal);

                var statusKey = ((ZenohTransportActionClientImpl)client).StatusKeyExpr;
                var frame = ActionFrameDecoder.EncodeStatusArray(new[]
                {
                    new ActionStatusEntry(otherGoal, 0, 0, 2),
                    new ActionStatusEntry(myGoal, 0, 0, 1),
                    new ActionStatusEntry(myGoal, 0, 0, 4),
                });
                mock.DeliverSubscriberSample(statusKey, frame, null);

                Assert.Equal(new sbyte[] { 1, 4 }, (await Drain(ack.Status)).Select(u => u.Status).ToArray());
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        /// <summary>The last feedback and the terminal status arrive back to back: no feedback is dropped.</summary>
        [Fact]
        public async Task ClientFeedbackBeforeTerminalStatusIsDeliveredInOrder()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                var goalId = Rep(0xAA);
                var ack = await SendAcceptedGoal(client, mock, goalId);
                var impl = (ZenohTransportActionClientImpl)client;

                const int count = 200;
                for (int i = 0; i < count; i++)
                    mock.DeliverSubscriberSample(impl.FeedbackKeyExpr, Frame(goalId, (byte)i), null);
                var terminal = ActionFrameDecoder.EncodeStatusArray(new[] { new ActionStatusEntry(goalId, 0, 0, 4) });
                mock.DeliverSubscriberSample(impl.StatusKeyExpr, terminal, null);

                var received = (await Drain(ack.Feedback)).Select(f => f[f.Length - 1]).ToArray();
                Assert.Equal(Enumerable.Range(0, count).Select(i => (byte)i).ToArray(), received);
                Assert.Equal(new sbyte[] { 4 }, (await Drain(ack.Status)).Select(u => u.Status).ToArray());
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        /// <summary>Ending the goal on the get_result reply keeps feedback received before the reply.</summary>
        [Fact]
        public async Task ClientGetResultKeepsFeedbackReceivedBeforeTheReply()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                var goalId = Rep(0xAA);
                var ack = await SendAcceptedGoal(client, mock, goalId);
                var impl = (ZenohTransportActionClientImpl)client;

                const int count = 200;
                for (int i = 0; i < count; i++)
                    mock.DeliverSubscriberSample(impl.FeedbackKeyExpr, Frame(goalId, (byte)i), null);
                mock.GetReplyHandler = (keyExpr, _) => keyExpr.Contains("/_action/get_result/")
                    ? ActionFrameDecoder.EncodeGetResultResponse(4, new byte[] { 0, 1, 0, 0, 4 })
                    : null;
                var result = await client.GetResultAsync(goalId, TimeSpan.FromSeconds(2));
                Assert.Equal(4, result.Status);

                var received = (await Drain(ack.Feedback)).Select(f => f[f.Length - 1]).ToArray();
                Assert.Equal(Enumerable.Range(0, count).Select(i => (byte)i).ToArray(), received);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task WaitForActionServerThrowsOnTimeout()
        {
            var (_, session) = await OpenAsync();
            try
            {
                var client = MakeClient(session);
                var e = await Assert.ThrowsAsync<TransportException>(
                    () => client.WaitForActionServerAsync(TimeSpan.FromMilliseconds(300)));
                Assert.Equal(TransportErrorKind.ActionServerUnavailable, e.Kind);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        /// <summary>Feedback and status go out through one blocking publisher each; status is transient-local.</summary>
        [Fact]
        public async Task ServerDeclaresBlockingFeedbackAndStatusPublishers()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var impl = (ZenohTransportActionServerImpl)MakeServer(session);
                Assert.Equal(new[] { impl.FeedbackKeyExpr, impl.StatusKeyExpr }, mock.PublisherDeclarations);
                Assert.Equal(new[]
                {
                    new ZenohPublisherOptions(true),
                    new ZenohPublisherOptions(true, cacheDepth: 1, heartbeatMs: 500),
                }, mock.PublisherOptions);

                var goalId = Rep(1);
                for (int i = 0; i < 3; i++)
                {
                    impl.PublishFeedback(goalId, new byte[] { 0, 1, 0, 0 });
                    impl.PublishStatus(new[] { new ActionStatusEntry(goalId, 0, 0, 2) });
                }
                Assert.Equal(2, mock.PublisherDeclarations.Count);
                Assert.Equal(3, mock.PutsFor(impl.FeedbackKeyExpr).Count);
                Assert.Equal(3, mock.PutsFor(impl.StatusKeyExpr).Count);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        /// <summary>Feedback and status carry the 33-byte rmw_zenoh attachment, numbered per topic.</summary>
        [Fact]
        public async Task ServerFeedbackAndStatusCarryAttachments()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var impl = (ZenohTransportActionServerImpl)MakeServer(session);
                var goalId = Rep(0xAA);
                long before = (DateTime.UtcNow - Epoch).Ticks * 100;
                impl.PublishFeedback(goalId, new byte[] { 0, 1, 0, 0, 7 });
                impl.PublishFeedback(goalId, new byte[] { 0, 1, 0, 0, 8 });
                impl.PublishStatus(new[] { new ActionStatusEntry(goalId, 1, 2, 4) });
                long after = (DateTime.UtcNow - Epoch).Ticks * 100;

                byte[] Gid(string topic)
                {
                    var token = mock.LivelinessDeclarations.First(t => t.Contains("/MP/") && t.Contains(topic));
                    return ZenohWireCodec.EntityGid(token);
                }
                var feedbackGid = Gid("%_action%feedback/");
                var statusGid = Gid("%_action%status/");
                Assert.NotEqual(feedbackGid, statusGid);
                var feedback = mock.PutsFor(impl.FeedbackKeyExpr);
                var status = mock.PutsFor(impl.StatusKeyExpr);
                Assert.Equal(2, feedback.Count);
                Assert.Single(status);
                foreach (var (expectedSeq, sample, gid) in new[]
                         {
                             (0L, feedback[0], feedbackGid), (1L, feedback[1], feedbackGid), (0L, status[0], statusGid),
                         })
                {
                    var bytes = sample.Attachment!;
                    Assert.Equal(33, bytes.Length);
                    Assert.Equal(expectedSeq, BitConverter.ToInt64(bytes, 0));
                    var ts = BitConverter.ToInt64(bytes, 8);
                    Assert.InRange(ts, before, after);
                    Assert.Equal(0x10, bytes[16]);
                    Assert.Equal(gid, bytes.Skip(17).ToArray());
                }
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        /// <summary>A best-effort action still blocks on congestion and keeps the status cache.</summary>
        [Fact]
        public async Task BestEffortActionKeepsBlockingPublishersAndTheStatusCache()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                session.CreateActionServer("/fibonacci", "example_interfaces/action/Fibonacci", DefaultHashes(),
                    new TransportQoS(TransportReliability.BestEffort, TransportDurability.Volatile, TransportHistory.KeepLast(10)),
                    DefaultHandlers());
                Assert.Equal(new[]
                {
                    new ZenohPublisherOptions(true),
                    new ZenohPublisherOptions(true, cacheDepth: 1, heartbeatMs: 500),
                }, mock.PublisherOptions);
                var statusToken = mock.LivelinessDeclarations.First(t => t.Contains("%_action%status/"));
                Assert.EndsWith("/:1:,1:,:,:,,", statusToken);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerCloseUndeclaresFeedbackAndStatusPublishers()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                var server = MakeServer(session);
                server.Close();
                Assert.Equal(new[] { 1, 1 }, mock.PublisherHandles.Select(h => h.CloseCount));
                var impl = (ZenohTransportActionServerImpl)server;
                Assert.ThrowsAny<Exception>(() => impl.PublishFeedback(new byte[16], new byte[] { 0, 1, 0, 0 }));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerCreationFailsCleanlyWhenPublisherDeclarationFails()
        {
            var (mock, session) = await OpenAsync();
            try
            {
                mock.DeclarePublisherShouldThrow = new ZenohException(ZenohErrorKind.KeyExprDeclarationFailed, "boom");
                var e = Assert.Throws<TransportException>(() => MakeServer(session));
                Assert.Equal(TransportErrorKind.PublisherCreationFailed, e.Kind);
                Assert.Empty(mock.QueryableDeclarations);
                Assert.Empty(mock.LivelinessDeclarations);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }
    }
}
