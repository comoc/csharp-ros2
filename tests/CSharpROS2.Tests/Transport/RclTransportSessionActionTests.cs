// Port of swift-ros2 Tests/SwiftROS2TransportTests/RclTransportSessionActionTests.swift

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;
using static CSharpROS2.Tests.Mocks.RclPolling;

namespace CSharpROS2.Tests.Transport
{
    public class RclTransportSessionActionTests
    {
        private const string Fibonacci = "example_interfaces/action/Fibonacci";
        private static readonly byte[] RequestId = Enumerable.Range(0, 24).Select(i => (byte)i).ToArray();
        private static readonly byte[] GoalIdA = Enumerable.Range(1, 16).Select(i => (byte)i).ToArray();
        private static readonly byte[] CdrHeader = { 0x00, 0x01, 0x00, 0x00 }; // XCDR v1 little-endian
        private static readonly byte[] GoalIdB = Enumerable.Range(17, 16).Select(i => (byte)i).ToArray();
        private static readonly ActionRoleTypeHashes NoHashes =
            new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);

        private static byte[] Cat(params byte[][] parts) => parts.SelectMany(p => p).ToArray();

        private static async Task<RclTransportSession> OpenSession(MockRclClient? client = null, bool registerNode = true)
        {
            var s = new RclTransportSession(client ?? new MockRclClient());
            await s.OpenAsync(TransportConfig.Rcl(0));
            if (registerNode) s.RegisterNode("action_node", "/ios");
            return s;
        }

        private static TransportActionServerHandlers MakeHandlers(
            Func<byte[], byte[], Task<(bool, int, uint)>>? onSendGoal = null,
            Func<byte[], Task<byte[]>>? onCancelGoal = null,
            Func<byte[], Task<GetResultAck>>? onGetResult = null) =>
            new TransportActionServerHandlers(
                onSendGoal ?? ((_, __) => Task.FromResult((true, 7, 9u))),
                onCancelGoal ?? (_ => Task.FromResult(Array.Empty<byte>())),
                onGetResult ?? (_ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>()))));

        private static TransportException AssertTransportError(TransportErrorKind kind, Action action)
        {
            var e = Assert.Throws<TransportException>(action);
            Assert.Equal(kind, e.Kind);
            return e;
        }

        private static async Task AssertTransportErrorAsync(TransportErrorKind kind, Func<Task> action)
        {
            var e = await Assert.ThrowsAsync<TransportException>(action);
            Assert.Equal(kind, e.Kind);
        }

        private static List<RclGoalEvent> Events(MockRclActionServer s) => s.GoalStateUpdates.Select(u => u.Event).ToList();

        // MARK: - Action server

        [Fact]
        public async Task CreateActionServerRequiresNode()
        {
            var s = await OpenSession(registerNode: false);
            AssertTransportError(TransportErrorKind.SubscriberCreationFailed,
                () => s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers()));
        }

        [Fact]
        public async Task CreateActionServerRejectsEmptyNameAndType()
        {
            var s = await OpenSession();
            AssertTransportError(TransportErrorKind.InvalidConfiguration,
                () => s.CreateActionServer("", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers()));
            AssertTransportError(TransportErrorKind.InvalidConfiguration,
                () => s.CreateActionServer("/fibonacci", "", NoHashes, TransportQoS.Default, MakeHandlers()));
        }

        [Fact]
        public async Task CreateActionServerAttachesToCurrentNodeAndPassesQoS()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var qos = new TransportQoS(TransportReliability.BestEffort, TransportDurability.TransientLocal,
                TransportHistory.KeepLast(5));
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, qos, MakeHandlers());
            Assert.Single(client.ActionServersCreated);
            Assert.Equal("/fibonacci", client.ActionServersCreated[0].ActionName);
            Assert.Equal(Fibonacci, client.ActionServersCreated[0].ActionTypeName);
            Assert.Equal(qos, client.ActionServersCreated[0].Qos);
            Assert.Same(client.NodeHandles[0], client.ActionServersCreated[0].Node);
            Assert.Equal("/fibonacci", server.Name);
            Assert.True(server.IsActive);
        }

        [Fact]
        public async Task CreateActionServerSurfacesUnknownActionTypeError()
        {
            var client = new MockRclClient
            {
                CreateActionServerShouldThrow = TransportException.UnsupportedFeature(
                    "action type example_interfaces/action/Unknown has no bundled typesupport in the rcl backend"),
            };
            var s = await OpenSession(client);
            var e = AssertTransportError(TransportErrorKind.UnsupportedFeature,
                () => s.CreateActionServer("/unknown", "example_interfaces/action/Unknown", NoHashes,
                    TransportQoS.Default, MakeHandlers()));
            Assert.Contains("example_interfaces/action/Unknown", e.Detail);
        }

        [Fact]
        public async Task ActionServerGoalAcceptFeedbackResultLifecycle()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            // The umbrella hands the result over as the whole response: [header | status | pad (3) | int32 42].
            var resultBody = Cat(CdrHeader, new byte[] { 0x04, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00 });
            byte[]? receivedGoal = null;
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers(
                onSendGoal: (_, goalCDR) =>
                {
                    receivedGoal = goalCDR;
                    return Task.FromResult((true, 7, 9u));
                },
                onGetResult: _ => Task.FromResult(new GetResultAck(4, resultBody))));
            var mockServer = client.ActionServersCreated[0];

            // Goal request → accepted response with the handler's stamp; accept-before-respond.
            var goalFrame = Cat(CdrHeader, GoalIdA, new byte[] { 0xAA, 0xBB });
            mockServer.FireGoalRequest(goalFrame, RequestId);
            Assert.True(await Eventually(() => mockServer.GoalResponsesSent.Count == 1),
                "goal response was not sent within the timeout");
            // The umbrella receives the goal behind exactly one header.
            Assert.Equal(Cat(CdrHeader, new byte[] { 0xAA, 0xBB }), receivedGoal);
            Assert.Equal(RequestId, mockServer.GoalResponsesSent[0].RequestId);
            var resp = ActionFrameDecoder.DecodeSendGoalResponse(mockServer.GoalResponsesSent[0].Data);
            Assert.True(resp.Accepted);
            Assert.Equal(7, resp.StampSec);
            Assert.Equal(9u, resp.StampNanosec);
            Assert.Single(mockServer.AcceptedGoals);
            Assert.Equal(GoalIdA, mockServer.AcceptedGoals[0].GoalId);
            Assert.Equal(7, mockServer.AcceptedGoals[0].StampSec);
            Assert.Equal(9u, mockServer.AcceptedGoals[0].StampNanosec);

            // Feedback rides the wire-path FeedbackMessage frame: [header | uuid | bare feedback].
            var fbCDR = Cat(CdrHeader, new byte[] { 0x01, 0x02 });
            server.PublishFeedback(GoalIdA, fbCDR);
            Assert.Equal(new[] { Cat(CdrHeader, GoalIdA, new byte[] { 0x01, 0x02 }) }, mockServer.FeedbackPublished);

            // Executing snapshot → one EXECUTE event, then a status publish.
            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 7, 9, 2) });
            Assert.Equal(new[] { RclGoalEvent.Execute }, Events(mockServer));
            Assert.Equal(1, mockServer.StatusPublishCount);
            Assert.Equal(0, mockServer.NotifyGoalDoneCount);

            // Terminal snapshot → SUCCEED event + notify-goal-done.
            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 7, 9, 4) });
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, Events(mockServer));
            Assert.Equal(2, mockServer.StatusPublishCount);
            Assert.Equal(1, mockServer.NotifyGoalDoneCount);

            // Result request → GetResult response from the umbrella handler.
            mockServer.FireResultRequest(ActionFrameDecoder.EncodeGetResultRequest(GoalIdA), RequestId);
            Assert.True(await Eventually(() => mockServer.ResultResponsesSent.Count == 1),
                "result response was not sent within the timeout");
            Assert.Equal(RequestId, mockServer.ResultResponsesSent[0].RequestId);
            Assert.Equal(Cat(CdrHeader, new byte[] { 0x04, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00 }),
                mockServer.ResultResponsesSent[0].Data);
            var result = ActionFrameDecoder.DecodeGetResultResponse(mockServer.ResultResponsesSent[0].Data);
            Assert.Equal(4, result.Status);
            Assert.Equal(resultBody, result.ResultCDR);
        }

        [Fact]
        public async Task ActionServerStatusSnapshotAcceptsUnseenGoalsBeforeStateSync()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            var mockServer = client.ActionServersCreated[0];

            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 3, 4, 2) });
            Assert.Single(mockServer.AcceptedGoals);
            Assert.Equal(GoalIdA, mockServer.AcceptedGoals[0].GoalId);
            Assert.Equal(3, mockServer.AcceptedGoals[0].StampSec);
            Assert.Equal(new[] { RclGoalEvent.Execute }, Events(mockServer));
            Assert.Equal(1, mockServer.StatusPublishCount);
        }

        [Fact]
        public async Task AcceptVsExecuteSnapshotRaceSerializesMirror()
        {
            // Hold the first AcceptGoal FFI call open while an `executing` snapshot races it from
            // another thread: the snapshot must block on the mirror step instead of firing EXECUTE early.
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            var mockServer = client.ActionServersCreated[0];

            using var acceptEntered = new SemaphoreSlim(0);
            using var releaseAccept = new SemaphoreSlim(0);
            client.OnAcceptGoal = () =>
            {
                client.OnAcceptGoal = null; // hold only the first accept open
                acceptEntered.Release();
                releaseAccept.Wait();
            };

            // Thread A: goal-response path → EnsureAcceptedInRcl → AcceptGoal (parked).
            mockServer.FireGoalRequest(ActionFrameDecoder.EncodeSendGoalRequest(GoalIdA, Array.Empty<byte>()), RequestId);
            Assert.True(acceptEntered.Wait(TimeSpan.FromSeconds(2)), "acceptGoal was not reached within the timeout");

            // Thread B: executing snapshot racing the in-flight accept.
            var statusDone = false;
            var thread = new Thread(() =>
            {
                try { server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 7, 9, 2) }); } catch { }
                Volatile.Write(ref statusDone, true);
            }) { IsBackground = true };
            thread.Start();
            await Task.Delay(200);
            Assert.False(Volatile.Read(ref statusDone), "executing snapshot overtook the in-flight accept");
            Assert.Empty(mockServer.GoalStateUpdates);

            // Release the accept: accept first, then exactly one EXECUTE transition.
            releaseAccept.Release();
            Assert.True(await Eventually(() => Volatile.Read(ref statusDone)),
                "executing snapshot did not complete within the timeout");
            Assert.Single(mockServer.AcceptedGoals);
            Assert.Equal(GoalIdA, mockServer.AcceptedGoals[0].GoalId);
            Assert.Equal(new[] { RclGoalEvent.Execute }, Events(mockServer));
        }

        [Fact]
        public async Task StatusSnapshotRetriesAcceptAfterFailure()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            var mockServer = client.ActionServersCreated[0];
            var entry = new ActionStatusEntry(GoalIdA, 3, 4, 2);

            client.AcceptGoalShouldThrow = TransportException.PublishFailed("rcl says no");
            server.PublishStatus(new[] { entry });
            Assert.Empty(mockServer.AcceptedGoals);
            Assert.Empty(mockServer.GoalStateUpdates); // no events against an unaccepted goal

            client.AcceptGoalShouldThrow = null;
            server.PublishStatus(new[] { entry });
            Assert.Single(mockServer.AcceptedGoals);
            Assert.Equal(new[] { RclGoalEvent.Execute }, Events(mockServer));
        }

        [Fact]
        public async Task StatusSnapshotPartialChainAdvancesMirrorToReachedState()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            var mockServer = client.ActionServersCreated[0];
            var succeeded = new ActionStatusEntry(GoalIdA, 3, 4, 4);

            client.UpdateGoalStateShouldThrowOn = new HashSet<RclGoalEvent> { RclGoalEvent.Succeed };
            server.PublishStatus(new[] { succeeded });
            Assert.Equal(new[] { RclGoalEvent.Execute }, Events(mockServer));
            Assert.Equal(0, mockServer.NotifyGoalDoneCount);

            client.UpdateGoalStateShouldThrowOn = new HashSet<RclGoalEvent>();
            server.PublishStatus(new[] { succeeded });
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, Events(mockServer));
            Assert.Equal(1, mockServer.NotifyGoalDoneCount);
        }

        [Fact]
        public async Task TerminalMirrorStateIsAbsorbing()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            var mockServer = client.ActionServersCreated[0];

            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 3, 4, 4) });
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, Events(mockServer));
            Assert.Equal(1, mockServer.NotifyGoalDoneCount);

            // Stale non-terminal snapshot after the terminal one: absorbed.
            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 3, 4, 3) });
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, Events(mockServer));
            Assert.Equal(1, mockServer.NotifyGoalDoneCount);

            // Repeated terminal snapshot: no event replay, no second notify.
            server.PublishStatus(new[] { new ActionStatusEntry(GoalIdA, 3, 4, 4) });
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, Events(mockServer));
            Assert.Equal(1, mockServer.NotifyGoalDoneCount);
        }

        [Fact]
        public void ActionServerGoalEventChains()
        {
            Assert.Equal(new[] { RclGoalEvent.Execute }, RclTransportActionServer.GoalEvents(1, 2));
            Assert.Equal(new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed }, RclTransportActionServer.GoalEvents(1, 4));
            Assert.Equal(new[] { RclGoalEvent.CancelGoal, RclGoalEvent.Canceled }, RclTransportActionServer.GoalEvents(1, 5));
            Assert.Equal(new[] { RclGoalEvent.CancelGoal }, RclTransportActionServer.GoalEvents(2, 3));
            Assert.Equal(new[] { RclGoalEvent.Canceled }, RclTransportActionServer.GoalEvents(3, 5));
            Assert.Equal(new[] { RclGoalEvent.Abort }, RclTransportActionServer.GoalEvents(2, 6));
            Assert.Empty(RclTransportActionServer.GoalEvents(4, 4));
            Assert.Empty(RclTransportActionServer.GoalEvents(4, 2));
        }

        [Fact]
        public async Task ActionServerHandlerThrowsDropsResponse()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var handlerRan = false;
            s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers(
                onSendGoal: (_, __) =>
                {
                    handlerRan = true;
                    throw TransportException.ServiceHandlerFailed("boom");
                }));
            var mockServer = client.ActionServersCreated[0];
            mockServer.FireGoalRequest(ActionFrameDecoder.EncodeSendGoalRequest(GoalIdA, Array.Empty<byte>()), RequestId);
            Assert.True(await Eventually(() => handlerRan), "handler did not run within the timeout");
            await Task.Delay(100);
            Assert.Empty(mockServer.GoalResponsesSent);
            Assert.Empty(mockServer.AcceptedGoals);
        }

        [Fact]
        public async Task ActionServerCancelRoundTrip()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var cancelResponse = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
            var receivedRequests = new List<byte[]>();
            s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers(
                onCancelGoal: req =>
                {
                    lock (receivedRequests) receivedRequests.Add(req);
                    return Task.FromResult(cancelResponse);
                }));
            var mockServer = client.ActionServersCreated[0];
            var cancelRequest = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x11, 0x22 };
            mockServer.FireCancelRequest(cancelRequest, RequestId);
            Assert.True(await Eventually(() => mockServer.CancelResponsesSent.Count == 1),
                "cancel response was not sent within the timeout");
            lock (receivedRequests) Assert.Equal(new[] { cancelRequest }, receivedRequests);
            Assert.Equal(cancelResponse, mockServer.CancelResponsesSent[0].Data);
            Assert.Equal(RequestId, mockServer.CancelResponsesSent[0].RequestId);
        }

        [Fact]
        public async Task ActionServerCloseDestroysExactlyOnce()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            server.Close();
            server.Close();
            Assert.Single(client.ActionServersDestroyed);
            Assert.False(server.IsActive);
        }

        [Fact]
        public async Task CreateActionServerDuringCloseDestroysAndThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            client.OnCreateActionServer = () =>
            {
                try { s.Close(); } catch { }
            };
            AssertTransportError(TransportErrorKind.NotConnected,
                () => s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers()));
            Assert.Single(client.ActionServersDestroyed);
        }

        // MARK: - Action client

        [Fact]
        public async Task CreateActionClientAttachesToCurrentNodeAndPassesQoS()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile,
                TransportHistory.KeepLast(3));
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, qos);
            Assert.Single(client.ActionClientsCreated);
            Assert.Equal("/fibonacci", client.ActionClientsCreated[0].ActionName);
            Assert.Equal(Fibonacci, client.ActionClientsCreated[0].ActionTypeName);
            Assert.Equal(qos, client.ActionClientsCreated[0].Qos);
            Assert.Same(client.NodeHandles[0], client.ActionClientsCreated[0].Node);
            Assert.Equal("/fibonacci", actionClient.Name);
            Assert.True(actionClient.IsActive);
        }

        /// <summary>Resolve each goal request inline (the mock's send hook) with the given response.</summary>
        private static void RespondToGoalsInline(MockRclClient client, Func<long, byte[]> response)
        {
            client.OnSendGoalRequest = (seq, _) =>
                client.ActionClientsCreated.FirstOrDefault()?.FireGoalResponse(seq, response(seq));
        }

        [Fact]
        public async Task ClientSendGoalCorrelatesInterleavedGoals()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            // Stamp derived from the sequence number, so correlation mistakes surface as wrong stamps.
            RespondToGoalsInline(client, seq => ActionFrameDecoder.EncodeSendGoalResponse(true, (int)seq, 0));
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);

            var ackA = Task.Run(() => actionClient.SendGoalAsync(GoalIdA, new byte[] { 0x0A }, TimeSpan.FromSeconds(2)));
            var ackB = Task.Run(() => actionClient.SendGoalAsync(GoalIdB, new byte[] { 0x0B }, TimeSpan.FromSeconds(2)));
            var a = await ackA;
            var b = await ackB;
            Assert.True(a.Accepted);
            Assert.True(b.Accepted);

            var mockClient = client.ActionClientsCreated[0];
            Assert.Equal(2, mockClient.GoalRequestsSent.Count);
            var frameA = ActionFrameDecoder.EncodeSendGoalRequest(GoalIdA, new byte[] { 0x0A });
            var seqA = mockClient.GoalRequestsSent.Single(r => r.Data.SequenceEqual(frameA)).Seq;
            var frameB = ActionFrameDecoder.EncodeSendGoalRequest(GoalIdB, new byte[] { 0x0B });
            var seqB = mockClient.GoalRequestsSent.Single(r => r.Data.SequenceEqual(frameB)).Seq;
            Assert.Equal((int)seqA, a.StampSec);
            Assert.Equal((int)seqB, b.StampSec);
        }

        [Fact]
        public async Task ClientSendGoalRejectedFinishesStreams()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            RespondToGoalsInline(client, _ => ActionFrameDecoder.EncodeSendGoalResponse(false, 0, 0));
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var ack = await actionClient.SendGoalAsync(GoalIdA, Array.Empty<byte>(), TimeSpan.FromSeconds(2));
            Assert.False(ack.Accepted);
            // Rejected goal: both streams are already finished.
            var feedbackFrames = 0;
            await foreach (var _ in ack.Feedback) feedbackFrames += 1;
            Assert.Equal(0, feedbackFrames);
            var statusUpdates = 0;
            await foreach (var _ in ack.Status) statusUpdates += 1;
            Assert.Equal(0, statusUpdates);
        }

        [Fact]
        public async Task ClientSendGoalSendFailureThrows()
        {
            var client = new MockRclClient { SendGoalRequestShouldThrow = TransportException.PublishFailed("rcl says no") };
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.PublishFailed,
                () => actionClient.SendGoalAsync(GoalIdA, Array.Empty<byte>(), TimeSpan.FromSeconds(2)));
        }

        [Fact]
        public async Task ClientFeedbackAndStatusRouteToGoalStreams()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            RespondToGoalsInline(client, _ => ActionFrameDecoder.EncodeSendGoalResponse(true, 1, 0));
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var ack = await actionClient.SendGoalAsync(GoalIdA, Array.Empty<byte>(), TimeSpan.FromSeconds(2));
            Assert.True(ack.Accepted);

            var mockClient = client.ActionClientsCreated[0];
            // rmw_serialize hands over the feedback frame with the body bare.
            mockClient.FireFeedback(Cat(CdrHeader, GoalIdA, new byte[] { 0x05, 0x06 }));
            // A feedback frame for an unrelated goal must not reach this stream.
            mockClient.FireFeedback(ActionFrameDecoder.EncodeFeedbackMessage(GoalIdB, new byte[] { 0xFF }));
            mockClient.FireStatus(new[] { new RclGoalStatusRecord(GoalIdA, 1, 0, 2) });
            // Terminal status finishes both streams.
            mockClient.FireStatus(new[] { new RclGoalStatusRecord(GoalIdA, 1, 0, 4) });

            var feedbackFrames = new List<byte[]>();
            await foreach (var frame in ack.Feedback) feedbackFrames.Add(frame);
            // The umbrella receives the feedback behind exactly one header.
            Assert.Equal(new[] { Cat(CdrHeader, new byte[] { 0x05, 0x06 }) }, feedbackFrames);
            var statuses = new List<sbyte>();
            await foreach (var update in ack.Status) statuses.Add(update.Status);
            Assert.Equal(new sbyte[] { 2, 4 }, statuses);
        }

        [Fact]
        public async Task ClientGetResultRoundTrip()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var resultBody = Cat(CdrHeader, new byte[] { 0x04, 0x07 }); // the whole response, as the umbrella decodes it
            var ackTask = actionClient.GetResultAsync(GoalIdA, TimeSpan.FromSeconds(2));
            var mockClient = client.ActionClientsCreated[0];
            Assert.True(await Eventually(() => mockClient.ResultRequestsSent.Count == 1),
                "result request was not sent within the timeout");
            Assert.Equal(ActionFrameDecoder.EncodeGetResultRequest(GoalIdA), mockClient.ResultRequestsSent[0].Data);
            var seq = mockClient.ResultRequestsSent[0].Seq;
            mockClient.FireResultResponse(seq, Cat(CdrHeader, new byte[] { 0x04, 0x07 })); // status, then a 1-byte result
            var ack = await ackTask;
            Assert.Equal(4, ack.Status);
            Assert.Equal(resultBody, ack.ResultCDR);
        }

        /// <summary>
        /// Regression: a "no timeout" stand-in (Swift <c>.seconds(Int.max)</c>, here <c>TimeSpan.MaxValue</c>)
        /// must not trap in the timeout race, and GetResult must genuinely wait for the delayed reply.
        /// </summary>
        [Fact]
        public async Task ClientGetResultWithHugeTimeoutDoesNotTrapAndWaitsForDelayedReply()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var resultBody = Cat(CdrHeader, new byte[] { 0x04, 0x07 }); // umbrella-shaped: [header | status | result]
            var ackTask = actionClient.GetResultAsync(GoalIdA, TimeSpan.MaxValue);
            var mockClient = client.ActionClientsCreated[0];
            Assert.True(await Eventually(() => mockClient.ResultRequestsSent.Count == 1),
                "result request was not sent within the timeout");
            var seq = mockClient.ResultRequestsSent[0].Seq;
            _ = Task.Run(async () =>
            {
                await Task.Delay(200);
                mockClient.FireResultResponse(seq, ActionFrameDecoder.EncodeGetResultResponse(4, resultBody));
            });
            var ack = await ackTask;
            Assert.Equal(4, ack.Status);
            Assert.Equal(resultBody, ack.ResultCDR);
        }

        /// <summary>
        /// C#-only regression: an action client reachable only through its transport callbacks must survive
        /// a GC (as when every caller is suspended in an await), or its pending reply is dropped and the call
        /// never finishes.
        /// </summary>
        [Fact]
        public async Task ClientGetResultSurvivesAGcWhileAwaiting()
        {
            var client = new MockRclClient();
            var (clientRef, ackRef) = await StartGetResultHoldingNothing(client);
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            Assert.True(clientRef.TryGetTarget(out _), "the action client was collected while a call was pending");
            Assert.True(ackRef.TryGetTarget(out var ackTask));
            var mockClient = client.ActionClientsCreated[0];
            var resultBody = Cat(CdrHeader, new byte[] { 0x04, 0x07 });
            mockClient.FireResultResponse(mockClient.ResultRequestsSent[0].Seq,
                ActionFrameDecoder.EncodeGetResultResponse(4, resultBody));
            Assert.Equal(4, (await ackTask!).Status);
        }

        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
        private async Task<(WeakReference<ITransportActionClient>, WeakReference<Task<GetResultAck>>)>
            StartGetResultHoldingNothing(MockRclClient client)
        {
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var ackTask = actionClient.GetResultAsync(GoalIdA, TimeSpan.MaxValue);
            Assert.True(await Eventually(() => client.ActionClientsCreated[0].ResultRequestsSent.Count == 1));
            return (new WeakReference<ITransportActionClient>(actionClient),
                new WeakReference<Task<GetResultAck>>(ackTask));
        }

        [Fact]
        public async Task ClientCancelGoalRoundTrip()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var ackTask = actionClient.CancelGoalAsync(GoalIdA, null, null, TimeSpan.FromSeconds(2));
            var mockClient = client.ActionClientsCreated[0];
            Assert.True(await Eventually(() => mockClient.CancelRequestsSent.Count == 1),
                "cancel request was not sent within the timeout");

            // Expected CancelGoal_Request frame: header + uuid + zero stamp.
            var expectedRequest = Cat(CdrHeader, GoalIdA, new byte[8]);
            Assert.Equal(expectedRequest, mockClient.CancelRequestsSent[0].Data);

            // CancelGoal_Response: return_code 0, one goal canceling.
            var response = Cat(CdrHeader, new byte[] { 0, 0, 0, 0 }, BitConverter.GetBytes(1u), GoalIdA,
                BitConverter.GetBytes(11), BitConverter.GetBytes(22u));
            mockClient.FireCancelResponse(mockClient.CancelRequestsSent[0].Seq, response);

            var ack = await ackTask;
            Assert.Equal(0, ack.ReturnCode);
            Assert.Single(ack.GoalsCanceling);
            Assert.Equal(GoalIdA, ack.GoalsCanceling[0].Uuid);
            Assert.Equal(11, ack.GoalsCanceling[0].StampSec);
            Assert.Equal(22u, ack.GoalsCanceling[0].StampNanosec);
        }

        [Fact]
        public async Task CloseDuringPendingGoalResumesWithErrorExactlyOnce()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            var mockClient = client.ActionClientsCreated[0];
            var resumeCount = 0;
            var errors = new List<Exception>();

            var goalTask = Task.Run(async () =>
            {
                try
                {
                    await actionClient.SendGoalAsync(GoalIdA, Array.Empty<byte>(), TimeSpan.FromSeconds(10));
                    Interlocked.Increment(ref resumeCount);
                }
                catch (Exception e)
                {
                    Interlocked.Increment(ref resumeCount);
                    lock (errors) errors.Add(e);
                }
            });
            Assert.True(await Eventually(() => mockClient.GoalRequestsSent.Count == 1),
                "goal request was not sent within the timeout");

            actionClient.Close();
            await goalTask;
            Assert.Equal(1, Volatile.Read(ref resumeCount));
            Assert.Single(errors);
            var te = Assert.IsType<TransportException>(errors[0]);
            Assert.Equal(TransportErrorKind.SessionClosed, te.Kind);
            // A straggler response after close must not double-resume.
            mockClient.FireGoalResponse(mockClient.GoalRequestsSent[0].Seq,
                ActionFrameDecoder.EncodeSendGoalResponse(true, 0, 0));
            await Task.Delay(100);
            Assert.Equal(1, Volatile.Read(ref resumeCount));
            Assert.Single(client.ActionClientsDestroyed);
        }

        [Fact]
        public async Task ClientSendGoalAfterCloseThrowsSessionClosed()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            actionClient.Close();
            actionClient.Close(); // double-close is a no-op
            Assert.Single(client.ActionClientsDestroyed);
            await AssertTransportErrorAsync(TransportErrorKind.SessionClosed,
                () => actionClient.SendGoalAsync(GoalIdA, Array.Empty<byte>(), TimeSpan.FromSeconds(1)));
        }

        [Fact]
        public async Task WaitForActionServerReturnsWhenAvailable()
        {
            var client = new MockRclClient { ActionServerAvailableValue = true };
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            await actionClient.WaitForActionServerAsync(TimeSpan.FromSeconds(2));
        }

        [Fact]
        public async Task WaitForActionServerTimesOutWhenUnavailable()
        {
            var client = new MockRclClient { ActionServerAvailableValue = false };
            var s = await OpenSession(client);
            var actionClient = s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.ActionServerUnavailable,
                () => actionClient.WaitForActionServerAsync(TimeSpan.FromMilliseconds(200)));
        }

        [Fact]
        public async Task CreateActionClientDuringCloseDestroysAndThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            client.OnCreateActionClient = () =>
            {
                try { s.Close(); } catch { }
            };
            AssertTransportError(TransportErrorKind.NotConnected,
                () => s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default));
            Assert.Single(client.ActionClientsDestroyed);
        }

        [Fact]
        public async Task SessionCloseDestroysActionEntitiesBeforeServiceEntities()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.CreateActionServer("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default, MakeHandlers());
            s.CreateActionClient("/fibonacci", Fibonacci, NoHashes, TransportQoS.Default);
            s.CreateServiceServer("/set_bool", "std_srvs/srv/SetBool", null, null, TransportQoS.Default,
                _ => Task.FromResult(Array.Empty<byte>()));
            s.Close();
            Assert.Equal(
                new[] { "actionClient:/fibonacci", "actionServer:/fibonacci", "service:/set_bool", "node:action_node", "context" },
                client.TeardownEvents);
        }
    }
}
