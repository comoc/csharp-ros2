// Port of swift-ros2 Tests/SwiftROS2TransportTests/DDSActionTransportTests.swift
// End-to-end action flows over the DDS transport via MockDDSClient.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class DDSActionTransportTests
    {
        private const string ActionName = "/fibonacci";
        private const string ActionType = "example_interfaces/action/Fibonacci";

        private static async Task<(DDSTransportSession Session, MockDDSClient Mock)> Open()
        {
            var mock = new MockDDSClient();
            var session = new DDSTransportSession(mock);
            await session.OpenAsync(TransportConfig.DdsMulticast(0));
            return (session, mock);
        }

        private static ActionRoleTypeHashes DefaultHashes() =>
            new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);

        private static TransportActionServerHandlers Handlers(
            Func<byte[], byte[], Task<(bool, int, uint)>>? onSendGoal = null,
            Func<byte[], Task<byte[]>>? onCancelGoal = null) =>
            new TransportActionServerHandlers(
                onSendGoal ?? ((_, __) => Task.FromResult((true, 0, 0u))),
                onCancelGoal ?? (_ => Task.FromResult(Array.Empty<byte>())),
                _ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>())));

        private static DDSTransportActionServerImpl MakeServer(DDSTransportSession session,
            TransportActionServerHandlers? handlers = null) =>
            (DDSTransportActionServerImpl)session.CreateActionServer(ActionName, ActionType, DefaultHashes(),
                TransportQoS.Default, handlers ?? Handlers());

        private static DDSTransportActionClientImpl MakeClient(DDSTransportSession session) =>
            (DDSTransportActionClientImpl)session.CreateActionClient(ActionName, ActionType, DefaultHashes(),
                TransportQoS.Default);

        private static byte[] Repeat(byte value, int count) => Enumerable.Repeat(value, count).ToArray();

        private static byte[] Concat(params byte[][] parts) => parts.SelectMany(p => p).ToArray();

        /// <summary>Makes the mock answer requests on the topic ending with <paramref name="suffix"/>.</summary>
        private static void Reply(MockDDSClient mock, string suffix, Func<byte[]> response)
        {
            mock.ServiceReplyHandler = (topic, prefixed) =>
            {
                if (!topic.EndsWith(suffix, StringComparison.Ordinal)) return null;
                RMWRequestId rid;
                try
                {
                    rid = SampleIdentityPrefix.Decode(prefixed).RequestId;
                }
                catch
                {
                    return null;
                }
                return SampleIdentityPrefix.Encode(rid, response());
            };
        }

        private static async Task<List<T>> Collect<T>(AsyncQueue<T> queue)
        {
            var list = new List<T>();
            await foreach (var item in queue) list.Add(item);
            return list;
        }

        private static async Task WaitForWrite(MockDDSClient mock, string topic, double timeoutSeconds)
        {
            var deadline = DateTime.UtcNow.AddSeconds(timeoutSeconds);
            while (DateTime.UtcNow < deadline)
            {
                if (mock.WritesByTopic.TryGetValue(topic, out var entries) && entries.Count > 0) return;
                await Task.Delay(10);
            }
        }

        [Fact]
        public async Task CloseWalksActionServersAndClients()
        {
            var (session, _) = await Open();
            var server = MakeServer(session);
            var client = MakeClient(session);
            Assert.True(server.IsActive);
            Assert.True(client.IsActive);

            session.Close();

            Assert.False(server.IsActive);
            Assert.False(client.IsActive);
        }

        [Fact]
        public async Task ServerOnSendGoalAcceptsAndPublishesStatus()
        {
            var (session, mock) = await Open();
            try
            {
                var accepted = new TaskCompletionSource<(byte[] GoalId, byte[] GoalCDR)>(TaskCreationOptions.RunContinuationsAsynchronously);
                var server = MakeServer(session, Handlers((goalId, goalCDR) =>
                {
                    accepted.TrySetResult((goalId, goalCDR));
                    return Task.FromResult((true, 100, 200u));
                }));

                // Shaped as rmw_cyclonedds_cpp emits it: [header | guid (8) | seq (8) | uuid[16] | bare goal].
                var goalId = Repeat(0xAA, 16);
                var prefixed = Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, Repeat(0xCC, 8),
                    new byte[] { 0x01, 0, 0, 0, 0, 0, 0, 0 }, goalId, new byte[] { 0x11, 0x22 });
                mock.Deliver(server.SendGoalRequestTopic, prefixed, 0);

                var got = await accepted.Task.WaitAsync(TimeSpan.FromSeconds(20));
                Assert.Equal(16, got.GoalId.Length);
                // The bare wire body reaches the umbrella behind exactly one header.
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x11, 0x22 }, got.GoalCDR);

                await WaitForWrite(mock, server.SendGoalReplyTopic, 20);
                var writes = mock.WritesByTopic[server.SendGoalReplyTopic];
                Assert.Single(writes);
                // The reply echoes the 16-byte request header verbatim.
                Assert.Equal(Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, Repeat(0xCC, 8), new byte[] { 0x01, 0, 0, 0, 0, 0, 0, 0 }),
                    writes[0].Take(20).ToArray());
                var (_, decodedReply) = SampleIdentityPrefix.Decode(writes[0]);
                var resp = ActionFrameDecoder.DecodeSendGoalResponse(decodedReply);
                Assert.True(resp.Accepted);
                Assert.Equal(100, resp.StampSec);
                Assert.Equal(200u, resp.StampNanosec);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ServerCancelGoalRoutesToHandler()
        {
            var (session, mock) = await Open();
            try
            {
                var called = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
                // The cancel-response CDR includes its 4-byte encapsulation header.
                var cancelResponseCDR = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xCC, 0xDD };
                var server = MakeServer(session, Handlers((_, __) => Task.FromResult((false, 0, 0u)), req =>
                {
                    called.TrySetResult(req);
                    return Task.FromResult(cancelResponseCDR);
                }));

                var prefixed = SampleIdentityPrefix.Encode(new RMWRequestId(Repeat(0xCC, 8), 2),
                    new byte[] { 0x00, 0x01, 0x00, 0x00, 0x42 });
                mock.Deliver(server.CancelGoalRequestTopic, prefixed, 0);
                Assert.NotEmpty(await called.Task.WaitAsync(TimeSpan.FromSeconds(20)));

                await WaitForWrite(mock, server.CancelGoalReplyTopic, 20);
                var writes = mock.WritesByTopic[server.CancelGoalReplyTopic];
                Assert.Single(writes);
                var (_, decoded) = SampleIdentityPrefix.Decode(writes[0]);
                Assert.Equal(cancelResponseCDR, decoded);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ServerPublishFeedbackEmitsToFeedbackTopic()
        {
            var (session, mock) = await Open();
            try
            {
                var server = MakeServer(session);
                var goalId = Repeat(0xAA, 16);
                // The umbrella hands over feedback with its own encapsulation header.
                server.PublishFeedback(goalId, new byte[] { 0x00, 0x01, 0x00, 0x00, 0x77 });

                var writes = mock.WritesByTopic[server.FeedbackTopic];
                Assert.Single(writes);
                // Exactly one header on the wire: [header | uuid[16] | bare feedback].
                Assert.Equal(Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, goalId, new byte[] { 0x77 }), writes[0]);
                var (parsedId, parsedFB) = ActionFrameDecoder.DecodeFeedbackMessage(writes[0]);
                Assert.Equal(goalId, parsedId);
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x77 }, parsedFB);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ServerPublishStatusArrayEmitsToStatusTopic()
        {
            var (session, mock) = await Open();
            try
            {
                var server = MakeServer(session);
                server.PublishStatus(new[] { new ActionStatusEntry(Repeat(0xBB, 16), 1, 2, 4) });
                var writes = mock.WritesByTopic[server.StatusTopic];
                Assert.Single(writes);
                var parsed = ActionFrameDecoder.DecodeStatusArray(writes[0]);
                Assert.Single(parsed);
                Assert.Equal(4, parsed[0].Status);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientSendGoalAcceptedYieldsFeedback()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var goalId = Repeat(0xAA, 16);
                var goalCDR = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x33, 0x44 };

                Reply(mock, "send_goalRequest", () => ActionFrameDecoder.EncodeSendGoalResponse(true, 99, 0));

                var ack = await client.SendGoalAsync(goalId, goalCDR, TimeSpan.FromSeconds(2));
                Assert.True(ack.Accepted);
                Assert.Equal(99, ack.StampSec);

                // [header | guid (8) | seq (8) | uuid[16] | bare goal], no inner encapsulation header.
                var requestWrites = mock.WritesByTopic[client.Names.SendGoalRequestTopic];
                Assert.Single(requestWrites);
                var requestWire = requestWrites[0];
                Assert.Equal(4 + 16 + 16 + 2, requestWire.Length);
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00 }, requestWire.Take(4).ToArray());
                Assert.Equal(goalId, requestWire.Skip(20).Take(16).ToArray());
                Assert.Equal(new byte[] { 0x33, 0x44 }, requestWire.Skip(requestWire.Length - 2).ToArray());

                // Drive a feedback sample for that goal, shaped as a real rmw peer emits it.
                mock.Deliver(client.FeedbackTopic, Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, goalId, new byte[] { 0x77 }), 0);

                var (has, frame) = await ack.Feedback.ReadAsync();
                Assert.True(has);
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x77 }, frame);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientSendGoalRejectedSurfacesAcceptedFalse()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                Reply(mock, "send_goalRequest", () => ActionFrameDecoder.EncodeSendGoalResponse(false, 0, 0));
                var ack = await client.SendGoalAsync(Repeat(0xAA, 16), Array.Empty<byte>(), TimeSpan.FromSeconds(2));
                Assert.False(ack.Accepted);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientGetResultBlocksUntilReply()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                Reply(mock, "get_resultRequest", () =>
                    ActionFrameDecoder.EncodeGetResultResponse(4, new byte[] { 0x00, 0x01, 0x00, 0x00, 0x04, 0xAA, 0xBB }));
                var ack = await client.GetResultAsync(Repeat(0xAA, 16), TimeSpan.FromSeconds(2));
                Assert.Equal(4, ack.Status);
                // resultCDR is the whole response: [header | status | result].
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x04, 0xAA, 0xBB }, ack.ResultCDR);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>A "no timeout" stand-in must not trap and must wait for a delayed reply.</summary>
        [Fact]
        public async Task ClientGetResultWithHugeTimeoutDoesNotTrapAndWaitsForDelayedReply()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var replyTopic = client.Names.GetResultReplyTopic;
                mock.ServiceReplyHandler = (topic, prefixed) =>
                {
                    if (!topic.EndsWith("get_resultRequest", StringComparison.Ordinal)) return null;
                    var rid = SampleIdentityPrefix.Decode(prefixed).RequestId;
                    _ = Task.Run(async () =>
                    {
                        await Task.Delay(200);
                        var response = ActionFrameDecoder.EncodeGetResultResponse(4,
                            new byte[] { 0x00, 0x01, 0x00, 0x00, 0x04, 0xAA, 0xBB });
                        mock.Deliver(replyTopic, SampleIdentityPrefix.Encode(rid, response), 0);
                    });
                    return null; // the delayed task delivers it
                };

                var ack = await client.GetResultAsync(Repeat(0xAA, 16), TimeSpan.MaxValue);
                Assert.Equal(4, ack.Status);
                Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x04, 0xAA, 0xBB }, ack.ResultCDR);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>A terminal status must not overtake feedback that arrived before it.</summary>
        [Fact]
        public async Task ClientFeedbackBeforeTerminalStatusIsDeliveredInOrder()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var goalId = Repeat(0xAA, 16);
                var ack = await SendAcceptedGoal(client, mock, goalId);

                const int count = 200;
                for (int i = 0; i < count; i++)
                    mock.Deliver(client.FeedbackTopic, Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, goalId, new[] { (byte)i }), 0);
                mock.Deliver(client.StatusTopic,
                    ActionFrameDecoder.EncodeStatusArray(new[] { new ActionStatusEntry(goalId, 0, 0, 4) }), 0);

                var received = (await Collect(ack.Feedback)).Select(fb => fb.Last()).ToList();
                Assert.Equal(Enumerable.Range(0, count).Select(i => (byte)i).ToList(), received);
                var statuses = (await Collect(ack.Status)).Select(u => u.Status).ToList();
                Assert.Equal(new sbyte[] { 4 }, statuses);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>Ending the goal on the get_result reply must not overtake feedback received before it.</summary>
        [Fact]
        public async Task ClientGetResultKeepsFeedbackReceivedBeforeTheReply()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var goalId = Repeat(0xAA, 16);
                var ack = await SendAcceptedGoal(client, mock, goalId);

                const int count = 200;
                for (int i = 0; i < count; i++)
                    mock.Deliver(client.FeedbackTopic, Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, goalId, new[] { (byte)i }), 0);
                Reply(mock, "get_resultRequest", () =>
                    ActionFrameDecoder.EncodeGetResultResponse(4, new byte[] { 0x00, 0x01, 0x00, 0x00, 0x04 }));
                var result = await client.GetResultAsync(goalId, TimeSpan.FromSeconds(2));
                Assert.Equal(4, result.Status);

                var received = (await Collect(ack.Feedback)).Select(fb => fb.Last()).ToList();
                Assert.Equal(Enumerable.Range(0, count).Select(i => (byte)i).ToList(), received);
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>After close a drain returns at once and late samples are dropped.</summary>
        [Fact]
        public async Task ClientDrainAfterCloseDoesNotHangAndLateSamplesAreDropped()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var goalId = Repeat(0xAA, 16);
                var ack = await SendAcceptedGoal(client, mock, goalId);

                client.Close();
                client.DrainInbound();
                client.HandleFeedbackSample(Concat(new byte[] { 0x00, 0x01, 0x00, 0x00 }, goalId, new byte[] { 0x01 }));
                client.DrainInbound();

                Assert.Empty(await Collect(ack.Feedback));
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientStatusFiltersByGoalId()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var myGoal = Repeat(0xAA, 16);
                var otherGoal = Repeat(0xBB, 16);
                Reply(mock, "send_goalRequest", () => ActionFrameDecoder.EncodeSendGoalResponse(true, 0, 0));
                var ack = await client.SendGoalAsync(myGoal, Array.Empty<byte>(), TimeSpan.FromSeconds(2));
                Assert.True(ack.Accepted);

                mock.Deliver(client.StatusTopic, ActionFrameDecoder.EncodeStatusArray(new[]
                {
                    new ActionStatusEntry(otherGoal, 0, 0, 2),
                    new ActionStatusEntry(myGoal, 0, 0, 1),
                    new ActionStatusEntry(myGoal, 0, 0, 4),
                }), 0);

                var seen = (await Collect(ack.Status)).Select(u => u.Status).ToList();
                // Other-goal status filtered out; mine arrive in order; terminal closes the stream.
                Assert.Equal(new sbyte[] { 1, 4 }, seen);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientWaitForActionServerThrowsWhenNoMatch()
        {
            var (session, _) = await Open();
            try
            {
                var client = MakeClient(session);
                var e = await Assert.ThrowsAsync<TransportException>(() =>
                    client.WaitForActionServerAsync(TimeSpan.FromMilliseconds(300)));
                Assert.Equal(TransportErrorKind.ActionServerUnavailable, e.Kind);
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientWaitForActionServerSucceedsWhenAllWritersMatch()
        {
            var (session, mock) = await Open();
            try
            {
                var cli = MakeClient(session);
                mock.MarkPublicationsMatched(cli.Names.SendGoalRequestTopic);
                mock.MarkPublicationsMatched(cli.Names.CancelGoalRequestTopic);
                mock.MarkPublicationsMatched(cli.Names.GetResultRequestTopic);
                mock.MarkSubscriptionsMatched(cli.Names.SendGoalReplyTopic);
                mock.MarkSubscriptionsMatched(cli.Names.CancelGoalReplyTopic);
                mock.MarkSubscriptionsMatched(cli.Names.GetResultReplyTopic);
                await cli.WaitForActionServerAsync(TimeSpan.FromSeconds(2));
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>The wait must hold until every reply reader has matched too.</summary>
        [Fact]
        public async Task ClientWaitForActionServerWaitsForReplyReaders()
        {
            var (session, mock) = await Open();
            try
            {
                var cli = MakeClient(session);
                mock.MarkPublicationsMatched(cli.Names.SendGoalRequestTopic);
                mock.MarkPublicationsMatched(cli.Names.CancelGoalRequestTopic);
                mock.MarkPublicationsMatched(cli.Names.GetResultRequestTopic);
                mock.MarkSubscriptionsMatched(cli.Names.SendGoalReplyTopic);
                mock.MarkSubscriptionsMatched(cli.Names.CancelGoalReplyTopic);

                var e = await Assert.ThrowsAsync<TransportException>(() =>
                    cli.WaitForActionServerAsync(TimeSpan.FromMilliseconds(300)));
                Assert.Equal(TransportErrorKind.ActionServerUnavailable, e.Kind);

                mock.MarkSubscriptionsMatched(cli.Names.GetResultReplyTopic);
                await cli.WaitForActionServerAsync(TimeSpan.FromSeconds(2));
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>Each service pair carries its own <c>clientid</c> on its request writer and reply reader.</summary>
        [Fact]
        public async Task ClientServicePairsCarryClientIds()
        {
            var (session, mock) = await Open();
            try
            {
                var names = MakeClient(session).Names;
                string? ClientId(string? userData) =>
                    userData != null && userData.StartsWith("clientid=", StringComparison.Ordinal)
                        ? userData.Split(';')[0] : null;
                var ids = new List<string>();
                foreach (var (request, reply) in new[]
                {
                    (names.SendGoalRequestTopic, names.SendGoalReplyTopic),
                    (names.CancelGoalRequestTopic, names.CancelGoalReplyTopic),
                    (names.GetResultRequestTopic, names.GetResultReplyTopic),
                })
                {
                    var w = mock.Writers.First(x => x.Topic == request);
                    var r = mock.Readers.First(x => x.Topic == reply);
                    var wid = ClientId(w.UserData);
                    Assert.NotNull(wid);
                    Assert.Equal(wid, ClientId(r.UserData));
                    ids.Add(wid!);
                }
                Assert.Equal(3, ids.Distinct().Count());
                // Feedback / status readers are not service endpoints.
                Assert.Null(ClientId(mock.Readers.First(x => x.Topic == names.FeedbackTopic).UserData));
                Assert.Null(ClientId(mock.Readers.First(x => x.Topic == names.StatusTopic).UserData));
            }
            finally
            {
                session.Close();
            }
        }

        [Fact]
        public async Task ClientCancelGoalRoundTrip()
        {
            var (session, mock) = await Open();
            try
            {
                var client = MakeClient(session);
                var goalId = Repeat(0xAA, 16);

                // Server replies returnCode=0 with one canceling goal entry:
                // [header (4) | code (1) | pad (3) | count (u32) | { uuid[16] | sec | nsec }]
                Reply(mock, "cancel_goalRequest", () => Concat(
                    new byte[] { 0x00, 0x01, 0x00, 0x00, 0, 0, 0, 0 },
                    BitConverter.GetBytes(1u), goalId, BitConverter.GetBytes(7), BitConverter.GetBytes(11u)));

                var ack = await client.CancelGoalAsync(goalId, null, null, TimeSpan.FromSeconds(2));
                Assert.Equal(0, ack.ReturnCode);
                Assert.Single(ack.GoalsCanceling);
                Assert.Equal(goalId, ack.GoalsCanceling[0].Uuid);
                Assert.Equal(7, ack.GoalsCanceling[0].StampSec);
                Assert.Equal(11u, ack.GoalsCanceling[0].StampNanosec);

                // The request that went out carried the goal id: [header (4) | uuid[16] | sec | nsec].
                var writes = mock.WritesByTopic[client.Names.CancelGoalRequestTopic];
                Assert.Single(writes);
                var (_, reqCDR) = SampleIdentityPrefix.Decode(writes[0]);
                Assert.Equal(4 + 16 + 4 + 4, reqCDR.Length);
                Assert.Equal(goalId, reqCDR.Skip(4).Take(16).ToArray());
            }
            finally
            {
                session.Close();
            }
        }

        /// <summary>Sends one goal that the mock server accepts.</summary>
        private static async Task<SendGoalAck> SendAcceptedGoal(DDSTransportActionClientImpl client, MockDDSClient mock,
            byte[] goalId)
        {
            Reply(mock, "send_goalRequest", () => ActionFrameDecoder.EncodeSendGoalResponse(true, 0, 0));
            var ack = await client.SendGoalAsync(goalId, Array.Empty<byte>(), TimeSpan.FromSeconds(2));
            Assert.True(ack.Accepted);
            return ack;
        }
    }
}
