// Port of swift-ros2 Tests/SwiftROS2Tests/ActionServerTests.swift, ActionStatusOrderTests.swift,
// ActionServerGoalExpiryTests.swift, NodeActionTests.swift and ActionCancelGoalTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using ExampleInterfaces.Action;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;

namespace CSharpROS2.Tests.Api
{
    internal sealed class AcceptingHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
    {
        private readonly object _lock = new object();
        private Fibonacci_Goal? _lastGoal;

        public Fibonacci_Goal? LastGoal { get { lock (_lock) return _lastGoal; } }

        public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal)
        {
            lock (_lock) _lastGoal = goal;
            return Task.FromResult(GoalResponse.Accept);
        }

        public override Task<CancelResponse> HandleCancelAsync(
            ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle) =>
            Task.FromResult(CancelResponse.Accept);

        public override Task<Fibonacci_Result> ExecuteAsync(
            ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct) =>
            Task.FromResult(new Fibonacci_Result { Sequence = new[] { 0, 1, 1, 2, 3 } });
    }

    internal sealed class RejectingHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
    {
        public int ExecuteCalls;

        public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal) => Task.FromResult(GoalResponse.Reject);

        public override Task<CancelResponse> HandleCancelAsync(
            ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle) =>
            Task.FromResult(CancelResponse.Reject);

        public override Task<Fibonacci_Result> ExecuteAsync(
            ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct)
        {
            Interlocked.Increment(ref ExecuteCalls);
            throw ActionException.GoalRejected();
        }
    }

    internal static class ActionServerTestSupport
    {
        public static byte[] GoalCDR(int order)
        {
            var encoder = new CdrEncoder(isLegacySchema: false);
            encoder.WriteEncapsulationHeader();
            new Fibonacci_Goal { Order = order }.Encode(encoder);
            return encoder.ToArray();
        }

        public static byte[] Id(byte n) => Enumerable.Repeat(n, 16).ToArray();

        /// <summary>A context with one Fibonacci action server whose transport handlers are captured.</summary>
        public static async Task<(Ros2Context Ctx, TransportActionServerHandlers Handlers, MockActionServer Server)> MakeServer(
            IActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handler,
            MockActionServer? server = null)
        {
            server ??= new MockActionServer();
            TransportActionServerHandlers? captured = null;
            var mock = new MockTransportSession();
            var s = server;
            mock.ActionServerFactory = (_, __, ___, ____, handlers) =>
            {
                captured = handlers;
                return s;
            };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            await node.CreateActionServerAsync(Fibonacci.Descriptor, "/fibonacci", handler);
            Assert.NotNull(captured);
            return (ctx, captured!, server);
        }
    }

    public class ActionServerTests
    {
        [Fact]
        public async Task AcceptPathRunsExecuteAndCachesResult()
        {
            var handler = new AcceptingHandler();
            var (ctx, handlers, _) = await ActionServerTestSupport.MakeServer(handler);
            var goalId = ActionServerTestSupport.Id(0xAA);
            var (accepted, _, _) = await handlers.OnSendGoal(goalId, ActionServerTestSupport.GoalCDR(5)).WithTimeout();
            Assert.True(accepted);
            Assert.Equal(5, handler.LastGoal?.Order);

            GetResultAck? ack = null;
            for (int i = 0; i < 40; i++)
            {
                try
                {
                    var r = await handlers.OnGetResult(goalId).WithTimeout();
                    if (r.Status == (sbyte)ActionGoalStatus.Succeeded)
                    {
                        ack = r;
                        break;
                    }
                }
                catch
                {
                    // retry
                }
                await Task.Delay(50);
            }
            Assert.Equal((sbyte)ActionGoalStatus.Succeeded, ack?.Status);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task RejectPathReturnsAcceptedFalse()
        {
            var handler = new RejectingHandler();
            var (ctx, handlers, _) = await ActionServerTestSupport.MakeServer(handler);
            var (accepted, _, _) = await handlers.OnSendGoal(ActionServerTestSupport.Id(0xBB),
                ActionServerTestSupport.GoalCDR(5)).WithTimeout();
            Assert.False(accepted);
            Assert.Equal(0, handler.ExecuteCalls);
            await ctx.ShutdownAsync().WithTimeout();
        }
    }

    public class ActionStatusOrderTests
    {
        private sealed class SucceedingHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
        {
            public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal) => Task.FromResult(GoalResponse.Accept);

            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle) =>
                Task.FromResult(CancelResponse.Accept);

            public override Task<Fibonacci_Result> ExecuteAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct) =>
                Task.FromResult(new Fibonacci_Result { Sequence = new[] { 0, 1 } });
        }

        /// <summary>
        /// Delays the send of every snapshot that still shows a goal ACCEPTED while the goal runs to SUCCEEDED
        /// on another thread. The last snapshot must show every goal SUCCEEDED.
        /// </summary>
        [Fact]
        public async Task ADelayedEarlierSnapshotIsNotSentAfterALaterOne()
        {
            var server = new MockActionServer();
            sbyte accepted = (sbyte)ActionGoalStatus.Accepted;
            server.BeforeRecordingStatus = entries =>
            {
                if (entries.Any(e => e.Status == accepted)) Thread.Sleep(50);
            };
            var (ctx, handlers, _) = await ActionServerTestSupport.MakeServer(new SucceedingHandler(), server);

            const int goalCount = 20;
            for (int n = 1; n <= goalCount; n++)
            {
                var (ok, _, _) = await handlers.OnSendGoal(ActionServerTestSupport.Id((byte)n),
                    ActionServerTestSupport.GoalCDR(1)).WithTimeout();
                Assert.True(ok);
            }

            sbyte succeeded = (sbyte)ActionGoalStatus.Succeeded;
            bool AllSucceeded()
            {
                var last = server.PublishedStatuses.LastOrDefault();
                return last != null && last.Count == goalCount && last.All(e => e.Status == succeeded);
            }
            await Eventually(AllSucceeded, TimeSpan.FromSeconds(10));
            // Let any snapshot still being sent finish, then check the last one again.
            await Task.Delay(300);
            Assert.True(AllSucceeded(), "the last status snapshot does not show every goal succeeded");
            await ctx.ShutdownAsync().WithTimeout();
        }
    }

    public class ActionServerGoalExpiryTests
    {
        private static (Ros2ActionServer<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>, TransportActionServerHandlers,
            MockActionServer) MakeServer(TimeSpan resultTimeout)
        {
            var transport = new MockActionServer();
            var server = new Ros2ActionServer<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
                transport, new AcceptingHandler(), Ros2Distro.Jazzy, resultTimeout);
            var handlers = Ros2ActionServer<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.MakeHandlers(
                Ros2Distro.Jazzy, () => server);
            return (server, handlers, transport);
        }

        private static async Task SendGoal(byte[] id, TransportActionServerHandlers handlers)
        {
            var (accepted, _, _) = await handlers.OnSendGoal(id, ActionServerTestSupport.GoalCDR(1)).WithTimeout();
            Assert.True(accepted);
        }

        private static async Task WaitForSuccess(byte[] id, TransportActionServerHandlers handlers)
        {
            var ack = await handlers.OnGetResult(id).WithTimeout();
            Assert.Equal((sbyte)ActionGoalStatus.Succeeded, ack.Status);
        }

        private static Task<bool> WaitForStatus(MockActionServer transport, Func<List<ActionStatusEntry>, bool> predicate) =>
            Eventually(() =>
            {
                var last = transport.PublishedStatuses.LastOrDefault();
                return last != null && predicate(last);
            }, TimeSpan.FromSeconds(1));

        [Fact]
        public async Task FinishedGoalIsRemovedAfterResultTimeout()
        {
            var (server, handlers, transport) = MakeServer(TimeSpan.FromMilliseconds(100));
            try
            {
                var first = ActionServerTestSupport.Id(0x01);
                var second = ActionServerTestSupport.Id(0x02);
                await SendGoal(first, handlers);
                await WaitForSuccess(first, handlers);
                await Task.Delay(300);

                // The next status change sweeps the expired goal.
                await SendGoal(second, handlers);
                await WaitForSuccess(second, handlers);

                var ack = await handlers.OnGetResult(first).WithTimeout();
                Assert.Equal((sbyte)ActionGoalStatus.Unknown, ack.Status);
                var firstGone = await WaitForStatus(transport, entries =>
                    !entries.Any(e => e.Uuid.SequenceEqual(first)) && entries.Any(e => e.Uuid.SequenceEqual(second)));
                Assert.True(firstGone, "the expired goal is still in the status array");
            }
            finally
            {
                server.Cancel();
            }
        }

        [Fact]
        public async Task FinishedGoalIsKeptWithinResultTimeout()
        {
            var (server, handlers, transport) = MakeServer(TimeSpan.FromSeconds(60));
            try
            {
                var first = ActionServerTestSupport.Id(0x03);
                var second = ActionServerTestSupport.Id(0x04);
                await SendGoal(first, handlers);
                await WaitForSuccess(first, handlers);
                await SendGoal(second, handlers);
                await WaitForSuccess(second, handlers);
                await WaitForSuccess(first, handlers);
                sbyte succeeded = (sbyte)ActionGoalStatus.Succeeded;
                var bothListed = await WaitForStatus(transport, entries =>
                    entries.Any(e => e.Uuid.SequenceEqual(first) && e.Status == succeeded)
                    && entries.Any(e => e.Uuid.SequenceEqual(second) && e.Status == succeeded));
                Assert.True(bothListed);
            }
            finally
            {
                server.Cancel();
            }
        }
    }

    public class NodeActionTests
    {
        [Fact]
        public async Task NodeDestroyClosesActionEntities()
        {
            var mock = new MockTransportSession
            {
                ActionClientFactory = (_, __, ___, ____) => MockActionClient.MakeAccepting(),
                ActionServerFactory = (_, __, ___, ____, _____) => new MockActionServer(),
            };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var server = await node.CreateActionServerAsync(Fibonacci.Descriptor, "/fibonacci", new AcceptingHandler());
            var client = await node.CreateActionClientAsync(Fibonacci.Descriptor, "/fibonacci");
            Assert.True(server.IsActive);
            Assert.True(client.IsActive);
            await node.DestroyAsync().WithTimeout();
            Assert.False(server.IsActive);
            Assert.False(client.IsActive);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task CreateActionClientEmitsConfiguredEntity()
        {
            var mock = new MockTransportSession { ActionClientFactory = (_, __, ___, ____) => MockActionClient.MakeAccepting() };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var cli = await node.CreateActionClientAsync(Fibonacci.Descriptor, "/fibonacci");
            Assert.True(cli.IsActive);
            await ctx.ShutdownAsync().WithTimeout();
        }
    }

    /// <summary>
    /// CancelGoal semantics of Ros2ActionServer, mirroring rcl_action's <c>rcl_action_process_cancel_request</c>:
    /// only goals that are still cancelable (ACCEPTED or EXECUTING) are canceled; terminal goals are skipped.
    /// </summary>
    public class ActionCancelGoalTests
    {
        private const sbyte ErrorNone = 0;
        private const sbyte ErrorRejected = 1;
        private const sbyte ErrorUnknownGoalId = 2;
        private const sbyte ErrorGoalTerminated = 3;

        private static byte[] GoalId(byte n) => ActionServerTestSupport.Id(n);

        private static readonly IEqualityComparer<byte[]> Bytes = new BytesComparer();

        private sealed class BytesComparer : IEqualityComparer<byte[]>
        {
            public bool Equals(byte[]? x, byte[]? y) => x != null && y != null && x.SequenceEqual(y);
            public int GetHashCode(byte[] obj) => obj.Length == 0 ? 0 : obj[0];
        }

        private static void AssertSetEqual(IEnumerable<byte[]> expected, IEnumerable<byte[]> actual) =>
            Assert.True(new HashSet<byte[]>(expected, Bytes).SetEquals(actual),
                $"expected {{{string.Join(",", expected.Select(b => b[0]))}}} got {{{string.Join(",", actual.Select(b => b[0]))}}}");

        [Fact]
        public async Task CancelActiveGoalMovesItToCanceling()
        {
            var rig = await Rig.Make();
            var id = GoalId(1);
            await rig.Send(id, Behavior.RunUntilCanceled);

            var response = Decode(await rig.Cancel(id));
            Assert.Equal(ErrorNone, response.ReturnCode);
            Assert.Equal(new[] { id }, response.Canceling);
            Assert.Equal(new[] { id }, rig.Handler.CancelCalls());
            await rig.WaitForStatus(id, ActionGoalStatus.Canceled);
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelTerminalGoalIsGoalTerminated()
        {
            var rig = await Rig.Make();
            foreach (var (n, behavior, status) in new[]
                     {
                         ((byte)1, Behavior.Succeed, ActionGoalStatus.Succeeded),
                         ((byte)2, Behavior.Fail, ActionGoalStatus.Aborted),
                     })
            {
                var gid = GoalId(n);
                await rig.Send(gid, behavior);
                await rig.WaitForStatus(gid, status);
                var r = Decode(await rig.Cancel(gid));
                Assert.Equal(ErrorGoalTerminated, r.ReturnCode);
                Assert.Empty(r.Canceling);
            }

            // A canceled goal is terminal too.
            var id = GoalId(3);
            await rig.Send(id, Behavior.RunUntilCanceled);
            await rig.Cancel(id);
            await rig.WaitForStatus(id, ActionGoalStatus.Canceled);
            var response = Decode(await rig.Cancel(id));
            Assert.Equal(ErrorGoalTerminated, response.ReturnCode);
            Assert.Empty(response.Canceling);

            // HandleCancel ran once, for the goal that was still running.
            Assert.Equal(new[] { id }, rig.Handler.CancelCalls());
            // A terminal goal keeps its terminal status.
            Assert.Equal(ActionGoalStatus.Succeeded, rig.Status(GoalId(1)));
            Assert.Equal(ActionGoalStatus.Aborted, rig.Status(GoalId(2)));
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelUnknownGoalIsUnknownGoalId()
        {
            var rig = await Rig.Make();
            await rig.Send(GoalId(1), Behavior.RunUntilCanceled);
            var response = Decode(await rig.Cancel(GoalId(9)));
            Assert.Equal(ErrorUnknownGoalId, response.ReturnCode);
            Assert.Empty(response.Canceling);
            Assert.Empty(rig.Handler.CancelCalls());
            await rig.Shutdown();
        }

        [Fact]
        public async Task RejectedCancelLeavesTheGoalRunning()
        {
            var rig = await Rig.Make(CancelResponse.Reject);
            var id = GoalId(1);
            await rig.Send(id, Behavior.RunUntilCanceled);
            var response = Decode(await rig.Cancel(id));
            Assert.Equal(ErrorRejected, response.ReturnCode);
            Assert.Empty(response.Canceling);
            Assert.NotEqual(ActionGoalStatus.Canceling, rig.Status(id));
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelAllSkipsTerminalGoals()
        {
            var rig = await Rig.Make();
            var done = GoalId(1);
            var failed = GoalId(2);
            var running = new[] { GoalId(3), GoalId(4) };
            await rig.Send(done, Behavior.Succeed);
            await rig.Send(failed, Behavior.Fail);
            foreach (var id in running) await rig.Send(id, Behavior.RunUntilCanceled);
            await rig.WaitForStatus(done, ActionGoalStatus.Succeeded);
            await rig.WaitForStatus(failed, ActionGoalStatus.Aborted);

            var response = Decode(await rig.Cancel(null));
            Assert.Equal(ErrorNone, response.ReturnCode);
            AssertSetEqual(running, response.Canceling);
            AssertSetEqual(running, rig.Handler.CancelCalls());
            foreach (var id in running) await rig.WaitForStatus(id, ActionGoalStatus.Canceled);
            Assert.Equal(ActionGoalStatus.Succeeded, rig.Status(done));
            Assert.Equal(ActionGoalStatus.Aborted, rig.Status(failed));
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelAllWithOnlyTerminalGoalsIsNoneAndEmpty()
        {
            var rig = await Rig.Make();
            var done = GoalId(1);
            await rig.Send(done, Behavior.Succeed);
            await rig.WaitForStatus(done, ActionGoalStatus.Succeeded);

            var response = Decode(await rig.Cancel(null));
            Assert.Equal(ErrorNone, response.ReturnCode);
            Assert.Empty(response.Canceling);
            Assert.Empty(rig.Handler.CancelCalls());
            Assert.Equal(ActionGoalStatus.Succeeded, rig.Status(done));

            // Same with no goals at all.
            var empty = await Rig.Make();
            var emptyResponse = Decode(await empty.Cancel(null));
            Assert.Equal(ErrorNone, emptyResponse.ReturnCode);
            Assert.Empty(emptyResponse.Canceling);
            await rig.Shutdown();
            await empty.Shutdown();
        }

        [Fact]
        public async Task CancelAllSkipsGoalsAlreadyCanceling()
        {
            var rig = await Rig.Make();
            var id = GoalId(1);
            await rig.Send(id, Behavior.IgnoreCancelUntilReleased);

            var first = Decode(await rig.Cancel(null));
            Assert.Equal(new[] { id }, first.Canceling);
            Assert.Equal(ActionGoalStatus.Canceling, rig.Status(id));

            var second = Decode(await rig.Cancel(null));
            Assert.Equal(ErrorNone, second.ReturnCode);
            Assert.Empty(second.Canceling);
            Assert.Equal(new[] { id }, rig.Handler.CancelCalls());
            rig.Handler.Release();
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelByStampPicksOnlyActiveGoalsAcceptedAtOrBefore()
        {
            var rig = await Rig.Make();
            var doneEarly = GoalId(1);
            var early = GoalId(2);
            var boundary = GoalId(3);
            var late = GoalId(4);
            await rig.Send(doneEarly, Behavior.Succeed);
            await rig.WaitForStatus(doneEarly, ActionGoalStatus.Succeeded);
            await Task.Delay(20);
            await rig.Send(early, Behavior.RunUntilCanceled);
            await Task.Delay(20);
            var stamp = await rig.Send(boundary, Behavior.RunUntilCanceled);
            await Task.Delay(20);
            await rig.Send(late, Behavior.RunUntilCanceled);

            var response = Decode(await rig.Cancel(null, stamp));
            Assert.Equal(ErrorNone, response.ReturnCode);
            AssertSetEqual(new[] { early, boundary }, response.Canceling);
            AssertSetEqual(new[] { early, boundary }, rig.Handler.CancelCalls());
            Assert.Equal(ActionGoalStatus.Succeeded, rig.Status(doneEarly));
            await rig.WaitForStatus(early, ActionGoalStatus.Canceled);
            await rig.WaitForStatus(boundary, ActionGoalStatus.Canceled);
            Assert.NotEqual(ActionGoalStatus.Canceling, rig.Status(late));

            // Only terminal goals are left at or before an early stamp.
            var none = Decode(await rig.Cancel(null, stamp));
            Assert.Equal(ErrorNone, none.ReturnCode);
            Assert.Empty(none.Canceling);
            await rig.Shutdown();
        }

        [Fact]
        public async Task CancelByIdAndStampAlsoSkipsTerminalGoals()
        {
            var rig = await Rig.Make();
            var done = GoalId(1);
            var running = GoalId(2);
            await rig.Send(done, Behavior.Succeed);
            await rig.WaitForStatus(done, ActionGoalStatus.Succeeded);
            var stamp = await rig.Send(running, Behavior.RunUntilCanceled);

            // Id of a terminal goal plus a stamp: the sweep still only finds the running goal.
            var response = Decode(await rig.Cancel(done, stamp));
            Assert.Equal(ErrorNone, response.ReturnCode);
            Assert.Equal(new[] { running }, response.Canceling);
            Assert.Equal(ActionGoalStatus.Succeeded, rig.Status(done));
            await rig.Shutdown();
        }

        // MARK: - Rig

        internal enum Behavior
        {
            Succeed,
            Fail,
            RunUntilCanceled,
            /// <summary>Keeps running after a cancel request until Release().</summary>
            IgnoreCancelUntilReleased,
        }

        private sealed class Failure : Exception { }

        internal sealed class Handler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
        {
            private readonly object _lock = new object();
            private readonly Dictionary<byte, Behavior> _behaviors = new Dictionary<byte, Behavior>();
            private readonly List<byte[]> _calls = new List<byte[]>();
            private bool _released;
            private readonly CancelResponse _cancelResponse;

            public Handler(CancelResponse cancelResponse) => _cancelResponse = cancelResponse;

            public void SetBehavior(Behavior b, byte key)
            {
                lock (_lock) _behaviors[key] = b;
            }

            private Behavior BehaviorFor(byte key)
            {
                lock (_lock) return _behaviors.TryGetValue(key, out var b) ? b : Behavior.Succeed;
            }

            public List<byte[]> CancelCalls()
            {
                lock (_lock) return _calls.ToList();
            }

            public void Release()
            {
                lock (_lock) _released = true;
            }

            private bool IsReleased
            {
                get { lock (_lock) return _released; }
            }

            public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal) => Task.FromResult(GoalResponse.Accept);

            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle)
            {
                lock (_lock) _calls.Add(ActionGoalIds.ToBytes(handle.GoalId));
                return Task.FromResult(_cancelResponse);
            }

            public override async Task<Fibonacci_Result> ExecuteAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct)
            {
                switch (BehaviorFor(ActionGoalIds.ToBytes(handle.GoalId)[0]))
                {
                    case Behavior.Succeed:
                        return new Fibonacci_Result { Sequence = new[] { 0, 1 } };
                    case Behavior.Fail:
                        throw new Failure();
                    case Behavior.RunUntilCanceled:
                        while (true)
                        {
                            if (handle.IsCancelRequested) throw new OperationCanceledException();
                            await Task.Delay(5);
                        }
                    default:
                        // Ignores the token so the cancellation that follows a cancel request does not end the goal.
                        while (!IsReleased) await Task.Delay(5);
                        return new Fibonacci_Result { Sequence = new[] { 0, 1 } };
                }
            }
        }

        private sealed class Rig
        {
            public Ros2Context Ctx = null!;
            public TransportActionServerHandlers Handlers = null!;
            public MockActionServer Server = null!;
            public Handler Handler = null!;

            public static async Task<Rig> Make(CancelResponse cancelResponse = CancelResponse.Accept)
            {
                var handler = new Handler(cancelResponse);
                var (ctx, handlers, server) = await ActionServerTestSupport.MakeServer(handler);
                return new Rig { Ctx = ctx, Handlers = handlers, Server = server, Handler = handler };
            }

            public async Task Shutdown()
            {
                Handler.Release();
                await Ctx.ShutdownAsync().WithTimeout();
            }

            /// <summary>Sends a goal; the handler keys its behavior by the first byte of the goal id.</summary>
            public async Task<(int Sec, uint Nanosec)> Send(byte[] id, Behavior behavior)
            {
                Handler.SetBehavior(behavior, id[0]);
                var (accepted, sec, nanosec) = await Handlers.OnSendGoal(id, ActionServerTestSupport.GoalCDR(1)).WithTimeout();
                Assert.True(accepted);
                return (sec, nanosec);
            }

            /// <summary>Sends a CancelGoal request; a null id is the zero id.</summary>
            public Task<byte[]> Cancel(byte[]? id, (int Sec, uint Nanosec)? stamp = null)
            {
                var request = new List<byte> { 0x00, 0x01, 0x00, 0x00 };
                request.AddRange(id ?? new byte[16]);
                request.AddRange(BitConverter.GetBytes(stamp?.Sec ?? 0));
                request.AddRange(BitConverter.GetBytes(stamp?.Nanosec ?? 0u));
                return Handlers.OnCancelGoal(request.ToArray()).WithTimeout();
            }

            /// <summary>The latest published status of a goal.</summary>
            public ActionGoalStatus? Status(byte[] id)
            {
                var entry = Server.PublishedStatuses.LastOrDefault()?.FirstOrDefault(e => e.Uuid.SequenceEqual(id));
                return entry == null ? null : ActionGoalStatusExtensions.FromRawValue(entry.Status);
            }

            public async Task WaitForStatus(byte[] id, ActionGoalStatus expected)
            {
                var ok = await Eventually(() => Status(id) == expected);
                Assert.True(ok, $"goal {id[0]} never reached {expected}; last {Status(id)}");
            }
        }

        private sealed class Decoded
        {
            public sbyte ReturnCode;
            public List<byte[]> Canceling = new List<byte[]>();
        }

        /// <summary>Decodes a CancelGoal response: header, return code, then the goals_canceling sequence.</summary>
        private static Decoded Decode(byte[] bytes)
        {
            Assert.True(bytes.Length >= 12);
            var count = (int)BitConverter.ToUInt32(bytes, 8);
            Assert.Equal(12 + 24 * count, bytes.Length);
            var d = new Decoded { ReturnCode = unchecked((sbyte)bytes[4]) };
            for (int i = 0; i < count; i++)
            {
                var o = 12 + 24 * i;
                d.Canceling.Add(bytes.Skip(o).Take(16).ToArray());
            }
            return d;
        }
    }
}
