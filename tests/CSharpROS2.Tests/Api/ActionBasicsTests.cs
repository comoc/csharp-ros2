// Port of swift-ros2 Tests/SwiftROS2Tests/ActionTypesTests.swift, ActionGoalHandleTests.swift and
// ActionClientTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using ExampleInterfaces.Action;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;

namespace CSharpROS2.Tests.Api
{
    public class ActionTypesTests
    {
        [Fact]
        public void GoalStatusRawValues()
        {
            Assert.Equal(0, (sbyte)ActionGoalStatus.Unknown);
            Assert.Equal(1, (sbyte)ActionGoalStatus.Accepted);
            Assert.Equal(2, (sbyte)ActionGoalStatus.Executing);
            Assert.Equal(3, (sbyte)ActionGoalStatus.Canceling);
            Assert.Equal(4, (sbyte)ActionGoalStatus.Succeeded);
            Assert.Equal(5, (sbyte)ActionGoalStatus.Canceled);
            Assert.Equal(6, (sbyte)ActionGoalStatus.Aborted);
        }

        [Fact]
        public void GoalStatusTerminalFlag()
        {
            Assert.True(ActionGoalStatus.Succeeded.IsTerminal());
            Assert.True(ActionGoalStatus.Canceled.IsTerminal());
            Assert.True(ActionGoalStatus.Aborted.IsTerminal());
            Assert.False(ActionGoalStatus.Unknown.IsTerminal());
            Assert.False(ActionGoalStatus.Accepted.IsTerminal());
            Assert.False(ActionGoalStatus.Executing.IsTerminal());
            Assert.False(ActionGoalStatus.Canceling.IsTerminal());
        }

        [Fact]
        public void GoalResponseAndCancelResponseAreDecidable()
        {
            Assert.NotEqual(GoalResponse.Accept, GoalResponse.Reject);
            Assert.NotEqual(CancelResponse.Accept, CancelResponse.Reject);
        }

        [Fact]
        public void ActionResultCarriesPayload()
        {
            var r1 = ActionResult<int>.Succeeded(42);
            var r2 = ActionResult<int>.Aborted("nope");
            var r3 = ActionResult<int>.Canceled();
            Assert.Equal(ActionGoalStatus.Succeeded, r1.Status);
            Assert.Equal(42, r1.Result);
            Assert.Equal(ActionGoalStatus.Aborted, r2.Status);
            Assert.Equal("nope", r2.AbortReason);
            Assert.Equal(ActionGoalStatus.Canceled, r3.Status);
        }

        [Fact]
        public void ActionWrappedResultConvertsToActionResult()
        {
            var succeeded = ActionWrappedResult<int>.Succeeded(42);
            Assert.Equal(ActionGoalStatus.Succeeded, succeeded.Status);
            Assert.Equal(42, succeeded.Result);
            Assert.Equal(ActionResult<int>.Succeeded(42), succeeded.ActionResult);

            var aborted = ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 7);
            Assert.Equal(7, aborted.Result);
            Assert.Equal(ActionGoalStatus.Aborted, aborted.ActionResult.Status);
            Assert.Null(aborted.ActionResult.AbortReason);

            var canceled = ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Canceled, null);
            Assert.Null(canceled.Result);
            Assert.Equal(ActionGoalStatus.Canceled, canceled.ActionResult.Status);
        }

        [Fact]
        public void ActionWrappedResultEquality()
        {
            Assert.Equal(ActionWrappedResult<int?>.Succeeded(1), ActionWrappedResult<int?>.Succeeded(1));
            Assert.NotEqual(ActionWrappedResult<int?>.Succeeded(1), ActionWrappedResult<int?>.Succeeded(2));
            Assert.Equal(ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 1),
                ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 1));
            Assert.NotEqual(ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 1),
                ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Canceled, 1));
            Assert.NotEqual(ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 1),
                ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, null));
            Assert.NotEqual(ActionWrappedResult<int?>.Succeeded(1),
                ActionWrappedResult<int?>.Unsuccessful(ActionGoalStatus.Aborted, 1));
        }

        [Fact]
        public void ActionErrorPayloads()
        {
            Assert.False(string.IsNullOrEmpty(ActionException.ActionServerUnavailable().Message));
            Assert.False(string.IsNullOrEmpty(ActionException.GoalRejected().Message));
            Assert.False(string.IsNullOrEmpty(ActionException.CancelRejected(new CancelRejection(3)).Message));
            Assert.False(string.IsNullOrEmpty(ActionException.AcceptanceTimedOut().Message));
            Assert.False(string.IsNullOrEmpty(ActionException.WrongSide().Message));
            Assert.False(string.IsNullOrEmpty(ActionException.RequestEncodingFailed("x").Message));
        }

        [Fact]
        public void CancelRejectionMapsEveryReturnCode()
        {
            Assert.Equal(CancelRejectionKind.Rejected, new CancelRejection(1).Kind);
            Assert.Equal(CancelRejectionKind.UnknownGoal, new CancelRejection(2).Kind);
            Assert.Equal(CancelRejectionKind.GoalTerminated, new CancelRejection(3).Kind);
            Assert.Equal(CancelRejectionKind.Unknown, new CancelRejection(7).Kind);
            Assert.Equal(7, new CancelRejection(7).ReturnCode);
            Assert.Equal(CancelRejectionKind.Unknown, new CancelRejection(-128).Kind);
            Assert.Equal(-128, new CancelRejection(-128).ReturnCode);
            Assert.NotEqual(new CancelRejection(7), new CancelRejection(8));
        }

        [Fact]
        public void CancelRejectedDescriptionNamesTheReason()
        {
            var reasons = new[] { new CancelRejection(1), new CancelRejection(2), new CancelRejection(3), new CancelRejection(9) };
            var descriptions = reasons.Select(r => ActionException.CancelRejected(r).Message).ToList();
            Assert.Equal(reasons.Length, descriptions.Distinct().Count());
            Assert.Contains("9", descriptions.Last());
        }
    }

    public class ActionGoalHandleTests
    {
        private static ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> MakeHandle(
            ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.Side side, ActionException providerError)
        {
            var fb = new AsyncQueue<Fibonacci_Feedback>();
            var st = new AsyncQueue<ActionGoalStatus>();
            return new ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
                side, Guid.NewGuid(), new Time(), fb, st, Ros2Distro.Jazzy, (_, __) => throw providerError);
        }

        [Fact]
        public async Task ClientHandlePublishFeedbackThrowsWrongSide()
        {
            var handle = MakeHandle(ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.Side.Client,
                ActionException.ClientClosed());
            var e = await Assert.ThrowsAsync<ActionException>(() =>
                handle.PublishFeedbackAsync(new Fibonacci_Feedback()).WithTimeout());
            Assert.Equal(ActionErrorKind.WrongSide, e.Kind);
        }

        [Fact]
        public async Task ServerHandleResultThrowsWrongSide()
        {
            var handle = MakeHandle(ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.Side.Server,
                ActionException.ServerClosed());
            var e = await Assert.ThrowsAsync<ActionException>(() => handle.ResultAsync(null).WithTimeout());
            Assert.Equal(ActionErrorKind.WrongSide, e.Kind);
        }

        [Fact]
        public async Task ServerHandleWrappedResultThrowsWrongSide()
        {
            var handle = MakeHandle(ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.Side.Server,
                ActionException.ServerClosed());
            var e = await Assert.ThrowsAsync<ActionException>(() => handle.WrappedResultAsync(null).WithTimeout());
            Assert.Equal(ActionErrorKind.WrongSide, e.Kind);
        }

        [Fact]
        public void ServerHandleIsCancelRequestedReturnsLatest()
        {
            var handle = MakeHandle(ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>.Side.Server,
                ActionException.ServerClosed());
            Assert.False(handle.IsCancelRequested);
            handle.SetCancelRequested(true);
            Assert.True(handle.IsCancelRequested);
        }
    }

    public class ActionClientTests
    {
        private static async Task<(Ros2Context, Ros2ActionClient<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>)>
            MakeClient(Func<MockActionClient> factory)
        {
            var mock = new MockTransportSession { ActionClientFactory = (_, __, ___, ____) => factory() };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var cli = await node.CreateActionClientAsync(Fibonacci.Descriptor, "/fibonacci");
            return (ctx, cli);
        }

        [Fact]
        public async Task SendGoalAcceptedReturnsHandle()
        {
            var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting());
            var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
            Assert.Equal(1, handle.AcceptedAt.Sec);
            Assert.Equal(2u, handle.AcceptedAt.Nanosec);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task SendGoalRejectedThrows()
        {
            var (ctx, cli) = await MakeClient(MockActionClient.MakeRejecting);
            var e = await Assert.ThrowsAsync<ActionException>(() =>
                cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout());
            Assert.Equal(ActionErrorKind.GoalRejected, e.Kind);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task FeedbackDecodesToTypedSequence()
        {
            var fb1 = EncodeFeedback(1, 1, 2);
            var fb2 = EncodeFeedback(1, 1, 2, 3);
            var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting(feedbackCDRs: new[] { fb1, fb2 }));
            var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
            var seen = await handle.Feedback.Take(2);
            Assert.Equal(2, seen.Count);
            Assert.Equal(new[] { 1, 1, 2 }, seen[0].Sequence);
            Assert.Equal(new[] { 1, 1, 2, 3 }, seen[1].Sequence);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task ResultSucceededDecodesPayload()
        {
            var resultCDR = EncodeResult(0, 1, 1, 2, 3);
            var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting(getResultStatus: 4, getResultCDR: resultCDR));
            var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
            var r = await handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            Assert.Equal(ActionGoalStatus.Succeeded, r.Status);
            Assert.Equal(new[] { 0, 1, 1, 2, 3 }, r.Result.Sequence);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task CancelGoalsBeforeStampReturnsEmptyForCleanRun()
        {
            var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting());
            var canceled = await cli.CancelGoalsAsync(new Time { Sec = 9, Nanosec = 0 }).WithTimeout();
            Assert.Empty(canceled);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task HandleCancelReturnsWhenTheServerAccepts()
        {
            var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting(cancelReturnCode: 0));
            var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
            await handle.CancelAsync().WithTimeout();
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task HandleCancelCarriesTheReasonOfEveryErrorCode()
        {
            var expected = new (sbyte Code, CancelRejection Reason)[]
            {
                (1, new CancelRejection(1)),
                (2, new CancelRejection(2)),
                (3, new CancelRejection(3)),
                (4, new CancelRejection(4)),
                (-1, new CancelRejection(-1)),
            };
            foreach (var (code, reason) in expected)
            {
                var (ctx, cli) = await MakeClient(() => MockActionClient.MakeAccepting(cancelReturnCode: code));
                var handle = await cli.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
                var e = await Assert.ThrowsAsync<ActionException>(() => handle.CancelAsync().WithTimeout());
                Assert.Equal(ActionErrorKind.CancelRejected, e.Kind);
                Assert.Equal(reason, e.CancelRejection);
                await ctx.ShutdownAsync().WithTimeout();
            }
        }

        internal static byte[] EncodeFeedback(params int[] seq)
        {
            var encoder = new CdrEncoder(isLegacySchema: false);
            encoder.WriteEncapsulationHeader();
            new Fibonacci_Feedback { Sequence = seq }.Encode(encoder);
            return encoder.ToArray();
        }

        /// <summary>The whole GetResult response: [header | status | result].</summary>
        internal static byte[] EncodeResult(params int[] seq)
        {
            var encoder = new CdrEncoder(isLegacySchema: false);
            encoder.WriteEncapsulationHeader();
            encoder.WriteInt8(4);
            new Fibonacci_Result { Sequence = seq }.Encode(encoder);
            return encoder.ToArray();
        }
    }
}
