// Port of swift-ros2 Tests/SwiftROS2Tests/ActionDefaultResultTests.swift and ActionWrappedResultTests.swift.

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
using CSharpROS2.Transport.Internal;
using ExampleInterfaces.Action;
using Tf2Msgs.Action;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;

namespace CSharpROS2.Tests.Api
{
    internal static class Hex
    {
        public static byte[] Bytes(string hex)
        {
            var o = new byte[hex.Length / 2];
            for (int i = 0; i < o.Length; i++) o[i] = Convert.ToByte(hex.Substring(i * 2, 2), 16);
            return o;
        }
    }

    /// <summary>
    /// GetResult responses for goals that end without a result. The goldens were captured with
    /// <c>rclpy.serialization.serialize_message</c> on ROS 2 Jazzy from
    /// <c>&lt;Action&gt;.Impl.GetResultService.Response()</c> with only <c>status</c> set.
    /// </summary>
    public class ActionDefaultResultTests
    {
        private static readonly byte[] GoalId = Enumerable.Range(1, 16).Select(i => (byte)i).ToArray();

        private static byte[] FibonacciDefaultResponse(sbyte status)
        {
            var frame = Hex.Bytes("000100000000000000000000");
            frame[4] = unchecked((byte)status);
            return frame;
        }

        private static byte[] LookupTransformDefaultResponse(sbyte status)
        {
            var frame = Hex.Bytes(
                "0001000000000000000000000000000001000000000000000100000000000000000000000000000000000000"
                + "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
                + "0000f03f000000000100000000");
            frame[4] = unchecked((byte)status);
            return frame;
        }

        /// <summary>Offset of <c>rotation.w</c> (float64 1.0) in the LookupTransform golden.</summary>
        private const int LookupTransformRotationW = 84;

        // MARK: - Zero-valued results

        [Fact]
        public void ZeroValuedFibonacciResultIsTheDefault() =>
            Assert.Equal(new Fibonacci_Result(), ZeroValuedResult.Make<Fibonacci_Result>());

        [Fact]
        public void ZeroValuedLookupTransformResultDiffersOnlyInIDLDefaults()
        {
            var expected = new LookupTransform_Result();
            Assert.Equal(1.0, expected.Transform.Transform.Rotation.W); // geometry_msgs/Quaternion IDL default
            expected.Transform.Transform.Rotation.W = 0;
            Assert.Equal(expected, ZeroValuedResult.Make<LookupTransform_Result>());
        }

        [Fact]
        public void ZeroValuedResultGrowsPastTheFirstBuffer()
        {
            var result = ZeroValuedResult.Make<LargeFixedResult>();
            Assert.Equal(LargeFixedResult.Count, result.Values.Length);
            Assert.All(result.Values, v => Assert.Equal(0.0, v));
        }

        // MARK: - Server: canceled / aborted / unknown

        [Fact]
        public async Task CanceledFibonacciGoalSendsTheDefaultResult()
        {
            var ack = await Serve(Fibonacci.Descriptor, new ThrowingFibonacciHandler(new OperationCanceledException()),
                new Fibonacci_Goal());
            Assert.Equal((sbyte)ActionGoalStatus.Canceled, ack.Status);
            Assert.Equal(FibonacciDefaultResponse(5), Frame(ack));
        }

        [Fact]
        public async Task AbortedFibonacciGoalSendsTheDefaultResult()
        {
            var ack = await Serve(Fibonacci.Descriptor, new ThrowingFibonacciHandler(new Failure()), new Fibonacci_Goal());
            Assert.Equal((sbyte)ActionGoalStatus.Aborted, ack.Status);
            Assert.Equal(FibonacciDefaultResponse(6), Frame(ack));
        }

        [Fact]
        public async Task CancelRequestSendsTheDefaultResult()
        {
            var (ctx, handlers) = await MakeServer(Fibonacci.Descriptor, new WaitForCancelHandler());
            var (accepted, _, _) = await handlers.OnSendGoal(GoalId, Encode(new Fibonacci_Goal { Order = 5 })).WithTimeout();
            Assert.True(accepted);

            // CancelGoal request: header, the goal UUID, a zero stamp.
            var cancelRequest = new List<byte> { 0x00, 0x01, 0x00, 0x00 };
            cancelRequest.AddRange(GoalId);
            cancelRequest.AddRange(new byte[8]);
            var cancelResponse = await handlers.OnCancelGoal(cancelRequest.ToArray()).WithTimeout();
            Assert.Equal(0, cancelResponse[4]); // ERROR_NONE

            var ack = await handlers.OnGetResult(GoalId).WithTimeout();
            Assert.Equal((sbyte)ActionGoalStatus.Canceled, ack.Status);
            Assert.Equal(FibonacciDefaultResponse(5), Frame(ack));
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task DefaultResultOverrideSendsIDLDefaults()
        {
            foreach (var (error, status) in new (Exception, sbyte)[] { (new OperationCanceledException(), 5), (new Failure(), 6) })
            {
                var ack = await Serve(LookupTransform.Descriptor,
                    new ThrowingLookupTransformHandler(error, idlDefaults: true), new LookupTransform_Goal());
                Assert.Equal(status, ack.Status);
                Assert.Equal(LookupTransformDefaultResponse(status), Frame(ack));
            }
        }

        [Fact]
        public async Task ZeroValuedLookupTransformResultMatchesTheGoldenExceptRotationW()
        {
            var ack = await Serve(LookupTransform.Descriptor,
                new ThrowingLookupTransformHandler(new OperationCanceledException()), new LookupTransform_Goal());
            var golden = LookupTransformDefaultResponse(5);
            for (int i = LookupTransformRotationW; i < LookupTransformRotationW + 8; i++) golden[i] = 0;
            Assert.Equal(golden, Frame(ack));
        }

        [Fact]
        public async Task UnknownGoalSendsStatusUnknownWithTheDefaultResult()
        {
            var (ctx, handlers) = await MakeServer(LookupTransform.Descriptor,
                new ThrowingLookupTransformHandler(new Failure(), idlDefaults: true));
            var ack = await handlers.OnGetResult(GoalId).WithTimeout();
            Assert.Equal((sbyte)ActionGoalStatus.Unknown, ack.Status);
            Assert.Equal(LookupTransformDefaultResponse(0), Frame(ack));
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task ThrowingDefaultResultFallsBackToTheMinimalFrame()
        {
            var ack = await Serve(LookupTransform.Descriptor,
                new ThrowingLookupTransformHandler(new Failure(), defaultResultFails: true), new LookupTransform_Goal());
            Assert.Equal((sbyte)ActionGoalStatus.Aborted, ack.Status);
            Assert.Empty(ack.ResultCDR);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00 }, Frame(ack));
        }

        // MARK: - Client

        [Fact]
        public async Task ClientReadsTheRclpyCanceledAndAbortedResponses()
        {
            var canceled = await ClientResult(LookupTransformDefaultResponse(5));
            Assert.Equal(ActionGoalStatus.Canceled, canceled.Status);
            var aborted = await ClientResult(LookupTransformDefaultResponse(6));
            Assert.Equal(ActionGoalStatus.Aborted, aborted.Status);
        }

        [Fact]
        public async Task ClientReadsTheMinimalFrameOfAnOlderServer()
        {
            // swift-ros2 servers before the default result sent the status alone.
            var canceled = await ClientResult(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00 });
            Assert.Equal(ActionGoalStatus.Canceled, canceled.Status);
            var aborted = await ClientResult(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00 });
            Assert.Equal(ActionGoalStatus.Aborted, aborted.Status);
        }

        // MARK: - Helpers

        private static async Task<(Ros2Context, TransportActionServerHandlers)> MakeServer<G, R, F>(
            IRos2ActionType<G, R, F> action, IActionServerHandler<G, R, F> handler)
            where G : ICdrSerializable, new() where R : ICdrSerializable, new() where F : ICdrSerializable, new()
        {
            TransportActionServerHandlers? captured = null;
            var mock = new MockTransportSession
            {
                ActionServerFactory = (_, __, ___, ____, handlers) =>
                {
                    captured = handlers;
                    return new MockActionServer();
                },
            };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            await node.CreateActionServerAsync(action, "/action", handler);
            Assert.NotNull(captured);
            return (ctx, captured!);
        }

        /// <summary>Sends one goal (a default goal) and returns its GetResult answer.</summary>
        private static async Task<GetResultAck> Serve<G, R, F>(IRos2ActionType<G, R, F> action,
            IActionServerHandler<G, R, F> handler, G goal)
            where G : ICdrSerializable, new() where R : ICdrSerializable, new() where F : ICdrSerializable, new()
        {
            var (ctx, handlers) = await MakeServer(action, handler);
            var (accepted, _, _) = await handlers.OnSendGoal(GoalId, Encode(goal)).WithTimeout();
            Assert.True(accepted);
            var ack = await handlers.OnGetResult(GoalId).WithTimeout();
            await ctx.ShutdownAsync().WithTimeout();
            return ack;
        }

        /// <summary>The wire frame every transport sends for <paramref name="ack"/>.</summary>
        private static byte[] Frame(GetResultAck ack) => ActionFrameDecoder.EncodeGetResultResponse(ack.Status, ack.ResultCDR);

        private static async Task<ActionResult<LookupTransform_Result>> ClientResult(byte[] wire)
        {
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(wire);
            var mock = new MockTransportSession
            {
                ActionClientFactory = (_, __, ___, ____) =>
                    MockActionClient.MakeAccepting(getResultStatus: status, getResultCDR: resultCDR),
            };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var client = await node.CreateActionClientAsync(LookupTransform.Descriptor, "/action");
            var handle = await client.SendGoalAsync(new LookupTransform_Goal()).WithTimeout();
            var result = await handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            await ctx.ShutdownAsync().WithTimeout();
            return result;
        }

        private static byte[] Encode(ICdrSerializable value)
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        // MARK: - Fixtures

        private sealed class Failure : Exception { }

        /// <summary>A result whose zero value needs more than the first 256-byte buffer.</summary>
        public sealed class LargeFixedResult : ICdrSerializable
        {
            public const int Count = 1000;
            public double[] Values = Array.Empty<double>();

            public void Encode(CdrEncoder encoder)
            {
                foreach (var v in Values) encoder.WriteFloat64(v);
            }

            public void Decode(CdrDecoder decoder)
            {
                Values = Enumerable.Range(0, Count).Select(_ => decoder.ReadFloat64()).ToArray();
            }
        }

        private sealed class ThrowingFibonacciHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
        {
            private readonly Exception _error;
            public ThrowingFibonacciHandler(Exception error) => _error = error;
            public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal) => Task.FromResult(GoalResponse.Accept);
            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle) => Task.FromResult(CancelResponse.Accept);
            public override Task<Fibonacci_Result> ExecuteAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct) =>
                Task.FromException<Fibonacci_Result>(_error);
        }

        private sealed class WaitForCancelHandler : ActionServerHandler<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
        {
            public override Task<GoalResponse> HandleGoalAsync(Fibonacci_Goal goal) => Task.FromResult(GoalResponse.Accept);
            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle) => Task.FromResult(CancelResponse.Accept);
            public override async Task<Fibonacci_Result> ExecuteAsync(
                ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> handle, CancellationToken ct)
            {
                while (true)
                {
                    if (handle.IsCancelRequested) throw new OperationCanceledException();
                    await Task.Delay(10);
                }
            }
        }

        private sealed class ThrowingLookupTransformHandler
            : ActionServerHandler<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback>
        {
            private readonly Exception _error;
            private readonly bool _idlDefaults;
            private readonly bool _defaultResultFails;

            public ThrowingLookupTransformHandler(Exception error, bool idlDefaults = false, bool defaultResultFails = false)
            {
                _error = error;
                _idlDefaults = idlDefaults;
                _defaultResultFails = defaultResultFails;
            }

            public override Task<GoalResponse> HandleGoalAsync(LookupTransform_Goal goal) => Task.FromResult(GoalResponse.Accept);
            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback> handle) =>
                Task.FromResult(CancelResponse.Accept);
            public override Task<LookupTransform_Result> ExecuteAsync(
                ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback> handle,
                CancellationToken ct) => Task.FromException<LookupTransform_Result>(_error);

            public override Task<LookupTransform_Result> DefaultResultAsync()
            {
                if (_defaultResultFails) return Task.FromException<LookupTransform_Result>(new Failure());
                if (_idlDefaults) return Task.FromResult(new LookupTransform_Result());
                return Task.FromResult(ZeroValuedResult.Make<LookupTransform_Result>());
            }
        }
    }

    /// <summary>
    /// <c>ActionGoalHandle.WrappedResultAsync</c> reads the result of every terminal status;
    /// <c>ResultAsync</c> keeps returning canceled / aborted(reason: null) without it.
    /// </summary>
    public class ActionWrappedResultTests : IAsyncLifetime
    {
        private readonly List<Ros2Context> _contexts = new List<Ros2Context>();

        public Task InitializeAsync() => Task.CompletedTask;

        public async Task DisposeAsync()
        {
            foreach (var c in _contexts) await c.ShutdownAsync().WithTimeout();
        }

        /// <summary>
        /// The rclpy Jazzy LookupTransform GetResult golden (see ActionFrameGoldenTests) with its status byte
        /// set to <paramref name="status"/>.
        /// </summary>
        private static byte[] LookupTransformResponse(sbyte status)
        {
            var frame = Hex.Bytes(
                "00010000040000000a0000001400000006000000776f726c640000000a000000626173655f6c696e6b000000"
                + "000000000000f83f00000000000002c000000000000009409a9999999999b93f9a9999999999c93f"
                + "333333333333d33fcdccccccccccec3f01000000050000007761726e00");
            frame[4] = unchecked((byte)status);
            return frame;
        }

        private static LookupTransform_Result LookupTransformResult()
        {
            var result = new LookupTransform_Result();
            result.Transform.Header.Stamp.Sec = 10;
            result.Transform.Header.Stamp.Nanosec = 20;
            result.Transform.Header.FrameId = "world";
            result.Transform.ChildFrameId = "base_link";
            result.Transform.Transform.Translation.X = 1.5;
            result.Transform.Transform.Translation.Y = -2.25;
            result.Transform.Transform.Translation.Z = 3.125;
            result.Transform.Transform.Rotation.X = 0.1;
            result.Transform.Transform.Rotation.Y = 0.2;
            result.Transform.Transform.Rotation.Z = 0.3;
            result.Transform.Transform.Rotation.W = 0.9;
            result.Error.Error = 1;
            result.Error.ErrorString = "warn";
            return result;
        }

        /// <summary>The status-only reply of a swift-ros2 server before 3.0: header, status, padding.</summary>
        private static byte[] StatusOnlyResponse(sbyte status) =>
            new byte[] { 0x00, 0x01, 0x00, 0x00, unchecked((byte)status), 0x00, 0x00, 0x00 };

        // MARK: - Aborted and canceled goals carry their result

        [Fact]
        public async Task AbortedWrappedResultCarriesTheDecodedResult()
        {
            var wrapped = await WrappedResult(LookupTransformResponse(6));
            Assert.Equal(ActionGoalStatus.Aborted, wrapped.Status);
            Assert.Equal(LookupTransformResult(), wrapped.Result);
            Assert.Equal(1, wrapped.Result!.Error.Error);
            Assert.Equal("warn", wrapped.Result.Error.ErrorString);
            Assert.Equal(ActionGoalStatus.Aborted, wrapped.ActionResult.Status);
            Assert.Null(wrapped.ActionResult.AbortReason);
        }

        [Fact]
        public async Task CanceledWrappedResultCarriesTheDecodedResult()
        {
            var wrapped = await WrappedResult(LookupTransformResponse(5));
            Assert.Equal(ActionGoalStatus.Canceled, wrapped.Status);
            Assert.Equal(LookupTransformResult(), wrapped.Result);
            Assert.Equal(ActionGoalStatus.Canceled, wrapped.ActionResult.Status);
        }

        [Fact]
        public async Task SucceededWrappedResultCarriesTheDecodedResult()
        {
            var wrapped = await WrappedResult(LookupTransformResponse(4));
            Assert.Equal(ActionGoalStatus.Succeeded, wrapped.Status);
            Assert.Equal(LookupTransformResult(), wrapped.Result);
            Assert.Equal(ActionGoalStatus.Succeeded, wrapped.ActionResult.Status);
            Assert.Equal(LookupTransformResult(), wrapped.ActionResult.Result);
        }

        [Fact]
        public async Task WrappedResultOfAFibonacciGoalAbortedWithAPartialSequence()
        {
            var handle = await FibonacciHandle(6, FibonacciResponse(6, 0, 1, 1));
            var wrapped = await handle.WrappedResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            Assert.Equal(ActionWrappedResult<Fibonacci_Result>.Unsuccessful(ActionGoalStatus.Aborted,
                new Fibonacci_Result { Sequence = new[] { 0, 1, 1 } }), wrapped);
        }

        // MARK: - A canceled or aborted reply without a decodable result

        [Fact]
        public async Task StatusOnlyReplyGivesTheStatusWithoutAResult()
        {
            foreach (sbyte status in new sbyte[] { 5, 6 })
            {
                var wrapped = await WrappedResult(StatusOnlyResponse(status));
                Assert.Equal(status, (sbyte)wrapped.Status);
                Assert.Null(wrapped.Result);
            }
        }

        [Fact]
        public async Task EmptyReplyGivesTheStatusWithoutAResult()
        {
            foreach (sbyte status in new sbyte[] { 5, 6 })
            {
                var handle = await LookupTransformHandle(status, Array.Empty<byte>());
                var wrapped = await handle.WrappedResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
                Assert.Equal(status, (sbyte)wrapped.Status);
                Assert.Null(wrapped.Result);
                // ResultAsync is unaffected by the missing result.
                var result = await handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
                Assert.Equal(status == 5 ? ActionGoalStatus.Canceled : ActionGoalStatus.Aborted, result.Status);
                Assert.Null(result.AbortReason);
            }
        }

        [Fact]
        public async Task TruncatedResultGivesTheStatusWithoutAResult()
        {
            var truncated = LookupTransformResponse(6).Take(40).ToArray();
            var wrapped = await WrappedResult(truncated);
            Assert.Equal(ActionGoalStatus.Aborted, wrapped.Status);
            Assert.Null(wrapped.Result);
        }

        // MARK: - Errors match ResultAsync

        [Fact]
        public async Task SucceededReplyWithAnUndecodableResultThrows()
        {
            var handle = await LookupTransformHandle(4, StatusOnlyResponse(4));
            var e1 = await Assert.ThrowsAsync<ActionException>(() => handle.WrappedResultAsync(TimeSpan.FromSeconds(2)).WithTimeout());
            Assert.Equal(ActionErrorKind.ResponseDecodingFailed, e1.Kind);
            var e2 = await Assert.ThrowsAsync<ActionException>(() => handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout());
            Assert.Equal(ActionErrorKind.ResponseDecodingFailed, e2.Kind);
        }

        [Fact]
        public async Task NonTerminalStatusThrows()
        {
            foreach (sbyte status in new sbyte[] { 0, 1, 2, 3, 7 })
            {
                var handle = await LookupTransformHandle(status, StatusOnlyResponse(status));
                var e1 = await Assert.ThrowsAsync<ActionException>(() => handle.WrappedResultAsync(TimeSpan.FromSeconds(2)).WithTimeout());
                Assert.Equal(ActionErrorKind.Mapping, e1.Kind);
                var e2 = await Assert.ThrowsAsync<ActionException>(() => handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout());
                Assert.Equal(ActionErrorKind.Mapping, e2.Kind);
            }
        }

        [Fact]
        public async Task TimeoutThrowsResultTimedOut()
        {
            var handle = await LookupTransformHandle(6, Array.Empty<byte>(),
                TransportException.RequestTimeout(TimeSpan.FromSeconds(1)));
            var e1 = await Assert.ThrowsAsync<ActionException>(() => handle.WrappedResultAsync(TimeSpan.FromSeconds(1)).WithTimeout());
            Assert.Equal(ActionErrorKind.ResultTimedOut, e1.Kind);
            var e2 = await Assert.ThrowsAsync<ActionException>(() => handle.ResultAsync(TimeSpan.FromSeconds(1)).WithTimeout());
            Assert.Equal(ActionErrorKind.ResultTimedOut, e2.Kind);
        }

        [Fact]
        public async Task TransportFailureThrowsMapping()
        {
            var handle = await LookupTransformHandle(6, Array.Empty<byte>(), TransportException.NotConnected());
            var e = await Assert.ThrowsAsync<ActionException>(() => handle.WrappedResultAsync(TimeSpan.FromSeconds(1)).WithTimeout());
            Assert.Equal(ActionErrorKind.Mapping, e.Kind);
        }

        // MARK: - ResultAsync is unchanged

        [Fact]
        public async Task ResultIgnoresTheResultOfCanceledAndAbortedGoals()
        {
            var canceled = await LookupTransformHandleFromWire(5, LookupTransformResponse(5));
            Assert.Equal(ActionGoalStatus.Canceled, (await canceled.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout()).Status);
            var aborted = await LookupTransformHandleFromWire(6, LookupTransformResponse(6));
            var abortedResult = await aborted.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            Assert.Equal(ActionGoalStatus.Aborted, abortedResult.Status);
            Assert.Null(abortedResult.AbortReason);
            var succeeded = await LookupTransformHandleFromWire(4, LookupTransformResponse(4));
            var succeededResult = await succeeded.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            Assert.Equal(ActionGoalStatus.Succeeded, succeededResult.Status);
            Assert.Equal(LookupTransformResult(), succeededResult.Result);
        }

        // MARK: - Helpers

        private async Task<ActionWrappedResult<LookupTransform_Result>> WrappedResult(byte[] wire)
        {
            var (status, _) = ActionFrameDecoder.DecodeGetResultResponse(wire);
            var handle = await LookupTransformHandleFromWire(status, wire);
            return await handle.WrappedResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
        }

        private Task<ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback>>
            LookupTransformHandleFromWire(sbyte status, byte[] wire)
        {
            var (_, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(wire);
            return LookupTransformHandle(status, resultCDR);
        }

        /// <summary>A client handle whose GetResult answers <paramref name="status"/> and the whole response, or throws.</summary>
        private async Task<ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback>>
            LookupTransformHandle(sbyte status, byte[] resultCDR, Exception? getResultError = null)
        {
            var mock = new MockTransportSession
            {
                ActionClientFactory = (_, __, ___, ____) =>
                    MockActionClient.MakeAccepting(getResultStatus: status, getResultCDR: resultCDR, getResultError: getResultError),
            };
            var ctx = await MakeContext(mock);
            _contexts.Add(ctx);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var client = await node.CreateActionClientAsync(LookupTransform.Descriptor, "/lookup_transform");
            return await client.SendGoalAsync(new LookupTransform_Goal()).WithTimeout();
        }

        private async Task<ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>> FibonacciHandle(
            sbyte status, byte[] resultCDR)
        {
            var mock = new MockTransportSession
            {
                ActionClientFactory = (_, __, ___, ____) =>
                    MockActionClient.MakeAccepting(getResultStatus: status, getResultCDR: resultCDR),
            };
            var ctx = await MakeContext(mock);
            _contexts.Add(ctx);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var client = await node.CreateActionClientAsync(Fibonacci.Descriptor, "/fibonacci");
            return await client.SendGoalAsync(new Fibonacci_Goal { Order = 5 }).WithTimeout();
        }

        /// <summary>A Fibonacci GetResult response: [header | status | result].</summary>
        private static byte[] FibonacciResponse(sbyte status, params int[] sequence)
        {
            var encoder = new CdrEncoder(Ros2Distro.Jazzy);
            encoder.WriteEncapsulationHeader();
            encoder.WriteInt8(status);
            new Fibonacci_Result { Sequence = sequence }.Encode(encoder);
            return encoder.ToArray();
        }
    }
}
