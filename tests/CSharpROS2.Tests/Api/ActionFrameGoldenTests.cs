// Port of swift-ros2 Tests/SwiftROS2Tests/ActionFrameGoldenTests.swift
// Golden bytes for every action wrapper frame, as real ROS 2 serializes them (rclpy, ROS 2 Jazzy).
// XCDR v1 aligns every field from the end of the encapsulation header, so a payload nested after the
// goal UUID or the result status keeps the frame's alignment origin, not its own.

using System;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Cdr;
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
    public class ActionFrameGoldenTests
    {
        private static readonly byte[] GoalId = Enumerable.Range(1, 16).Select(i => (byte)i).ToArray();

        // MARK: - Goldens (rclpy, ROS 2 Jazzy)

        /// <summary>Bytes 42..44 are uninitialized padding.</summary>
        private static readonly byte[] LookupTransformSendGoalRequest = Hex.Bytes(
            "000100000102030405060708090a0b0c0d0e0f10040000006d6170000a000000626173655f6c696e6b006e64"
            + "010000000200000003000000040000000500000006000000050000006f646f6d0001");
        private static readonly byte[] LookupTransformSendGoalResponse = Hex.Bytes("000100000100000000f1536515cd5b07");
        private static readonly byte[] GetResultRequest = Hex.Bytes("000100000102030405060708090a0b0c0d0e0f10");
        private static readonly byte[] LookupTransformGetResultResponse = Hex.Bytes(
            "00010000040000000a0000001400000006000000776f726c640000000a000000626173655f6c696e6b000000"
            + "000000000000f83f00000000000002c000000000000009409a9999999999b93f9a9999999999c93f"
            + "333333333333d33fcdccccccccccec3f01000000050000007761726e00");
        private static readonly byte[] LookupTransformCanceledResponse = Hex.Bytes(
            "0001000005000000000000000000000001000000000000000100000000000000660000000000000000000000"
            + "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
            + "0000f03f000000000100000000");
        private static readonly byte[] LookupTransformFeedback = Hex.Bytes("000100000102030405060708090a0b0c0d0e0f1000000000");
        private static readonly byte[] FibonacciSendGoalRequest = Hex.Bytes("000100000102030405060708090a0b0c0d0e0f100a000000");
        private static readonly byte[] FibonacciGetResultResponse = Hex.Bytes(
            "0001000004000000050000000000000001000000010000000200000003000000");
        private static readonly byte[] FibonacciFeedback = Hex.Bytes(
            "000100000102030405060708090a0b0c0d0e0f1003000000000000000100000001000000");
        /// <summary>Bytes 49..52 and 77..80 are uninitialized padding.</summary>
        private static readonly byte[] StatusArray = Hex.Bytes(
            "0001000003000000000102030405060708090a0b0c0d0e0f64000000c800000002101112131415161718191a"
            + "1b1c1d1e1f1a173c65000000c900000003202122232425262728292a2b2c2d2e2f00000066000000ca000000"
            + "04");
        /// <summary>Bytes 5..8 are uninitialized padding.</summary>
        private static readonly byte[] CancelGoalResponse = Hex.Bytes(
            "00010000007f000002000000000102030405060708090a0b0c0d0e0f64000000c8000000101112131415161718"
            + "191a1b1c1d1e1f65000000c9000000");

        // MARK: - Expected values

        private static LookupTransform_Goal LookupTransformGoal()
        {
            var goal = new LookupTransform_Goal { TargetFrame = "map", SourceFrame = "base_link", FixedFrame = "odom", Advanced = true };
            goal.SourceTime.Sec = 1;
            goal.SourceTime.Nanosec = 2;
            goal.Timeout.Sec = 3;
            goal.Timeout.Nanosec = 4;
            goal.TargetTime.Sec = 5;
            goal.TargetTime.Nanosec = 6;
            return goal;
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

        private static byte[] Range(int from, int count) => Enumerable.Range(from, count).Select(i => (byte)i).ToArray();

        private static readonly ActionStatusEntry[] StatusEntries =
        {
            new ActionStatusEntry(Range(0x00, 16), 100, 200, 2),
            new ActionStatusEntry(Range(0x10, 16), 101, 201, 3),
            new ActionStatusEntry(Range(0x20, 16), 102, 202, 4),
        };

        // MARK: - SendGoal

        [Fact]
        public void LookupTransformSendGoalRequestMatchesGolden()
        {
            var frame = ActionFrameDecoder.EncodeSendGoalRequest(GoalId, Encode(LookupTransformGoal()));
            var golden = (byte[])LookupTransformSendGoalRequest.Clone();
            golden[42] = 0;
            golden[43] = 0;
            Assert.Equal(golden, frame);

            var (goalId, decodedCDR) = ActionFrameDecoder.DecodeSendGoalRequest(LookupTransformSendGoalRequest);
            Assert.Equal(GoalId, goalId);
            Assert.Equal(LookupTransformGoal(), CSharpROS2.Messages.Cdr.Deserialize<LookupTransform_Goal>(decodedCDR));
        }

        [Fact]
        public void FibonacciSendGoalRequestMatchesGolden()
        {
            var frame = ActionFrameDecoder.EncodeSendGoalRequest(GoalId, Encode(new Fibonacci_Goal { Order = 10 }));
            Assert.Equal(FibonacciSendGoalRequest, frame);
            var (goalId, decodedCDR) = ActionFrameDecoder.DecodeSendGoalRequest(FibonacciSendGoalRequest);
            Assert.Equal(GoalId, goalId);
            Assert.Equal(10, CSharpROS2.Messages.Cdr.Deserialize<Fibonacci_Goal>(decodedCDR).Order);
        }

        [Fact]
        public void SendGoalResponseMatchesGolden()
        {
            var frame = ActionFrameDecoder.EncodeSendGoalResponse(true, 1_700_000_000, 123_456_789);
            Assert.Equal(LookupTransformSendGoalResponse, frame);
            var decoded = ActionFrameDecoder.DecodeSendGoalResponse(LookupTransformSendGoalResponse);
            Assert.True(decoded.Accepted);
            Assert.Equal(1_700_000_000, decoded.StampSec);
            Assert.Equal(123_456_789u, decoded.StampNanosec);
        }

        // MARK: - GetResult

        [Fact]
        public void GetResultRequestMatchesGolden()
        {
            Assert.Equal(GetResultRequest, ActionFrameDecoder.EncodeGetResultRequest(GoalId));
            Assert.Equal(GoalId, ActionFrameDecoder.DecodeGetResultRequest(GetResultRequest));
        }

        [Fact]
        public void LookupTransformGetResultResponseMatchesGolden()
        {
            var resultCDR = EncodeResultResponse(4, LookupTransformResult());
            var frame = ActionFrameDecoder.EncodeGetResultResponse(4, resultCDR);
            Assert.Equal(LookupTransformGetResultResponse, frame);
            // The same bytes as the rosidl wrapper encoded in one pass.
            var wrapper = new LookupTransform_GetResult_Response { Status = 4, Result = LookupTransformResult() };
            Assert.Equal(frame, Encode(wrapper));
        }

        [Fact]
        public void LookupTransformGetResultResponseDecodesGolden()
        {
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(LookupTransformGetResultResponse);
            Assert.Equal(4, status);
            var result = DecodeResultResponse<LookupTransform_Result>(resultCDR);
            Assert.Equal(1.5, result.Transform.Transform.Translation.X);
            Assert.Equal(-2.25, result.Transform.Transform.Translation.Y);
            Assert.Equal(LookupTransformResult(), result);
        }

        [Fact]
        public void CanceledGetResultResponseDecodesGolden()
        {
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(LookupTransformCanceledResponse);
            Assert.Equal(5, status);
            Assert.Equal(new LookupTransform_Result(), DecodeResultResponse<LookupTransform_Result>(resultCDR));
        }

        [Fact]
        public void FibonacciGetResultResponseMatchesGolden()
        {
            var result = new Fibonacci_Result { Sequence = new[] { 0, 1, 1, 2, 3 } };
            var frame = ActionFrameDecoder.EncodeGetResultResponse(4, EncodeResultResponse(4, result));
            Assert.Equal(FibonacciGetResultResponse, frame);
            var (status, decodedCDR) = ActionFrameDecoder.DecodeGetResultResponse(FibonacciGetResultResponse);
            Assert.Equal(4, status);
            Assert.Equal(result, DecodeResultResponse<Fibonacci_Result>(decodedCDR));
        }

        /// <summary>
        /// A result whose first field is a float64 (control_msgs/action/GripperCommand's shape). XCDR v1 pads the
        /// status byte to body offset 8 before it, as rosidl lays out the GetResult response.
        /// </summary>
        [Fact]
        public void GetResultResponseWithAnEightByteFirstFieldKeepsTheRosidlLayout()
        {
            var result = new EightByteFirstResult { Position = 0.25, Effort = -12.5, Stalled = false, ReachedGoal = true };
            var frame = ActionFrameDecoder.EncodeGetResultResponse(4, EncodeResultResponse(4, result));
            var expected = Hex.Bytes("00010000" + "04" + "00000000000000"
                + "000000000000d03f" + "00000000000029c0" + "00" + "01");
            Assert.Equal(expected, frame);
            var (status, decodedCDR) = ActionFrameDecoder.DecodeGetResultResponse(expected);
            Assert.Equal(4, status);
            var decoded = DecodeResultResponse<EightByteFirstResult>(decodedCDR);
            Assert.Equal((0.25, -12.5, false, true), (decoded.Position, decoded.Effort, decoded.Stalled, decoded.ReachedGoal));
        }

        [Fact]
        public void GetResultResponseWithoutResultIsTheMinimalFrame() =>
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00 },
                ActionFrameDecoder.EncodeGetResultResponse(6, Array.Empty<byte>()));

        // MARK: - FeedbackMessage

        [Fact]
        public void LookupTransformFeedbackMatchesGolden()
        {
            var frame = ActionFrameDecoder.EncodeFeedbackMessage(GoalId, Encode(new LookupTransform_Feedback()));
            // The golden carries 3 bytes of end-of-buffer padding after the dummy byte.
            Assert.Equal(LookupTransformFeedback.Take(frame.Length).ToArray(), frame);
            Assert.Equal(3, LookupTransformFeedback.Length - frame.Length);
            var (goalId, decodedCDR) = ActionFrameDecoder.DecodeFeedbackMessage(LookupTransformFeedback);
            Assert.Equal(GoalId, goalId);
            CSharpROS2.Messages.Cdr.Deserialize<LookupTransform_Feedback>(decodedCDR);
        }

        [Fact]
        public void FibonacciFeedbackMatchesGolden()
        {
            var frame = ActionFrameDecoder.EncodeFeedbackMessage(GoalId,
                Encode(new Fibonacci_Feedback { Sequence = new[] { 0, 1, 1 } }));
            Assert.Equal(FibonacciFeedback, frame);
            var (goalId, decodedCDR) = ActionFrameDecoder.DecodeFeedbackMessage(FibonacciFeedback);
            Assert.Equal(GoalId, goalId);
            Assert.Equal(new[] { 0, 1, 1 }, CSharpROS2.Messages.Cdr.Deserialize<Fibonacci_Feedback>(decodedCDR).Sequence);
        }

        // MARK: - GoalStatusArray

        [Fact]
        public void StatusArrayMatchesGolden()
        {
            var golden = (byte[])StatusArray.Clone();
            foreach (var i in new[] { 49, 50, 51, 77, 78, 79 }) golden[i] = 0;
            Assert.Equal(golden, ActionFrameDecoder.EncodeStatusArray(StatusEntries));

            var decoded = ActionFrameDecoder.DecodeStatusArray(StatusArray);
            Assert.Equal(3, decoded.Count);
            for (int i = 0; i < 3; i++)
            {
                Assert.Equal(StatusEntries[i].Uuid, decoded[i].Uuid);
                Assert.Equal(StatusEntries[i].StampSec, decoded[i].StampSec);
                Assert.Equal(StatusEntries[i].StampNanosec, decoded[i].StampNanosec);
                Assert.Equal(StatusEntries[i].Status, decoded[i].Status);
            }
        }

        [Fact]
        public void StatusArrayRejectsACountThePayloadCannotHold()
        {
            var frame = (byte[])StatusArray.Clone();
            frame[4] = 4; // claims four goals, carries three
            Assert.ThrowsAny<Exception>(() => ActionFrameDecoder.DecodeStatusArray(frame));
        }

        // MARK: - CancelGoal request

        [Fact]
        public void CancelGoalRequestLayout()
        {
            var goalId = Range(0, 16);
            var frame = ActionFrameDecoder.EncodeCancelGoalRequest(goalId, 100, 200);
            Assert.Equal(Hex.Bytes("00010000000102030405060708090a0b0c0d0e0f64000000c8000000"), frame);

            // A request that names no goal and no stamp is all zeros after the header.
            var sweep = ActionFrameDecoder.EncodeCancelGoalRequest(null, null, null);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00 }.Concat(new byte[24]).ToArray(), sweep);

            // Swift also decodes a slice that does not start at offset 0 of its storage; byte[] has no such
            // slices, so the C# port decodes a copy.
            var padded = new byte[] { 0xff }.Concat(frame).ToArray();
            var request = ActionFrameDecoder.DecodeCancelGoalRequest(padded.Skip(1).ToArray());
            Assert.Equal(goalId, request.GoalId);
            Assert.Equal(100, request.StampSec);
            Assert.Equal(200u, request.StampNanosec);
            Assert.ThrowsAny<Exception>(() => ActionFrameDecoder.DecodeCancelGoalRequest(frame.Take(27).ToArray()));
        }

        // MARK: - CancelGoal response

        [Fact]
        public void CancelGoalResponseMatchesGolden()
        {
            var golden = (byte[])CancelGoalResponse.Clone();
            for (int i = 5; i < 8; i++) golden[i] = 0;
            var entries = StatusEntries.Take(2).Select(e => new CancelGoalAck.GoalEntry(e.Uuid, e.StampSec, e.StampNanosec)).ToList();
            Assert.Equal(golden, ActionFrameDecoder.EncodeCancelGoalResponse(0, entries));

            var ack = ActionFrameDecoder.DecodeCancelGoalResponse(CancelGoalResponse);
            Assert.Equal(0, ack.ReturnCode);
            Assert.Equal(entries.Select(e => e.Uuid), ack.GoalsCanceling.Select(e => e.Uuid));
            Assert.Equal(new[] { 100, 101 }, ack.GoalsCanceling.Select(e => e.StampSec));
            Assert.Equal(new uint[] { 200, 201 }, ack.GoalsCanceling.Select(e => e.StampNanosec));
        }

        [Fact]
        public void CancelGoalResponseRejectsACountThePayloadCannotHold()
        {
            var frame = (byte[])CancelGoalResponse.Clone();
            frame[8] = 3; // claims three goals, carries two
            Assert.ThrowsAny<Exception>(() => ActionFrameDecoder.DecodeCancelGoalResponse(frame));
        }

        // MARK: - Umbrella round trip

        [Fact]
        public async Task ActionServerEncodesTheGoldenResultResponse()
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
            await node.CreateActionServerAsync(LookupTransform.Descriptor, "/lookup_transform",
                new LookupTransformHandler(LookupTransformResult()));

            var (accepted, _, _) = await captured!.OnSendGoal(GoalId, Encode(LookupTransformGoal())).WithTimeout();
            Assert.True(accepted);
            GetResultAck? ack = null;
            for (int i = 0; i < 40; i++)
            {
                try
                {
                    var r = await captured.OnGetResult(GoalId).WithTimeout();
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
            Assert.NotNull(ack);
            Assert.Equal(LookupTransformGetResultResponse, ActionFrameDecoder.EncodeGetResultResponse(ack!.Status, ack.ResultCDR));
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task ActionClientDecodesTheGoldenResultResponse()
        {
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(LookupTransformGetResultResponse);
            var mock = new MockTransportSession
            {
                ActionClientFactory = (_, __, ___, ____) =>
                    MockActionClient.MakeAccepting(getResultStatus: status, getResultCDR: resultCDR),
            };
            var ctx = await MakeContext(mock);
            var node = await ctx.CreateNodeAsync("t", options: NoParams);
            var client = await node.CreateActionClientAsync(LookupTransform.Descriptor, "/lookup_transform");
            var handle = await client.SendGoalAsync(LookupTransformGoal()).WithTimeout();
            var result = await handle.ResultAsync(TimeSpan.FromSeconds(2)).WithTimeout();
            Assert.Equal(ActionGoalStatus.Succeeded, result.Status);
            Assert.Equal(LookupTransformResult(), result.Result);
            await ctx.ShutdownAsync().WithTimeout();
        }

        // MARK: - Helpers

        /// <summary>A payload as the umbrella encodes goals and feedback: header, then the fields.</summary>
        private static byte[] Encode(ICdrSerializable value)
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        /// <summary>A result as the umbrella encodes it: the whole GetResult response in one pass.</summary>
        private static byte[] EncodeResultResponse(sbyte status, ICdrSerializable result)
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            encoder.WriteInt8(status);
            result.Encode(encoder);
            return encoder.ToArray();
        }

        private static R DecodeResultResponse<R>(byte[] resultCDR) where R : ICdrSerializable, new()
        {
            var decoder = new CdrDecoder(resultCDR);
            decoder.ReadInt8();
            return CSharpROS2.Messages.Cdr.Read<R>(decoder);
        }

        /// <summary><c>float64 position, float64 effort, bool stalled, bool reached_goal</c> (GripperCommand's result).</summary>
        private sealed class EightByteFirstResult : ICdrSerializable
        {
            public double Position;
            public double Effort;
            public bool Stalled;
            public bool ReachedGoal;

            public void Encode(CdrEncoder encoder)
            {
                encoder.WriteFloat64(Position);
                encoder.WriteFloat64(Effort);
                encoder.WriteBool(Stalled);
                encoder.WriteBool(ReachedGoal);
            }

            public void Decode(CdrDecoder decoder)
            {
                Position = decoder.ReadFloat64();
                Effort = decoder.ReadFloat64();
                Stalled = decoder.ReadBool();
                ReachedGoal = decoder.ReadBool();
            }
        }

        private sealed class LookupTransformHandler
            : ActionServerHandler<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback>
        {
            private readonly LookupTransform_Result _result;
            public LookupTransformHandler(LookupTransform_Result result) => _result = result;
            public override Task<GoalResponse> HandleGoalAsync(LookupTransform_Goal goal) => Task.FromResult(GoalResponse.Accept);
            public override Task<CancelResponse> HandleCancelAsync(
                ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback> handle) =>
                Task.FromResult(CancelResponse.Accept);
            public override Task<LookupTransform_Result> ExecuteAsync(
                ActionGoalHandle<LookupTransform_Goal, LookupTransform_Result, LookupTransform_Feedback> handle,
                CancellationToken ct) => Task.FromResult(_result);
        }
    }
}
