// Port of swift-ros2 Tests/SwiftROS2TransportTests/ActionFrameDecoderTests.swift
// Round-trip tests for the per-frame CDR helpers shared between the DDS and Zenoh action transports.

using System;
using System.Buffers.Binary;
using System.Linq;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ActionFrameDecoderTests
    {
        private static readonly byte[] CdrHeader = { 0x00, 0x01, 0x00, 0x00 }; // XCDR v1 little-endian
        private static readonly byte[] GoalId16 = Enumerable.Repeat((byte)0xAB, 16).ToArray();

        private static byte[] Cat(params byte[][] parts) => parts.SelectMany(p => p).ToArray();
        private static byte[] Rep(byte b, int n) => Enumerable.Repeat(b, n).ToArray();

        [Fact]
        public void EncodeDecodeSendGoalRequestRoundTrip()
        {
            var goalCDR = Cat(CdrHeader, new byte[] { 0xDE, 0xAD, 0xBE, 0xEF });
            var frame = ActionFrameDecoder.EncodeSendGoalRequest(GoalId16, goalCDR);
            var (parsedId, parsedGoal) = ActionFrameDecoder.DecodeSendGoalRequest(frame);
            Assert.Equal(GoalId16, parsedId);
            Assert.Equal(goalCDR, parsedGoal);
        }

        [Fact]
        public void SendGoalRequestCarriesASingleEncapsulationHeader()
        {
            var userGoal = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00 };
            var goalId = Rep(0xAB, 16);
            var frame = ActionFrameDecoder.EncodeSendGoalRequest(goalId, userGoal);
            Assert.Equal(Cat(new byte[] { 0, 1, 0, 0 }, goalId, new byte[] { 5, 0, 0, 0 }), frame);
        }

        [Fact]
        public void DecodeRestoresHeaderEvenWhenBodyLooksLikeOne()
        {
            var goalId = Rep(0x01, 16);
            var wire = Cat(new byte[] { 0, 1, 0, 0 }, goalId, new byte[] { 0, 1, 0, 0 });
            var (_, goalCDR) = ActionFrameDecoder.DecodeSendGoalRequest(wire);
            Assert.Equal(new byte[] { 0, 1, 0, 0, 0, 1, 0, 0 }, goalCDR);
        }

        [Fact]
        public void FeedbackAndResultFramesCarryASingleHeader()
        {
            var body = new byte[] { 0, 1, 0, 0, 2, 0, 0, 0 };
            var goalId = Rep(0x02, 16);
            Assert.Equal(Cat(new byte[] { 0, 1, 0, 0 }, goalId, new byte[] { 2, 0, 0, 0 }),
                ActionFrameDecoder.EncodeFeedbackMessage(goalId, body));
            var response = new byte[] { 0, 1, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0 };
            Assert.Equal(new byte[] { 0, 1, 0, 0, 4, 0, 0, 0, 2, 0, 0, 0 },
                ActionFrameDecoder.EncodeGetResultResponse(4, response));
        }

        [Fact]
        public void ResultIsNotRealignedToAFixedOffset()
        {
            var response = new byte[] { 0, 1, 0, 0, 0, 1 };
            Assert.Equal(new byte[] { 0, 1, 0, 0, 4, 1 }, ActionFrameDecoder.EncodeGetResultResponse(4, response));
            var (status, decoded) = ActionFrameDecoder.DecodeGetResultResponse(new byte[] { 0, 1, 0, 0, 4, 1 });
            Assert.Equal(4, status);
            Assert.Equal(new byte[] { 0, 1, 0, 0, 4, 1 }, decoded);
        }

        [Fact]
        public void DecodedFeedbackAndResultCarryExactlyOneHeader()
        {
            var goalId = Rep(0x03, 16);
            var fbWire = Cat(new byte[] { 0, 1, 0, 0 }, goalId, new byte[] { 7, 0, 0, 0 });
            var (_, fb) = ActionFrameDecoder.DecodeFeedbackMessage(fbWire);
            Assert.Equal(new byte[] { 0, 1, 0, 0, 7, 0, 0, 0 }, fb);

            var resultWire = new byte[] { 0, 1, 0, 0, 4, 0, 0, 0, 9, 0, 0, 0 };
            var (status, result) = ActionFrameDecoder.DecodeGetResultResponse(resultWire);
            Assert.Equal(4, status);
            Assert.Equal(resultWire, result);
        }

        [Fact]
        public void StripInnerEncapsulationHeader()
        {
            Assert.Equal(new byte[] { 5 }, ActionFrameDecoder.StripInnerEncapsulationHeader(Cat(CdrHeader, new byte[] { 5 })));
            Assert.Equal(new byte[] { 5 }, ActionFrameDecoder.StripInnerEncapsulationHeader(new byte[] { 5 }));
            Assert.Empty(ActionFrameDecoder.StripInnerEncapsulationHeader(Array.Empty<byte>()));
        }

        [Fact]
        public void DecodeSendGoalRequestTooShortThrows()
        {
            var tooShort = new byte[] { 0, 1, 0, 0, 0 };
            Assert.Throws<ActionFrameDecoderException>(() => ActionFrameDecoder.DecodeSendGoalRequest(tooShort));
        }

        [Fact]
        public void EncodeDecodeGetResultRequestRoundTrip()
        {
            var frame = ActionFrameDecoder.EncodeGetResultRequest(GoalId16);
            Assert.Equal(GoalId16, ActionFrameDecoder.DecodeGetResultRequest(frame));
        }

        [Fact]
        public void EncodeSendGoalResponse()
        {
            var frame = ActionFrameDecoder.EncodeSendGoalResponse(true, 7, 11);
            Assert.Equal(4 + 1 + 3 + 4 + 4, frame.Length);
            Assert.Equal(CdrHeader, frame.Take(4).ToArray());
            Assert.Equal(1, frame[4]);
            Assert.Equal(7, BinaryPrimitives.ReadInt32LittleEndian(frame.AsSpan(8)));
            Assert.Equal(11u, BinaryPrimitives.ReadUInt32LittleEndian(frame.AsSpan(12)));
        }

        [Fact]
        public void EncodeGetResultResponse()
        {
            var resultCDR = Cat(CdrHeader, new byte[] { 0, 0, 0, 0, 0x11, 0x22, 0x33, 0x44 });
            var frame = ActionFrameDecoder.EncodeGetResultResponse(4, resultCDR);
            Assert.Equal(CdrHeader, frame.Take(4).ToArray());
            Assert.Equal(4, frame[4]);
            Assert.Equal(resultCDR.Skip(5).ToArray(), frame.Skip(5).ToArray());
        }

        [Fact]
        public void EncodeDecodeFeedbackMessageRoundTrip()
        {
            var userCDR = Cat(CdrHeader, new byte[] { 0x77, 0x88 });
            var frame = ActionFrameDecoder.EncodeFeedbackMessage(GoalId16, userCDR);
            var (parsedId, parsedFeedback) = ActionFrameDecoder.DecodeFeedbackMessage(frame);
            Assert.Equal(GoalId16, parsedId);
            Assert.Equal(userCDR, parsedFeedback);
        }

        [Fact]
        public void EncodeDecodeStatusArrayRoundTrip()
        {
            var entries = new[]
            {
                new ActionStatusEntry(GoalId16, 1, 2, 1),
                new ActionStatusEntry(Rep(0xCD, 16), 3, 4, 4),
            };
            var frame = ActionFrameDecoder.EncodeStatusArray(entries);
            var parsed = ActionFrameDecoder.DecodeStatusArray(frame);
            Assert.Equal(2, parsed.Count);
            Assert.Equal(entries[0].Uuid, parsed[0].Uuid);
            Assert.Equal(1, parsed[0].Status);
            Assert.Equal(entries[1].Uuid, parsed[1].Uuid);
            Assert.Equal(4, parsed[1].Status);
        }

        [Fact]
        public void DecodeStatusArrayEmptyRoundTrip()
        {
            var frame = ActionFrameDecoder.EncodeStatusArray(Array.Empty<ActionStatusEntry>());
            Assert.Empty(ActionFrameDecoder.DecodeStatusArray(frame));
        }
    }
}
