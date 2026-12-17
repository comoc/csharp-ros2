// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohHistoryGateTests.swift
// Ordering and de-duplication of a transient-local subscription's history.

using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohHistoryGateTests
    {
        private readonly ZenohWireCodec _codec = new ZenohWireCodec(Ros2Distro.Jazzy);
        private readonly byte[] _gidA = Enumerable.Repeat((byte)0xA1, 16).ToArray();
        private readonly byte[] _gidB = Enumerable.Repeat((byte)0xB2, 16).ToArray();

        private ZenohSample Sample(byte tag, byte[]? gid = null, long seq = 0, long ts = 0) =>
            new ZenohSample("0/tf_static/tf2_msgs::msg::dds_::TFMessage_/RIHS01_x", new[] { tag },
                gid == null ? null : _codec.BuildAttachment(seq, ts, gid));

        private (ZenohHistoryGate Gate, List<byte> Delivered) MakeGate()
        {
            var delivered = new List<byte>();
            var gate = new ZenohHistoryGate(s => delivered.Add(s.Payload[0]));
            return (gate, delivered);
        }

        [Fact]
        public void HistoryIsDeliveredBeforeLiveSamplesHeldDuringTheQuery()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(3, _gidA, 3, 300));
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.ReceiveHistory(Sample(2, _gidA, 2, 200));
            Assert.Empty(delivered);

            gate.Finish();
            Assert.Equal(new byte[] { 1, 2, 3 }, delivered);

            gate.ReceiveLive(Sample(4, _gidA, 4, 400));
            Assert.Equal(new byte[] { 1, 2, 3, 4 }, delivered);
        }

        [Fact]
        public void ALiveSampleAlsoFoundInTheHistoryIsDeliveredOnce()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(2, _gidA, 2, 200));
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.ReceiveHistory(Sample(2, _gidA, 2, 200));
            gate.Finish();
            Assert.Equal(new byte[] { 1, 2 }, delivered);
        }

        [Fact]
        public void TheSameSequenceNumberFromAnotherPublisherIsNotADuplicate()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(2, _gidB, 1, 200));
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.Finish();
            Assert.Equal(new byte[] { 1, 2 }, delivered);
        }

        [Fact]
        public void HistoryFromSeveralPublishersIsOrderedBySourceTimestamp()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveHistory(Sample(3, _gidB, 7, 300));
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.ReceiveHistory(Sample(2, _gidB, 6, 200));
            gate.Finish();
            Assert.Equal(new byte[] { 1, 2, 3 }, delivered);
        }

        [Fact]
        public void SamplesWithoutAnAttachmentKeepArrivalOrderAndAreNeverDropped()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(9));
            gate.ReceiveHistory(Sample(5));
            gate.ReceiveHistory(Sample(4));
            gate.Finish();
            Assert.Equal(new byte[] { 5, 4, 9 }, delivered);
        }

        [Fact]
        public void RepliesAfterTheEndAreDroppedAndFinishRunsOnce()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.Finish();
            gate.ReceiveHistory(Sample(2, _gidA, 2, 200));
            gate.Finish();
            Assert.Equal(new byte[] { 1 }, delivered);
        }

        [Fact]
        public void AQueryWithoutRepliesLetsLiveSamplesThrough()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(1, _gidA, 1, 100));
            gate.Finish();
            gate.ReceiveLive(Sample(2, _gidA, 2, 200));
            Assert.Equal(new byte[] { 1, 2 }, delivered);
        }

        [Fact]
        public void CloseDropsEverything()
        {
            var (gate, delivered) = MakeGate();
            gate.ReceiveLive(Sample(2, _gidA, 2, 200));
            gate.ReceiveHistory(Sample(1, _gidA, 1, 100));
            gate.Close();
            gate.Finish();
            gate.ReceiveLive(Sample(3, _gidA, 3, 300));
            Assert.Empty(delivered);
        }

        [Fact]
        public void HeldLiveSamplesAreBounded()
        {
            var (gate, delivered) = MakeGate();
            for (int i = 0; i < ZenohHistoryGate.MaxHeldLiveSamples + 5; i++)
                gate.ReceiveLive(Sample((byte)(i % 256), _gidA, i, i));
            gate.Finish();
            Assert.Equal(ZenohHistoryGate.MaxHeldLiveSamples, delivered.Count);
            Assert.Equal(5, delivered[0]);
        }
    }
}
