// Port of swift-ros2 Tests/SwiftROS2TransportTests/ActionPendingTableTests.swift
// Behavior tests for the action-side correlation table (Swift actor -> synchronous lock-based class).

using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ActionPendingTableTests
    {
        private static byte[] MakeGoalId(byte b) => Enumerable.Repeat(b, 16).ToArray();

        private static async Task<List<T>> Drain<T>(AsyncQueue<T> queue)
        {
            var seen = new List<T>();
            await foreach (var item in queue) seen.Add(item);
            return seen;
        }

        [Fact]
        public async Task YieldFeedbackToRegisteredStream()
        {
            var table = new ActionPendingTable();
            var id = MakeGoalId(0xAA);
            var fb = new AsyncQueue<byte[]>();
            var st = new AsyncQueue<ActionStatusUpdate>();
            table.RegisterStreams(id, fb, st);

            Assert.True(table.YieldFeedback(id, new byte[] { 0x42 }));
            table.Cancel(id);

            var seen = await Drain(fb);
            Assert.Single(seen);
            Assert.Equal(new byte[] { 0x42 }, seen[0]);
            Assert.Empty(await Drain(st));
        }

        [Fact]
        public void YieldFeedbackUnknownGoalIsNoOp()
        {
            var table = new ActionPendingTable();
            Assert.False(table.YieldFeedback(MakeGoalId(0x01), new byte[0]));
        }

        [Fact]
        public async Task TerminalStatusFinishesStreams()
        {
            var table = new ActionPendingTable();
            var id = MakeGoalId(0xBB);
            var fb = new AsyncQueue<byte[]>();
            var st = new AsyncQueue<ActionStatusUpdate>();
            table.RegisterStreams(id, fb, st);

            table.YieldStatus(id, 2);
            table.YieldStatus(id, 4);

            Assert.Equal(new sbyte[] { 2, 4 }, (await Drain(st)).Select(s => s.Status).ToArray());
            Assert.Empty(await Drain(fb));
        }

        [Fact]
        public async Task CancelFinishesStreamsAndDropsTheGoal()
        {
            var table = new ActionPendingTable();
            var id = MakeGoalId(0xEE);
            var fb = new AsyncQueue<byte[]>();
            var st = new AsyncQueue<ActionStatusUpdate>();
            table.RegisterStreams(id, fb, st);

            Assert.True(table.Cancel(id));
            Assert.Empty(await Drain(fb));
            Assert.Empty(await Drain(st));
            Assert.Equal(0, table.Count);
            Assert.False(table.Cancel(id));
        }

        [Fact]
        public async Task FinishAllFinishesEveryGoal()
        {
            var table = new ActionPendingTable();
            var streams = new List<AsyncQueue<byte[]>>();
            foreach (byte b in new byte[] { 0x01, 0x02 })
            {
                var fb = new AsyncQueue<byte[]>();
                streams.Add(fb);
                table.RegisterStreams(MakeGoalId(b), fb, new AsyncQueue<ActionStatusUpdate>());
            }

            table.FinishAll();

            foreach (var s in streams) Assert.Empty(await Drain(s));
            Assert.Equal(0, table.Count);
        }
    }
}
