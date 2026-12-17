// Port of swift-ros2 Tests/SwiftROS2DDSTests/ClientPendingTableTests.swift
// Insert / resolve / cancel / failAll behaviors of the per-client correlation table.

using System;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    public class ClientPendingTableTests
    {
        [Fact]
        public async Task InsertAndResolve()
        {
            var table = new ClientPendingTable();
            var pending = table.Insert(1); // resolved externally
            await Task.Delay(10);
            Assert.True(table.Resolve(1, new byte[] { 0x01 }));
            Assert.Equal(new byte[] { 0x01 }, await pending);
        }

        [Fact]
        public async Task ResolveByOtherCaller()
        {
            var table = new ClientPendingTable();
            var pending = table.Insert(7);
            await Task.Delay(10);
            Assert.True(await Task.Run(() => table.Resolve(7, new byte[] { 0xAA })));
            Assert.Equal(new byte[] { 0xAA }, await pending);
        }

        [Fact]
        public void ResolveUnknownSeqIsNoOp()
        {
            var table = new ClientPendingTable();
            Assert.False(table.Resolve(999, Array.Empty<byte>()));
        }

        [Fact]
        public async Task FailAllResolvesAllPending()
        {
            var table = new ClientPendingTable();
            var a = table.Insert(1);
            var b = table.Insert(2);
            await Task.Delay(10);
            table.FailAll(TransportException.SessionClosed());
            await Assert.ThrowsAnyAsync<Exception>(() => a);
            await Assert.ThrowsAnyAsync<Exception>(() => b);
        }

        // MARK: - AwaitReplyAsync

        /// <summary>
        /// Runs <c>AwaitReplyAsync</c> and returns how it ended. When it has not finished after
        /// <paramref name="limitSeconds"/>, fails the test and unblocks it with <c>FailAll</c> so a
        /// regression shows up as a failure instead of a hang.
        /// </summary>
        private static async Task<(byte[]? Value, Exception? Error)> AwaitReplyOutcome(ClientPendingTable table,
            Func<Task<byte[]>> call, double limitSeconds = 5)
        {
            using var watchdogCts = new CancellationTokenSource();
            var watchdog = Task.Delay(TimeSpan.FromSeconds(limitSeconds), watchdogCts.Token)
                .ContinueWith(t =>
                {
                    if (!t.IsCanceled) table.FailAll(TransportException.SessionClosed());
                }, TaskScheduler.Default);
            (byte[]?, Exception?) outcome;
            try
            {
                outcome = (await call(), null);
            }
            catch (Exception e)
            {
                outcome = (null, e);
            }
            watchdogCts.Cancel();
            if (outcome.Item2 is TransportException te && te.Kind == TransportErrorKind.SessionClosed)
                Assert.Fail($"AwaitReplyAsync did not finish within {limitSeconds}s");
            return outcome;
        }

        [Fact]
        public async Task AwaitReplyTimesOutWhenTimeoutFiresImmediately()
        {
            // A zero timeout must not fire before the reply is registered and leave the call waiting forever.
            var table = new ClientPendingTable();
            for (long seq = 1; seq <= 50; seq++)
            {
                var s = seq;
                var (_, error) = await AwaitReplyOutcome(table, () => table.AwaitReplyAsync(s, TimeSpan.Zero, () => { }));
                var te = Assert.IsType<TransportException>(error);
                Assert.Equal(TransportErrorKind.RequestTimeout, te.Kind);
            }
        }

        [Fact]
        public async Task AwaitReplyFromCancelledCallerThrowsCancelledWithoutSending()
        {
            // Swift cancels the calling task; the C# equivalent is an already-cancelled token.
            var table = new ClientPendingTable();
            int sent = 0;
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            var (_, error) = await AwaitReplyOutcome(table,
                () => table.AwaitReplyAsync(1, TimeSpan.MaxValue, () => Interlocked.Increment(ref sent), cts.Token));
            var te = Assert.IsType<TransportException>(error);
            Assert.Equal(TransportErrorKind.RequestCancelled, te.Kind);
            Assert.Equal(0, Volatile.Read(ref sent));
        }

        [Fact]
        public async Task AwaitReplyReturnsReply()
        {
            var table = new ClientPendingTable();
            var (value, error) = await AwaitReplyOutcome(table, () => table.AwaitReplyAsync(3, TimeSpan.FromSeconds(5),
                () => { _ = Task.Run(() => table.Resolve(3, new byte[] { 0x2A })); }));
            Assert.Null(error);
            Assert.Equal(new byte[] { 0x2A }, value);
        }

        private sealed class SendFailed : Exception
        {
        }

        [Fact]
        public async Task AwaitReplySurfacesSendError()
        {
            var table = new ClientPendingTable();
            var (_, error) = await AwaitReplyOutcome(table,
                () => table.AwaitReplyAsync(4, TimeSpan.FromSeconds(5), () => throw new SendFailed()));
            Assert.IsType<SendFailed>(error);
        }
    }
}
