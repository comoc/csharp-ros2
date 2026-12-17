// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/ClientPendingTable.swift
// Per-client correlation table for DDS request / reply matching, and the request / reply
// helpers the DDS service and action clients share. (Zenoh's queryable owns correlation
// natively, so the Zenoh transport does not use it.)

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport.Internal
{
    /// <summary>Per-Service-Client correlation table keyed by sequence number. Thread-safe.</summary>
    internal sealed class ClientPendingTable
    {
        private readonly object _lock = new object();
        private readonly Dictionary<long, TaskCompletionSource<byte[]>> _pending =
            new Dictionary<long, TaskCompletionSource<byte[]>>();

        /// <summary>Registers a pending reply under <paramref name="seq"/> and returns its task.</summary>
        internal Task<byte[]> Insert(long seq)
        {
            var tcs = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
            lock (_lock) _pending[seq] = tcs;
            return tcs.Task;
        }

        internal bool Resolve(long seq, byte[] reply)
        {
            var tcs = Take(seq);
            return tcs != null && tcs.TrySetResult(reply);
        }

        internal bool Resolve(long seq, Exception error)
        {
            var tcs = Take(seq);
            return tcs != null && tcs.TrySetException(error);
        }

        internal bool Cancel(long seq)
        {
            var tcs = Take(seq);
            return tcs != null && tcs.TrySetException(TransportException.RequestCancelled());
        }

        internal void FailAll(Exception error)
        {
            List<TaskCompletionSource<byte[]>> snapshot;
            lock (_lock)
            {
                snapshot = _pending.Values.ToList();
                _pending.Clear();
            }
            foreach (var tcs in snapshot) tcs.TrySetException(error);
        }

        private TaskCompletionSource<byte[]>? Take(long seq)
        {
            lock (_lock)
            {
                if (!_pending.TryGetValue(seq, out var tcs)) return null;
                _pending.Remove(seq);
                return tcs;
            }
        }

        /// <summary>
        /// Registers <paramref name="seq"/>, runs <paramref name="send"/> to issue the request, and returns
        /// the reply <see cref="Resolve(long, byte[])"/> delivers. Throws <c>RequestTimeout</c> after
        /// <paramref name="timeout"/>, the error <paramref name="send"/> throws, or <c>RequestCancelled</c>
        /// when <paramref name="cancellationToken"/> fires. A timeout at or above
        /// <see cref="SleepDurationGuard.MaxSafeSleepDuration"/> starts no timer.
        /// </summary>
        internal async Task<byte[]> AwaitReplyAsync(long seq, TimeSpan timeout, Action send,
            CancellationToken cancellationToken = default)
        {
            var task = Insert(seq);
            if (cancellationToken.IsCancellationRequested)
            {
                Cancel(seq);
                return await task.ConfigureAwait(false);
            }
            using var timerCts = new CancellationTokenSource();
            using var registration = cancellationToken.Register(() => Cancel(seq));
            if (SleepDurationGuard.IsSafeSleepDuration(timeout))
            {
                _ = TimeoutAsync(seq, timeout, timerCts.Token);
            }
            try
            {
                send();
            }
            catch (Exception e)
            {
                Resolve(seq, e);
            }
            try
            {
                return await task.ConfigureAwait(false);
            }
            finally
            {
                timerCts.Cancel();
            }
        }

        private async Task TimeoutAsync(long seq, TimeSpan timeout, CancellationToken ct)
        {
            try
            {
                await SleepDurationGuard.DelayAsync(timeout, ct).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                return;
            }
            Resolve(seq, TransportException.RequestTimeout(timeout));
        }
    }

    internal static class DDSClientWaitExtensions
    {
        /// <summary>
        /// Polls every 100 ms until each of the endpoints' writers has matched a reader and each reader a
        /// writer. Returns false when <paramref name="timeout"/> passes first; <paramref name="endpoints"/>
        /// returns null while they are not available. Throws <see cref="OperationCanceledException"/> on cancel.
        /// </summary>
        internal static async Task<bool> WaitUntilMatchedAsync(this IDDSClient client, TimeSpan timeout,
            Func<(IReadOnlyList<IDDSWriterHandle> Writers, IReadOnlyList<IDDSReaderHandle> Readers)?> endpoints,
            CancellationToken cancellationToken = default)
        {
            var sw = Stopwatch.StartNew();
            while (sw.Elapsed < timeout)
            {
                var ep = endpoints();
                if (ep is { } e && e.Writers.All(client.IsPublicationMatched) && e.Readers.All(client.IsSubscriptionMatched))
                    return true;
                try
                {
                    await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                }
                cancellationToken.ThrowIfCancellationRequested();
            }
            return false;
        }
    }
}
