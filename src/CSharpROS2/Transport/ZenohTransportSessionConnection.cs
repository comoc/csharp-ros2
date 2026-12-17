// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Connection.swift
// Connection establishment with a timeout.

using System;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        /// <summary>
        /// Opens the client on a worker thread and waits at most <paramref name="timeout"/>. An open that
        /// outlives the timeout keeps running in the background, as in Swift.
        /// </summary>
        internal async Task ConnectWithTimeoutAsync(string locator, TimeSpan timeout, CancellationToken cancellationToken)
        {
            var client = Client;
            var open = Task.Run(() => client.Open(locator));
            using var delayCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
            var delay = Task.Delay(timeout, delayCts.Token);
            var first = await Task.WhenAny(open, delay).ConfigureAwait(false);
            if (first != open)
            {
                cancellationToken.ThrowIfCancellationRequested();
                throw TransportException.ConnectionTimeout(timeout);
            }
            delayCts.Cancel();
            if (open.IsFaulted)
            {
                var error = open.Exception!.GetBaseException();
                throw TransportException.ConnectionFailed(error.Message);
            }
        }
    }
}
