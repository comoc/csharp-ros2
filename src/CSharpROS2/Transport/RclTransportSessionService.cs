// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession+Service.swift
// Service Server / Client for the rcl transport. Serialize-shim design: the C bridge converts bytes
// to typed rosidl structs (rmw_deserialize / rmw_serialize) and calls the typed rcl service API.
// This layer stays byte-oriented: IRclClient surfaces raw CDR plus an opaque 24-byte request-id
// blob (server) or rcl's int64 sequence number (client) for correlation.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    internal sealed partial class RclTransportSession
    {
        // ITransportSession (no node identity → single-node fallback).
        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, Func<byte[], Task<byte[]>> handler) =>
            CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, null, null, handler);

        // INodeScopedSession (node-aware creation).
        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Service name cannot be empty");
            if (string.IsNullOrEmpty(serviceTypeName))
                throw TransportException.InvalidConfiguration("Service type name cannot be empty");
            // requestTypeHash / responseTypeHash are unused: rcl derives hashes from the typesupport.
            var node = PreflightServiceEntity(nodeName, nodeNamespace);
            var server = new RclTransportServiceServer(Client, name, handler);
            var target = new StrongReference<RclTransportServiceServer>(server);
            var handle = Client.CreateServiceServer(node, serviceTypeName, name, qos, (data, requestId) =>
            {
                if (target.TryGetTarget(out var s)) s.HandleIncomingRequest(data, requestId);
            });
            server.AttachHandle(handle);
            AppendServiceServer(server);
            return server;
        }

        // Swift's NodeScopedSession default: the service-type-hash overload forwards to the one without it.
        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler) =>
            CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, nodeName, nodeNamespace, handler);

        // ITransportSession (no node identity → single-node fallback).
        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos) =>
            CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, null, null);

        // INodeScopedSession (node-aware creation).
        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Service name cannot be empty");
            if (string.IsNullOrEmpty(serviceTypeName))
                throw TransportException.InvalidConfiguration("Service type name cannot be empty");
            var node = PreflightServiceEntity(nodeName, nodeNamespace);
            var serviceClient = new RclTransportServiceClient(Client, name);
            var target = new StrongReference<RclTransportServiceClient>(serviceClient);
            var handle = Client.CreateServiceClient(node, serviceTypeName, name, qos, (sequenceNumber, data) =>
            {
                if (target.TryGetTarget(out var c)) c.HandleIncomingResponse(sequenceNumber, data);
            });
            serviceClient.AttachHandle(handle);
            AppendServiceClient(serviceClient);
            return serviceClient;
        }

        // Swift's NodeScopedSession default: the service-type-hash overload forwards to the one without it.
        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace) =>
            CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, nodeName, nodeNamespace);
    }

    // MARK: - RCL Transport Service Server

    internal sealed class RclTransportServiceServer : ITransportService
    {
        private readonly IRclClient _client;
        private IRclServiceHandle? _handle;
        private readonly Func<byte[], Task<byte[]>> _handler;
        private readonly object _lock = new object();
        private bool _closed;

        public string Name { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock)
                {
                    if (_closed) return false;
                    return _handle?.IsActive ?? false;
                }
            }
        }

        internal RclTransportServiceServer(IRclClient client, string name, Func<byte[], Task<byte[]>> handler)
        {
            _client = client;
            Name = name;
            _handler = handler;
        }

        internal void AttachHandle(IRclServiceHandle handle)
        {
            lock (_lock) _handle = handle;
        }

        /// <summary>
        /// Called from the service's wait thread. Runs the user handler on the thread pool and sends
        /// the response with the same opaque request id. A throwing handler drops the request (no
        /// reply), as on the DDS wire path.
        /// </summary>
        internal void HandleIncomingRequest(byte[] data, byte[] requestId)
        {
            var client = _client;
            var handler = _handler;
            var target = new StrongReference<RclTransportServiceServer>(this);
            Task.Run(async () =>
            {
                try
                {
                    var userReplyCDR = await handler(data).ConfigureAwait(false);
                    // Snapshot the handle after the handler so a server closed mid-handler drops the reply.
                    if (!target.TryGetTarget(out var self)) return;
                    var h = self.HandleSnapshot();
                    if (h == null) return;
                    RclTransportSession.TryIgnore(() => client.SendResponse(h, requestId, userReplyCDR));
                }
                catch
                {
                    // Best-effort drop, no reply.
                }
            });
        }

        private IRclServiceHandle? HandleSnapshot()
        {
            lock (_lock) return _closed ? null : _handle;
        }

        public void Close()
        {
            IRclServiceHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            // Blocks until any in-flight onRequest invocation has returned.
            if (h != null) _client.DestroyServiceServer(h);
        }
    }

    // MARK: - RCL Transport Service Client

    internal sealed class RclTransportServiceClient : ITransportClient
    {
        private readonly IRclClient _client;
        private IRclClientHandle? _handle;
        private readonly object _lock = new object();
        private bool _closed;
        private readonly RclPendingCallTable _pending = new RclPendingCallTable();

        public string Name { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock)
                {
                    if (_closed) return false;
                    return _handle?.IsActive ?? false;
                }
            }
        }

        internal RclTransportServiceClient(IRclClient client, string name)
        {
            _client = client;
            Name = name;
        }

        internal void AttachHandle(IRclClientHandle handle)
        {
            lock (_lock) _handle = handle;
        }

        /// <summary>Polls rcl's server availability every 100 ms; <c>RequestTimeout</c> at the deadline.</summary>
        public async Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed < timeout)
            {
                IRclClientHandle? h;
                lock (_lock) h = _closed ? null : _handle;
                if (h != null && _client.ServerAvailable(h)) return;
                try
                {
                    await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                }
                cancellationToken.ThrowIfCancellationRequested();
            }
            throw TransportException.RequestTimeout(timeout);
        }

        public Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            if (requestCDR.Length < 4)
                throw TransportException.InvalidConfiguration("requestCDR missing 4-byte CDR encapsulation header");
            IRclClientHandle? h;
            lock (_lock) h = _closed ? null : _handle;
            if (h == null) throw TransportException.SessionClosed();
            var rclClient = _client;
            return RclCorrelatedReply.AwaitAsync(_pending, timeout, () => rclClient.SendRequest(h, requestCDR),
                cancellationToken);
        }

        /// <summary>
        /// Called from the client's wait thread: hop to the thread pool before touching the pending
        /// table, so the wait thread never blocks on the table lock.
        /// </summary>
        internal void HandleIncomingResponse(long sequenceNumber, byte[] data)
        {
            var table = _pending;
            Task.Run(() => table.Resolve(sequenceNumber, data, null));
        }

        public void Close()
        {
            IRclClientHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            _pending.FailAll(TransportException.SessionClosed());
            // Blocks until any in-flight onResponse invocation has returned.
            if (h != null) _client.DestroyServiceClient(h);
        }
    }

    // MARK: - Correlated request/response park

    internal static class RclCorrelatedReply
    {
        /// <summary>
        /// Park a completion in <paramref name="table"/>, run <paramref name="send"/> (which returns rcl's
        /// sequence number, the correlation key), and await the matching reply, the timeout, or
        /// cancellation. Shared by the service client and the action client (one table per role).
        /// </summary>
        internal static async Task<byte[]> AwaitAsync(RclPendingCallTable table, TimeSpan timeout, Func<long> send,
            CancellationToken cancellationToken)
        {
            var tcs = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
            var seqOpt = table.RegisterAndSend(tcs, send);
            if (seqOpt == null) return await tcs.Task.ConfigureAwait(false); // resumed with the send error
            var seq = seqOpt.Value;
            using (cancellationToken.Register(() => table.Resolve(seq, null, TransportException.RequestCancelled())))
            using (var timeoutCts = new CancellationTokenSource())
            {
                // A "no timeout" stand-in duration starts no timeout task: wait indefinitely.
                if (SleepDurationGuard.IsSafeSleepDuration(timeout))
                {
                    var token = timeoutCts.Token;
                    _ = Task.Run(async () =>
                    {
                        try
                        {
                            await SleepDurationGuard.DelayAsync(timeout, token).ConfigureAwait(false);
                        }
                        catch (OperationCanceledException)
                        {
                            return; // reply arrived first
                        }
                        table.Resolve(seq, null, TransportException.RequestTimeout(timeout));
                    });
                }
                try
                {
                    return await tcs.Task.ConfigureAwait(false);
                }
                finally
                {
                    timeoutCts.Cancel();
                }
            }
        }
    }

    /// <summary>
    /// Lock-guarded completion table keyed by rcl's sequence number. rcl assigns the sequence number
    /// inside <c>rcl_send_request</c>, so <see cref="RegisterAndSend"/> holds the lock across the send
    /// and the registration: a response observed between the two is impossible. Close-aware:
    /// <see cref="FailAll"/> latches closed, and a later registration fails with <c>SessionClosed</c>
    /// without sending.
    /// </summary>
    internal sealed class RclPendingCallTable
    {
        private readonly object _lock = new object();
        private readonly Dictionary<long, TaskCompletionSource<byte[]>> _pending =
            new Dictionary<long, TaskCompletionSource<byte[]>>();
        private bool _isClosed;

        /// <summary>
        /// Runs <paramref name="send"/> and registers <paramref name="tcs"/> under the returned sequence
        /// number while holding the lock. Returns the sequence number; on a send failure (or after
        /// <see cref="FailAll"/>) completes <paramref name="tcs"/> with the error and returns null.
        /// </summary>
        internal long? RegisterAndSend(TaskCompletionSource<byte[]> tcs, Func<long> send)
        {
            Exception? failure;
            lock (_lock)
            {
                if (_isClosed)
                {
                    failure = TransportException.SessionClosed();
                }
                else
                {
                    try
                    {
                        var seq = send();
                        _pending[seq] = tcs;
                        return seq;
                    }
                    catch (Exception e)
                    {
                        failure = e;
                    }
                }
            }
            tcs.TrySetException(failure);
            return null;
        }

        /// <summary>Completes the call of <paramref name="seq"/> with <paramref name="data"/> or <paramref name="error"/>.</summary>
        internal bool Resolve(long seq, byte[]? data, Exception? error)
        {
            TaskCompletionSource<byte[]>? tcs;
            lock (_lock)
            {
                if (!_pending.TryGetValue(seq, out tcs)) return false;
                _pending.Remove(seq);
            }
            if (error != null) tcs.TrySetException(error);
            else tcs.TrySetResult(data ?? Array.Empty<byte>());
            return true;
        }

        internal void FailAll(Exception error)
        {
            List<TaskCompletionSource<byte[]>> snapshot;
            lock (_lock)
            {
                _isClosed = true;
                snapshot = new List<TaskCompletionSource<byte[]>>(_pending.Values);
                _pending.Clear();
            }
            foreach (var tcs in snapshot) tcs.TrySetException(error);
        }
    }
}
