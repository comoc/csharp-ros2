// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession+Action.swift
// Action Server / Client for the rcl transport. Serialize-shim design: the C bridge converts bytes
// to typed rosidl wrapper structs and calls the typed rcl_action API. This layer stays
// byte-oriented and reuses the wire-path frame helpers (ActionFrameDecoder), so the public action
// API behaves identically on RCL and on the wire transports. rcl_action tracks accepted goals
// server-side (its status publisher and result-timeout expiry read that tracking), so this layer
// mirrors the umbrella's status snapshots into rcl's goal state machine via AcceptGoal /
// UpdateGoalState / NotifyGoalDone. ActionFrameDecoder owns the encapsulation-header contract
// (encode* strips the umbrella's header before splicing, decode* restores exactly one).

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
        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, TransportActionServerHandlers handlers) =>
            CreateActionServer(name, actionTypeName, roleTypeHashes, qos, null, null, handlers);

        // INodeScopedSession (node-aware creation).
        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace,
            TransportActionServerHandlers handlers)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Action name cannot be empty");
            if (string.IsNullOrEmpty(actionTypeName))
                throw TransportException.InvalidConfiguration("Action type name cannot be empty");
            // roleTypeHashes are unused: rcl derives hashes from the typesupport.
            var node = PreflightServiceEntity(nodeName, nodeNamespace);
            var server = new RclTransportActionServer(Client, name, handlers);
            var target = new StrongReference<RclTransportActionServer>(server);
            var callbacks = new RclActionServerCallbacks(
                (data, requestId) => { if (target.TryGetTarget(out var s)) s.HandleGoalRequest(data, requestId); },
                (data, requestId) => { if (target.TryGetTarget(out var s)) s.HandleCancelRequest(data, requestId); },
                (data, requestId) => { if (target.TryGetTarget(out var s)) s.HandleResultRequest(data, requestId); });
            var handle = Client.CreateActionServer(node, actionTypeName, name, qos, callbacks);
            server.AttachHandle(handle);
            AppendActionServer(server);
            return server;
        }

        // ITransportSession (no node identity → single-node fallback).
        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos) =>
            CreateActionClient(name, actionTypeName, roleTypeHashes, qos, null, null);

        // INodeScopedSession (node-aware creation).
        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Action name cannot be empty");
            if (string.IsNullOrEmpty(actionTypeName))
                throw TransportException.InvalidConfiguration("Action type name cannot be empty");
            var node = PreflightServiceEntity(nodeName, nodeNamespace);
            var actionClient = new RclTransportActionClient(Client, name);
            var target = new StrongReference<RclTransportActionClient>(actionClient);
            var callbacks = new RclActionClientCallbacks(
                (seq, data) => { if (target.TryGetTarget(out var c)) c.HandleGoalResponse(seq, data); },
                (seq, data) => { if (target.TryGetTarget(out var c)) c.HandleCancelResponse(seq, data); },
                (seq, data) => { if (target.TryGetTarget(out var c)) c.HandleResultResponse(seq, data); },
                data => { if (target.TryGetTarget(out var c)) c.HandleFeedback(data); },
                records => { if (target.TryGetTarget(out var c)) c.HandleStatus(records); });
            var handle = Client.CreateActionClient(node, actionTypeName, name, qos, callbacks);
            actionClient.AttachHandle(handle);
            AppendActionClient(actionClient);
            return actionClient;
        }
    }

    // MARK: - RCL Transport Action Server

    internal sealed class RclTransportActionServer : ITransportActionServer
    {
        private readonly IRclClient _client;
        private IRclActionServerHandle? _handle;
        private readonly TransportActionServerHandlers _handlers;
        private readonly object _lock = new object();
        private bool _closed;

        /// <summary>
        /// Serializes the whole rcl goal-state mirror step (map read/compare, the AcceptGoal /
        /// UpdateGoalState FFI calls, the map write), so concurrent snapshots cannot fire a state
        /// event against a goal rcl has not accepted yet. Never taken while <c>_lock</c> is held.
        /// </summary>
        private readonly object _mirrorLock = new object();

        /// <summary>
        /// Last status mirrored into rcl's goal state machine, per goal id. No entry = not yet
        /// rcl-accepted. Entries are committed only after the FFI call succeeded; terminal goals stay
        /// so repeated snapshots do not re-fire events. Guarded by <c>_mirrorLock</c>.
        /// </summary>
        private readonly Dictionary<byte[], sbyte> _rclGoalStatus = new Dictionary<byte[], sbyte>(ByteArrayComparer.Instance);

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

        internal RclTransportActionServer(IRclClient client, string name, TransportActionServerHandlers handlers)
        {
            _client = client;
            Name = name;
            _handlers = handlers;
        }

        internal void AttachHandle(IRclActionServerHandle handle)
        {
            lock (_lock) _handle = handle;
        }

        private IRclActionServerHandle? HandleSnapshot()
        {
            lock (_lock) return _closed ? null : _handle;
        }

        /// <summary>Register the goal with rcl_action exactly once (goal-response and status paths race here).</summary>
        private void EnsureAcceptedInRcl(byte[] goalId, int stampSec, uint stampNanosec)
        {
            var h = HandleSnapshot();
            if (h == null) return;
            lock (_mirrorLock)
            {
                if (_rclGoalStatus.ContainsKey(goalId)) return;
                try
                {
                    _client.AcceptGoal(h, goalId, stampSec, stampNanosec);
                }
                catch
                {
                    return;
                }
                _rclGoalStatus[goalId] = 1; // STATUS_ACCEPTED
            }
        }

        /// <summary>
        /// Called from the action server's wait thread. Decodes the SendGoal request, runs the accept
        /// handler, registers an accepted goal with rcl (accept-before-respond) and sends the response.
        /// A throwing handler drops the request (no reply), as on the wire path.
        /// </summary>
        internal void HandleGoalRequest(byte[] data, byte[] requestId)
        {
            var handlers = _handlers;
            var target = new StrongReference<RclTransportActionServer>(this);
            Task.Run(async () =>
            {
                try
                {
                    var (goalId, goalCDR) = ActionFrameDecoder.DecodeSendGoalRequest(data);
                    var (accepted, sec, nsec) = await handlers.OnSendGoal(goalId, goalCDR).ConfigureAwait(false);
                    if (!target.TryGetTarget(out var self)) return;
                    if (accepted) self.EnsureAcceptedInRcl(goalId, sec, nsec);
                    var response = ActionFrameDecoder.EncodeSendGoalResponse(accepted, sec, nsec);
                    var h = self.HandleSnapshot();
                    if (h == null) return;
                    RclTransportSession.TryIgnore(() => self._client.SendGoalResponse(h, requestId, response));
                }
                catch
                {
                    // Drop, like the wire path.
                }
            });
        }

        /// <summary>Called from the wait thread. The umbrella owns cancel semantics; this layer shuttles bytes.</summary>
        internal void HandleCancelRequest(byte[] data, byte[] requestId)
        {
            var handlers = _handlers;
            var target = new StrongReference<RclTransportActionServer>(this);
            Task.Run(async () =>
            {
                try
                {
                    var response = await handlers.OnCancelGoal(data).ConfigureAwait(false);
                    if (!target.TryGetTarget(out var self)) return;
                    var h = self.HandleSnapshot();
                    if (h == null) return;
                    RclTransportSession.TryIgnore(() => self._client.SendCancelResponse(h, requestId, response));
                }
                catch
                {
                }
            });
        }

        /// <summary>Called from the wait thread. Awaits the goal's terminal state and sends the GetResult response.</summary>
        internal void HandleResultRequest(byte[] data, byte[] requestId)
        {
            var handlers = _handlers;
            var target = new StrongReference<RclTransportActionServer>(this);
            Task.Run(async () =>
            {
                try
                {
                    var goalId = ActionFrameDecoder.DecodeGetResultRequest(data);
                    var ack = await handlers.OnGetResult(goalId).ConfigureAwait(false);
                    var response = ActionFrameDecoder.EncodeGetResultResponse(ack.Status, ack.ResultCDR);
                    if (!target.TryGetTarget(out var self)) return;
                    var h = self.HandleSnapshot();
                    if (h == null) return;
                    RclTransportSession.TryIgnore(() => self._client.SendResultResponse(h, requestId, response));
                }
                catch
                {
                }
            });
        }

        public void Close()
        {
            IRclActionServerHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            lock (_mirrorLock) _rclGoalStatus.Clear();
            // Blocks until any in-flight wait-thread callback has returned.
            if (h != null) _client.DestroyActionServer(h);
        }

        /// <summary>
        /// Publish a feedback frame for one goal (wire-path FeedbackMessage layout); the C bridge
        /// deserializes it into the typed wrapper and publishes through rcl_action.
        /// </summary>
        public void PublishFeedback(byte[] goalId, byte[] feedbackCDR)
        {
            var h = HandleSnapshot() ?? throw TransportException.PublisherClosed();
            var frame = ActionFrameDecoder.EncodeFeedbackMessage(goalId, feedbackCDR);
            _client.PublishActionFeedback(h, frame);
        }

        /// <summary>
        /// Publish a status snapshot. The status array on the wire comes from rcl_action's own goal
        /// tracking, so first mirror the snapshot into rcl's goal state machine: accept goals rcl has
        /// not seen, then replay the transitions from the last mirrored status to the snapshot status.
        /// A failed accept leaves no entry (retried next time), a partially-failed chain commits the
        /// last reached state, terminal mirrored states are absorbing. Goal-event failures are best
        /// effort; the publish itself reports errors.
        /// </summary>
        public void PublishStatus(IReadOnlyList<ActionStatusEntry> entries)
        {
            var h = HandleSnapshot() ?? throw TransportException.PublisherClosed();
            var anyNewlyTerminal = false;
            foreach (var entry in entries)
            {
                sbyte reached;
                lock (_mirrorLock)
                {
                    sbyte from;
                    if (_rclGoalStatus.TryGetValue(entry.Uuid, out var previous))
                    {
                        from = previous;
                    }
                    else
                    {
                        try
                        {
                            _client.AcceptGoal(h, entry.Uuid, entry.StampSec, entry.StampNanosec);
                        }
                        catch
                        {
                            continue; // leave absent so the next snapshot retries
                        }
                        _rclGoalStatus[entry.Uuid] = 1; // STATUS_ACCEPTED
                        from = 1;
                    }
                    if (IsTerminal(from) || entry.Status == from) continue;
                    var events = GoalEvents(from, entry.Status);
                    if (events.Count == 0) continue; // no legal chain (e.g. a regressive stale snapshot)
                    reached = from;
                    foreach (var ev in events)
                    {
                        try
                        {
                            _client.UpdateGoalState(h, entry.Uuid, ev);
                        }
                        catch
                        {
                            break;
                        }
                        reached = StatusAfter(ev);
                    }
                    if (reached != from) _rclGoalStatus[entry.Uuid] = reached;
                }
                // `from` is non-terminal here, so a terminal `reached` is newly terminal.
                if (IsTerminal(reached)) anyNewlyTerminal = true;
            }
            if (anyNewlyTerminal)
            {
                // Starts the result-timeout expiry clock for the terminal goals.
                RclTransportSession.TryIgnore(() => _client.NotifyGoalDone(h));
            }
            _client.PublishActionStatus(h);
        }

        // STATUS_SUCCEEDED = 4, STATUS_CANCELED = 5, STATUS_ABORTED = 6.
        private static bool IsTerminal(sbyte status) => status == 4 || status == 5 || status == 6;

        /// <summary>GoalStatus value rcl's state machine lands in after <paramref name="ev"/> succeeds.</summary>
        private static sbyte StatusAfter(RclGoalEvent ev)
        {
            switch (ev)
            {
                case RclGoalEvent.Execute: return 2; // STATUS_EXECUTING
                case RclGoalEvent.CancelGoal: return 3; // STATUS_CANCELING
                case RclGoalEvent.Succeed: return 4; // STATUS_SUCCEEDED
                case RclGoalEvent.Abort: return 6; // STATUS_ABORTED
                default: return 5; // Canceled → STATUS_CANCELED
            }
        }

        /// <summary>
        /// Event chain that drives rcl_action's goal state machine from <paramref name="from"/> to
        /// <paramref name="to"/> (GoalStatus values); multi-hop chains cover skipped snapshots.
        /// </summary>
        internal static IReadOnlyList<RclGoalEvent> GoalEvents(sbyte from, sbyte to)
        {
            switch ((from, to))
            {
                case (1, 2): return new[] { RclGoalEvent.Execute };
                case (1, 3): return new[] { RclGoalEvent.CancelGoal };
                case (1, 4): return new[] { RclGoalEvent.Execute, RclGoalEvent.Succeed };
                case (1, 5): return new[] { RclGoalEvent.CancelGoal, RclGoalEvent.Canceled };
                case (1, 6): return new[] { RclGoalEvent.Execute, RclGoalEvent.Abort };
                case (2, 3): return new[] { RclGoalEvent.CancelGoal };
                case (2, 4): return new[] { RclGoalEvent.Succeed };
                case (2, 5): return new[] { RclGoalEvent.CancelGoal, RclGoalEvent.Canceled };
                case (2, 6): return new[] { RclGoalEvent.Abort };
                case (3, 4): return new[] { RclGoalEvent.Succeed };
                case (3, 5): return new[] { RclGoalEvent.Canceled };
                case (3, 6): return new[] { RclGoalEvent.Abort };
                default: return Array.Empty<RclGoalEvent>();
            }
        }
    }

    // MARK: - RCL Transport Action Client

    /// <summary>
    /// Action client over rcl_action. Deviation from Swift (as in the Zenoh port): feedback and status
    /// samples are applied to the lock-based pending table synchronously on the wait thread, which
    /// keeps their arrival order without Swift's ordered event pump. The three response roles still
    /// hop to the thread pool before touching their correlation tables.
    /// </summary>
    internal sealed class RclTransportActionClient : ITransportActionClient
    {
        private readonly IRclClient _client;
        private IRclActionClientHandle? _handle;
        private readonly object _lock = new object();
        private bool _closed;

        // One correlation table per request role: rcl's sequence numbers are per underlying service client.
        private readonly RclPendingCallTable _goalPending = new RclPendingCallTable();
        private readonly RclPendingCallTable _cancelPending = new RclPendingCallTable();
        private readonly RclPendingCallTable _resultPending = new RclPendingCallTable();

        /// <summary>Per-goal feedback / status streams (shared type with the wire transports).</summary>
        internal readonly ActionPendingTable Pending = new ActionPendingTable();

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

        internal RclTransportActionClient(IRclClient client, string name)
        {
            _client = client;
            Name = name;
        }

        internal void AttachHandle(IRclActionClientHandle handle)
        {
            lock (_lock) _handle = handle;
        }

        private IRclActionClientHandle? HandleSnapshot()
        {
            lock (_lock) return _closed ? null : _handle;
        }

        /// <summary>
        /// rcl_action_server_is_available checks the whole action surface (three services + two
        /// topics); polled every 100 ms. <c>ActionServerUnavailable</c> at the deadline.
        /// </summary>
        public async Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed < timeout)
            {
                var h = HandleSnapshot();
                if (h != null && _client.ActionServerAvailable(h)) return;
                try
                {
                    await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                }
                cancellationToken.ThrowIfCancellationRequested();
            }
            throw TransportException.ActionServerUnavailable();
        }

        public async Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));

            // Register the per-goal streams before the request: the server may publish a status the
            // instant it accepts.
            var feedback = new AsyncQueue<byte[]>();
            var status = new AsyncQueue<ActionStatusUpdate>();
            Pending.RegisterStreams(goalId, feedback, status);

            var h = HandleSnapshot();
            if (h == null)
            {
                Pending.Cancel(goalId);
                throw TransportException.SessionClosed();
            }

            var frame = ActionFrameDecoder.EncodeSendGoalRequest(goalId, goalCDR);
            var rclClient = _client;
            (bool Accepted, int StampSec, uint StampNanosec) resp;
            try
            {
                var replyCDR = await RclCorrelatedReply.AwaitAsync(_goalPending, acceptanceTimeout,
                    () => rclClient.SendGoalRequest(h, frame), cancellationToken).ConfigureAwait(false);
                resp = ActionFrameDecoder.DecodeSendGoalResponse(replyCDR);
            }
            catch
            {
                // Timeout / cancel / send failure / close / bad reply: the caller never got a handle.
                Pending.Cancel(goalId);
                throw;
            }
            if (!resp.Accepted) Pending.Cancel(goalId);
            return new SendGoalAck(resp.Accepted, resp.StampSec, resp.StampNanosec, feedback, status);
        }

        public async Task<GetResultAck> GetResultAsync(byte[] goalId, TimeSpan timeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));
            var h = HandleSnapshot() ?? throw TransportException.SessionClosed();
            var frame = ActionFrameDecoder.EncodeGetResultRequest(goalId);
            var rclClient = _client;
            var replyCDR = await RclCorrelatedReply.AwaitAsync(_resultPending, timeout,
                () => rclClient.SendResultRequest(h, frame), cancellationToken).ConfigureAwait(false);
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(replyCDR);
            // The result is delivered: later feedback / status samples for this goal are stale.
            Pending.Cancel(goalId);
            return new GetResultAck(status, resultCDR);
        }

        public async Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var h = HandleSnapshot() ?? throw TransportException.SessionClosed();
            var frame = ActionFrameDecoder.EncodeCancelGoalRequest(goalId, beforeStampSec, beforeStampNanosec);
            var rclClient = _client;
            var replyCDR = await RclCorrelatedReply.AwaitAsync(_cancelPending, timeout,
                () => rclClient.SendCancelRequest(h, frame), cancellationToken).ConfigureAwait(false);
            return ActionFrameDecoder.DecodeCancelGoalResponse(replyCDR);
        }

        public void Close()
        {
            IRclActionClientHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            // Resume every parked request once with SessionClosed, then finish the per-goal streams.
            _goalPending.FailAll(TransportException.SessionClosed());
            _cancelPending.FailAll(TransportException.SessionClosed());
            _resultPending.FailAll(TransportException.SessionClosed());
            Pending.FinishAll();
            // Blocks until any in-flight wait-thread callback has returned.
            if (h != null) _client.DestroyActionClient(h);
        }

        // MARK: Wait-thread callbacks

        internal void HandleGoalResponse(long sequenceNumber, byte[] data)
        {
            var table = _goalPending;
            Task.Run(() => table.Resolve(sequenceNumber, data, null));
        }

        internal void HandleCancelResponse(long sequenceNumber, byte[] data)
        {
            var table = _cancelPending;
            Task.Run(() => table.Resolve(sequenceNumber, data, null));
        }

        internal void HandleResultResponse(long sequenceNumber, byte[] data)
        {
            var table = _resultPending;
            Task.Run(() => table.Resolve(sequenceNumber, data, null));
        }

        internal void HandleFeedback(byte[] data)
        {
            (byte[] GoalId, byte[] FeedbackCDR) decoded;
            try
            {
                decoded = ActionFrameDecoder.DecodeFeedbackMessage(data);
            }
            catch
            {
                return;
            }
            Pending.YieldFeedback(decoded.GoalId, decoded.FeedbackCDR);
        }

        internal void HandleStatus(IReadOnlyList<RclGoalStatusRecord> records)
        {
            foreach (var record in records) Pending.YieldStatus(record.GoalId, record.Status);
        }
    }
}
