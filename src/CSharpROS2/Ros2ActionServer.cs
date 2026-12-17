// Port of swift-ros2 Sources/SwiftROS2/ROS2ActionServer.swift
// Typed server wrapper around ITransportActionServer.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2
{
    /// <summary>Typed action server. Construct one with <see cref="Ros2Node.CreateActionServerAsync"/>. Thread-safe.</summary>
    public sealed class Ros2ActionServer<TGoal, TResult, TFeedback> : INodeEntity, IDisposable
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        private readonly ITransportActionServer _transport;
        private readonly IActionServerHandler<TGoal, TResult, TFeedback> _handler;
        private readonly Ros2Distro _distro;

        /// <summary>The action name.</summary>
        public string Name => _transport.Name;

        /// <summary>Whether the server is still active.</summary>
        public bool IsActive
        {
            get
            {
                lock (_stateLock) return !_closed && _transport.IsActive;
            }
        }

        // Per-goal state, tracked so cancel + status array publication can find it.
        private sealed class GoalEntry
        {
            public readonly ActionGoalHandle<TGoal, TResult, TFeedback> Handle;
            public readonly CancellationTokenSource Cancellation = new CancellationTokenSource();
            public ActionGoalStatus Status;
            public GetResultAck? ResultCache;
            /// <summary>When the goal reached a terminal status (stopwatch ticks); null while it is active.</summary>
            public long? FinishedAt;
            public readonly List<TaskCompletionSource<GetResultAck>> ResultWaiters = new List<TaskCompletionSource<GetResultAck>>();
            public readonly AsyncQueue<TFeedback> FbCont;
            public readonly AsyncQueue<ActionGoalStatus> StCont;

            public GoalEntry(ActionGoalHandle<TGoal, TResult, TFeedback> handle, ActionGoalStatus status,
                AsyncQueue<TFeedback> fbCont, AsyncQueue<ActionGoalStatus> stCont)
            {
                Handle = handle;
                Status = status;
                FbCont = fbCont;
                StCont = stCont;
            }
        }

        private readonly object _stateLock = new object();

        /// <summary>
        /// Held across building and sending a status snapshot, so snapshots go out in the order their states
        /// were read. Never taken while <see cref="_stateLock"/> is held.
        /// </summary>
        private readonly object _statusPublishLock = new object();

        private Dictionary<byte[], GoalEntry> _goals = new Dictionary<byte[], GoalEntry>(ByteArrayComparer.Instance);
        private bool _closed;

        /// <summary>
        /// How long a goal that reached a terminal status is kept, with its cached result, before it is
        /// removed. After that, GetResult answers it with STATUS_UNKNOWN and it leaves the status array.
        /// </summary>
        private readonly TimeSpan _resultTimeout;

        private static readonly Stopwatch s_clock = Stopwatch.StartNew();

        internal Ros2ActionServer(ITransportActionServer transport, IActionServerHandler<TGoal, TResult, TFeedback> handler,
            Ros2Distro distro, TimeSpan? resultTimeout = null)
        {
            _transport = transport;
            _handler = handler;
            _distro = distro;
            // rcl_action's default result_timeout on Humble; from Iron on it is 10 s.
            _resultTimeout = resultTimeout ?? TimeSpan.FromMinutes(15);
        }

        /// <summary>Cancel the server: closes the underlying transport handle and cancels every running goal.</summary>
        public void Cancel() => Close();

        /// <summary>Same as <see cref="Cancel"/>.</summary>
        public void Dispose() => Close();

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.ActionServer;

        void INodeEntity.CloseEntity() => Close();

        private void Close()
        {
            List<GoalEntry> snapshot;
            lock (_stateLock)
            {
                if (_closed) return;
                _closed = true;
                snapshot = _goals.Values.ToList();
                _goals.Clear();
            }
            foreach (var entry in snapshot)
            {
                entry.Cancellation.Cancel();
                foreach (var w in entry.ResultWaiters) w.TrySetException(ActionException.ServerClosed());
                entry.FbCont.Complete();
                entry.StCont.Complete();
            }
            try
            {
                _transport.Close();
            }
            catch
            {
                // Swift `try?`.
            }
        }

        // MARK: - Internal: handler bag plugged into the transport

        internal static TransportActionServerHandlers MakeHandlers(Ros2Distro distro,
            Func<Ros2ActionServer<TGoal, TResult, TFeedback>?> server)
        {
            return new TransportActionServerHandlers(
                onSendGoal: async (goalId, goalCDR) =>
                {
                    var s = server();
                    if (s == null) return (false, 0, 0u);
                    return await s.HandleSendGoalAsync(goalId, goalCDR).ConfigureAwait(false);
                },
                onCancelGoal: async reqCDR =>
                {
                    var s = server();
                    if (s == null)
                        return ActionFrameDecoder.EncodeCancelGoalResponse(CancelRejectedCode, Array.Empty<CancelGoalAck.GoalEntry>());
                    return await s.HandleCancelGoalAsync(reqCDR).ConfigureAwait(false);
                },
                onGetResult: async goalId =>
                {
                    var s = server();
                    if (s == null)
                    {
                        // The server is gone, so no handler can supply a result.
                        TResult? zero;
                        try
                        {
                            zero = ZeroValuedResult.Make<TResult>(distro);
                        }
                        catch
                        {
                            zero = default;
                        }
                        return ResultlessAck(ActionGoalStatus.Unknown, zero, distro);
                    }
                    return await s.HandleGetResultAsync(goalId).ConfigureAwait(false);
                });
        }

        private async Task<(bool, int, uint)> HandleSendGoalAsync(byte[] goalId, byte[] goalCDR)
        {
            TGoal typedGoal;
            try
            {
                var dec = new CdrDecoder(goalCDR, _distro);
                typedGoal = new TGoal();
                typedGoal.Decode(dec);
            }
            catch
            {
                return (false, 0, 0u);
            }
            var resp = await _handler.HandleGoalAsync(typedGoal).ConfigureAwait(false);
            if (resp != GoalResponse.Accept) return (false, 0, 0u);

            // Build the server-side handle.
            double secs = (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
            var stamp = new Time
            {
                Sec = (int)secs,
                Nanosec = (uint)((secs - Math.Truncate(secs)) * 1_000_000_000),
            };
            var fbStream = new AsyncQueue<TFeedback>();
            var stStream = new AsyncQueue<ActionGoalStatus>();
            var goalUuid = ActionGoalIds.FromBytes(goalId);
            var key = (byte[])goalId.Clone();
            // Server-side handles never call Result(); the provider throws WrongSide if anyone reaches for it.
            var handle = new ActionGoalHandle<TGoal, TResult, TFeedback>(
                ActionGoalHandle<TGoal, TResult, TFeedback>.Side.Server, goalUuid, stamp, fbStream, stStream, _distro,
                (_, __) => throw ActionException.WrongSide());
            var transportRef = _transport;
            var goalIdCopy = (byte[])goalId.Clone();
            handle.AttachPublishFeedback(cdr => transportRef.PublishFeedback(goalIdCopy, cdr));

            var entry = new GoalEntry(handle, ActionGoalStatus.Accepted, fbStream, stStream);

            // Insert the entry BEFORE starting the executing task, or the task could finish, find no entry,
            // and drop the status / result updates (GetResult would hang forever).
            lock (_stateLock) _goals[key] = entry;

            var token = entry.Cancellation.Token;
            _ = Task.Run(() => RunGoalAsync(key, entry, handle, token));

            // Eagerly publish the accepted status so a watching client sees it immediately.
            PublishStatusSnapshot();

            return (true, stamp.Sec, stamp.Nanosec);
        }

        private async Task RunGoalAsync(byte[] key, GoalEntry entry, ActionGoalHandle<TGoal, TResult, TFeedback> handle,
            CancellationToken token)
        {
            // A cancel request can win the race against this task's start; the goal then stays CANCELING.
            if (BeginExecuting(key)) entry.StCont.TryWrite(ActionGoalStatus.Executing);
            try
            {
                var result = await _handler.ExecuteAsync(handle, token).ConfigureAwait(false);
                var resultCDR = EncodeGetResultResponse(ActionGoalStatus.Succeeded, result, _distro);
                CacheResult(new GetResultAck((sbyte)ActionGoalStatus.Succeeded, resultCDR), key);
                TransitionStatus(ActionGoalStatus.Succeeded, key);
                entry.StCont.TryWrite(ActionGoalStatus.Succeeded);
            }
            catch (OperationCanceledException)
            {
                CacheResult(await ResultlessAckAsync(ActionGoalStatus.Canceled).ConfigureAwait(false), key);
                TransitionStatus(ActionGoalStatus.Canceled, key);
                entry.StCont.TryWrite(ActionGoalStatus.Canceled);
            }
            catch (Exception)
            {
                CacheResult(await ResultlessAckAsync(ActionGoalStatus.Aborted).ConfigureAwait(false), key);
                TransitionStatus(ActionGoalStatus.Aborted, key);
                entry.StCont.TryWrite(ActionGoalStatus.Aborted);
            }
            entry.FbCont.Complete();
            entry.StCont.Complete();
        }

        private async Task<byte[]> HandleCancelGoalAsync(byte[] requestCDR)
        {
            // Mirrors rcl_action_process_cancel_request. Only cancelable goals (ACCEPTED or EXECUTING) are
            // picked; goals that are already CANCELING or terminal are skipped.
            //   - goal_id != 0, stamp == 0 → exactly that goal: UNKNOWN_GOAL_ID if absent, GOAL_TERMINATED
            //     if not cancelable.
            //   - goal_id == 0, stamp == 0 → every cancelable goal.
            //   - goal_id == 0, stamp != 0 → every cancelable goal accepted at-or-before stamp.
            //   - both set                 → that goal AND every other accepted at-or-before stamp.
            // A sweep with nothing to cancel is ERROR_NONE with an empty list.
            byte[] id;
            int stampSec;
            uint stampNsec;
            try
            {
                (id, stampSec, stampNsec) = ActionFrameDecoder.DecodeCancelGoalRequest(requestCDR);
            }
            catch
            {
                return ActionFrameDecoder.EncodeCancelGoalResponse(CancelRejectedCode, Array.Empty<CancelGoalAck.GoalEntry>());
            }
            bool zeroId = id.All(b => b == 0);
            bool zeroStamp = stampSec == 0 && stampNsec == 0;

            var candidates = new List<KeyValuePair<byte[], GoalEntry>>();
            lock (_stateLock)
            {
                if (!zeroId && zeroStamp)
                {
                    if (!_goals.TryGetValue(id, out var entry))
                        return ActionFrameDecoder.EncodeCancelGoalResponse(CancelUnknownGoalIdCode, Array.Empty<CancelGoalAck.GoalEntry>());
                    if (!IsCancelable(entry.Status))
                        return ActionFrameDecoder.EncodeCancelGoalResponse(CancelGoalTerminatedCode, Array.Empty<CancelGoalAck.GoalEntry>());
                    candidates.Add(new KeyValuePair<byte[], GoalEntry>(id, entry));
                }
                else
                {
                    foreach (var kv in _goals)
                    {
                        var v = kv.Value;
                        if (!IsCancelable(v.Status)) continue;
                        bool matchesId = !zeroId && ByteArrayComparer.Instance.Equals(kv.Key, id);
                        bool matchesStamp = !zeroStamp
                            && (v.Handle.AcceptedAt.Sec < stampSec
                                || (v.Handle.AcceptedAt.Sec == stampSec && v.Handle.AcceptedAt.Nanosec <= stampNsec));
                        bool matchesAll = zeroId && zeroStamp;
                        if (matchesId || matchesStamp || matchesAll) candidates.Add(kv);
                    }
                }
            }

            if (candidates.Count == 0)
                return ActionFrameDecoder.EncodeCancelGoalResponse(CancelNoneCode, Array.Empty<CancelGoalAck.GoalEntry>());

            var canceling = new List<CancelGoalAck.GoalEntry>();
            foreach (var kv in candidates)
            {
                var key = kv.Key;
                var entry = kv.Value;
                var resp = await _handler.HandleCancelAsync(entry.Handle).ConfigureAwait(false);
                if (resp != CancelResponse.Accept) continue;
                // The goal may have finished while HandleCancelAsync ran; only a goal that is still
                // cancelable moves to CANCELING.
                if (!BeginCanceling(key)) continue;
                entry.Handle.SetCancelRequested(true);
                entry.StCont.TryWrite(ActionGoalStatus.Canceling);
                entry.Cancellation.Cancel();
                canceling.Add(new CancelGoalAck.GoalEntry((byte[])key.Clone(), entry.Handle.AcceptedAt.Sec,
                    entry.Handle.AcceptedAt.Nanosec));
            }
            // REJECTED: the handler declined every candidate.
            var code = canceling.Count == 0 ? CancelRejectedCode : CancelNoneCode;
            return ActionFrameDecoder.EncodeCancelGoalResponse(code, canceling);
        }

        // action_msgs/srv/CancelGoal return codes.
        private const sbyte CancelNoneCode = 0;
        private const sbyte CancelRejectedCode = 1;
        private const sbyte CancelUnknownGoalIdCode = 2;
        private const sbyte CancelGoalTerminatedCode = 3;

        /// <summary>Whether a CancelGoal request can move a goal in this state to CANCELING.</summary>
        private static bool IsCancelable(ActionGoalStatus status) =>
            status == ActionGoalStatus.Accepted || status == ActionGoalStatus.Executing;

        /// <summary>Moves an ACCEPTED goal to EXECUTING and publishes the status; false if a cancel moved it on.</summary>
        private bool BeginExecuting(byte[] key)
        {
            lock (_stateLock)
            {
                if (!_goals.TryGetValue(key, out var entry) || entry.Status != ActionGoalStatus.Accepted) return false;
                entry.Status = ActionGoalStatus.Executing;
            }
            PublishStatusSnapshot();
            return true;
        }

        /// <summary>Moves a still-cancelable goal to CANCELING and publishes the status.</summary>
        private bool BeginCanceling(byte[] key)
        {
            lock (_stateLock)
            {
                if (!_goals.TryGetValue(key, out var entry) || !IsCancelable(entry.Status)) return false;
                entry.Status = ActionGoalStatus.Canceling;
            }
            PublishStatusSnapshot();
            return true;
        }

        private async Task<GetResultAck> HandleGetResultAsync(byte[] goalId)
        {
            bool isClosed;
            GoalEntry? known;
            GetResultAck? cached;
            lock (_stateLock)
            {
                isClosed = _closed;
                _goals.TryGetValue(goalId, out known);
                cached = known?.ResultCache;
            }
            if (isClosed) throw ActionException.ServerClosed();
            if (cached != null) return cached;
            // rclcpp and rclpy answer a goal they do not track with STATUS_UNKNOWN and a default result.
            if (known == null) return await ResultlessAckAsync(ActionGoalStatus.Unknown).ConfigureAwait(false);

            var tcs = new TaskCompletionSource<GetResultAck>(TaskCreationOptions.RunContinuationsAsynchronously);
            lock (_stateLock)
            {
                if (_goals.TryGetValue(goalId, out var entry))
                {
                    if (entry.ResultCache != null) return entry.ResultCache;
                    entry.ResultWaiters.Add(tcs);
                }
                else
                {
                    // Closed between the lookup above and here.
                    throw ActionException.ServerClosed();
                }
            }
            return await tcs.Task.ConfigureAwait(false);
        }

        /// <summary>The response for a goal that ended without a result: the status and the handler's default result.</summary>
        private async Task<GetResultAck> ResultlessAckAsync(ActionGoalStatus status)
        {
            TResult? result;
            try
            {
                result = await _handler.DefaultResultAsync().ConfigureAwait(false);
            }
            catch
            {
                result = default;
            }
            return ResultlessAck(status, result, _distro);
        }

        /// <summary>
        /// A GetResult response for a goal without a result: the default result when there is one, else the
        /// status alone (empty <c>ResultCDR</c>; the transports then send the status only).
        /// </summary>
        internal static GetResultAck ResultlessAck(ActionGoalStatus status, TResult? result, Ros2Distro distro)
        {
            if (result != null)
            {
                try
                {
                    return new GetResultAck((sbyte)status, EncodeGetResultResponse(status, result, distro));
                }
                catch
                {
                    // Fall through to the status-only reply.
                }
            }
            return new GetResultAck((sbyte)status, Array.Empty<byte>());
        }

        /// <summary>
        /// Encodes the whole GetResult response, <c>[header | int8 status | result]</c>, in one pass: XCDR v1
        /// aligns the result's fields from the frame origin, after the status byte.
        /// </summary>
        internal static byte[] EncodeGetResultResponse(ActionGoalStatus status, TResult result, Ros2Distro distro)
        {
            var encoder = new CdrEncoder(distro);
            encoder.WriteEncapsulationHeader();
            encoder.WriteInt8((sbyte)status);
            result.Encode(encoder);
            return encoder.ToArray();
        }

        private void CacheResult(GetResultAck ack, byte[] key)
        {
            List<TaskCompletionSource<GetResultAck>> waiters;
            lock (_stateLock)
            {
                if (!_goals.TryGetValue(key, out var entry)) return;
                entry.ResultCache = ack;
                waiters = entry.ResultWaiters.ToList();
                entry.ResultWaiters.Clear();
            }
            foreach (var w in waiters) w.TrySetResult(ack);
        }

        private void TransitionStatus(ActionGoalStatus s, byte[] key)
        {
            lock (_stateLock)
            {
                if (_goals.TryGetValue(key, out var entry))
                {
                    entry.Status = s;
                    if (s.IsTerminal()) entry.FinishedAt = s_clock.ElapsedTicks;
                }
            }
            PublishStatusSnapshot();
        }

        /// <summary>
        /// Removes the goals that finished at least the result timeout ago. Called with the state lock held,
        /// after a status snapshot is read, so every terminal status is published at least once. Expiry is
        /// checked on each status change, not on a timer.
        /// </summary>
        private void PruneExpiredGoalsLocked()
        {
            long now = s_clock.ElapsedTicks;
            var kept = new Dictionary<byte[], GoalEntry>(ByteArrayComparer.Instance);
            foreach (var kv in _goals)
            {
                var entry = kv.Value;
                if (entry.FinishedAt == null || entry.ResultWaiters.Count > 0
                    || TimeSpan.FromSeconds((now - entry.FinishedAt.Value) / (double)Stopwatch.Frequency) < _resultTimeout)
                {
                    kept[kv.Key] = entry;
                }
            }
            _goals = kept;
        }

        private void PublishStatusSnapshot()
        {
            lock (_statusPublishLock)
            {
                List<ActionStatusEntry> snapshot;
                lock (_stateLock)
                {
                    snapshot = _goals.Select(kv => new ActionStatusEntry((byte[])kv.Key.Clone(),
                        kv.Value.Handle.AcceptedAt.Sec, kv.Value.Handle.AcceptedAt.Nanosec, (sbyte)kv.Value.Status)).ToList();
                    PruneExpiredGoalsLocked();
                }
                try
                {
                    _transport.PublishStatus(snapshot);
                }
                catch
                {
                    // Swift `try?`.
                }
            }
        }
    }
}
