// Port of swift-ros2 Sources/SwiftROS2Transport/TransportActionTypes.swift
// Transport-layer protocols and supporting types for ROS 2 Actions. The transport surface is
// raw CDR; typed encode / decode lives one layer up.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    // MARK: - Ack structs

    /// <summary>One status update for a goal (raw <c>int8</c> <c>GoalStatus.STATUS_*</c>).</summary>
    internal readonly struct ActionStatusUpdate : IEquatable<ActionStatusUpdate>
    {
        public sbyte Status { get; }

        public ActionStatusUpdate(sbyte status) => Status = status;

        public bool Equals(ActionStatusUpdate other) => Status == other.Status;
        public override bool Equals(object? obj) => obj is ActionStatusUpdate o && Equals(o);
        public override int GetHashCode() => Status;
    }

    /// <summary>
    /// Result of a successful <c>SendGoalAsync</c>: the accept/reject decision, the acceptance stamp,
    /// and the raw-CDR feedback and status streams. On reject both streams are already completed.
    /// </summary>
    internal sealed class SendGoalAck
    {
        public bool Accepted { get; }
        public int StampSec { get; }
        public uint StampNanosec { get; }
        public AsyncQueue<byte[]> Feedback { get; }
        public AsyncQueue<ActionStatusUpdate> Status { get; }

        public SendGoalAck(bool accepted, int stampSec, uint stampNanosec, AsyncQueue<byte[]> feedback,
            AsyncQueue<ActionStatusUpdate> status)
        {
            Accepted = accepted;
            StampSec = stampSec;
            StampNanosec = stampNanosec;
            Feedback = feedback;
            Status = status;
        }
    }

    /// <summary>
    /// Result of a <c>GetResultAsync</c> call: the terminal status and the whole GetResult response
    /// <c>[header | int8 status | result]</c> (see Swift's documentation of <c>GetResultAck</c>).
    /// </summary>
    internal sealed class GetResultAck
    {
        public sbyte Status { get; }
        public byte[] ResultCDR { get; }

        public GetResultAck(sbyte status, byte[] resultCDR)
        {
            Status = status;
            ResultCDR = resultCDR;
        }
    }

    /// <summary>Result of a <c>CancelGoalAsync</c> call.</summary>
    internal sealed class CancelGoalAck
    {
        /// <summary>16-byte UUID + acceptance stamp (matches <c>action_msgs/GoalInfo</c>).</summary>
        internal readonly struct GoalEntry
        {
            public byte[] Uuid { get; }
            public int StampSec { get; }
            public uint StampNanosec { get; }

            public GoalEntry(byte[] uuid, int stampSec, uint stampNanosec)
            {
                Uuid = uuid;
                StampSec = stampSec;
                StampNanosec = stampNanosec;
            }
        }

        public sbyte ReturnCode { get; }
        public IReadOnlyList<GoalEntry> GoalsCanceling { get; }

        public CancelGoalAck(sbyte returnCode, IReadOnlyList<GoalEntry> goalsCanceling)
        {
            ReturnCode = returnCode;
            GoalsCanceling = goalsCanceling;
        }
    }

    // MARK: - Per-action role hashes

    /// <summary>
    /// Per-role type-hash bag the transport needs to construct wire codecs. Null means
    /// <c>TypeHashNotSupported</c> (Humble) or "omit the segment" (Jazzy+).
    /// </summary>
    internal sealed class ActionRoleTypeHashes : IEquatable<ActionRoleTypeHashes>
    {
        public string? SendGoalRequest { get; }
        public string? SendGoalResponse { get; }
        public string? CancelGoalRequest { get; }
        public string? CancelGoalResponse { get; }
        public string? GetResultRequest { get; }
        public string? GetResultResponse { get; }
        public string? FeedbackMessage { get; }
        public string? StatusArray { get; }

        /// <summary>Hash of the <c>&lt;Action&gt;_SendGoal</c> service type (rmw_zenoh_cpp keys <c>send_goal</c> with it).</summary>
        public string? SendGoalService { get; }

        /// <summary>Hash of the <c>action_msgs/srv/CancelGoal</c> service type.</summary>
        public string? CancelGoalService { get; }

        /// <summary>Hash of the <c>&lt;Action&gt;_GetResult</c> service type.</summary>
        public string? GetResultService { get; }

        public ActionRoleTypeHashes(
            string? sendGoalRequest, string? sendGoalResponse,
            string? cancelGoalRequest, string? cancelGoalResponse,
            string? getResultRequest, string? getResultResponse,
            string? feedbackMessage, string? statusArray,
            string? sendGoalService = null, string? cancelGoalService = null, string? getResultService = null)
        {
            SendGoalRequest = sendGoalRequest;
            SendGoalResponse = sendGoalResponse;
            CancelGoalRequest = cancelGoalRequest;
            CancelGoalResponse = cancelGoalResponse;
            GetResultRequest = getResultRequest;
            GetResultResponse = getResultResponse;
            FeedbackMessage = feedbackMessage;
            StatusArray = statusArray;
            SendGoalService = sendGoalService;
            CancelGoalService = cancelGoalService;
            GetResultService = getResultService;
        }

        private object?[] Fields => new object?[]
        {
            SendGoalRequest, SendGoalResponse, CancelGoalRequest, CancelGoalResponse, GetResultRequest,
            GetResultResponse, FeedbackMessage, StatusArray, SendGoalService, CancelGoalService, GetResultService,
        };

        public bool Equals(ActionRoleTypeHashes? other) => other != null && Fields.SequenceEqual(other.Fields);
        public override bool Equals(object? obj) => Equals(obj as ActionRoleTypeHashes);
        public override int GetHashCode() => (SendGoalRequest ?? "").GetHashCode() ^ (FeedbackMessage ?? "").GetHashCode();
    }

    // MARK: - Server-side handler

    /// <summary>Raw-CDR server-side handler bag the transport dispatches each role to.</summary>
    internal sealed class TransportActionServerHandlers
    {
        /// <summary>
        /// Called for each <c>_action/send_goal</c> request with the 16-byte goal id and the goal CDR
        /// (with a leading encapsulation header). Returns (accepted, stampSec, stampNanosec).
        /// Throw to make the server reply with a transport-level error.
        /// </summary>
        public Func<byte[], byte[], Task<(bool Accepted, int StampSec, uint StampNanosec)>> OnSendGoal { get; }

        /// <summary>Called for each <c>_action/cancel_goal</c> request; returns the response CDR.</summary>
        public Func<byte[], Task<byte[]>> OnCancelGoal { get; }

        /// <summary>Called for each <c>_action/get_result</c> request; awaits the goal's terminal state.</summary>
        public Func<byte[], Task<GetResultAck>> OnGetResult { get; }

        public TransportActionServerHandlers(
            Func<byte[], byte[], Task<(bool Accepted, int StampSec, uint StampNanosec)>> onSendGoal,
            Func<byte[], Task<byte[]>> onCancelGoal,
            Func<byte[], Task<GetResultAck>> onGetResult)
        {
            OnSendGoal = onSendGoal;
            OnCancelGoal = onCancelGoal;
            OnGetResult = onGetResult;
        }
    }

    // MARK: - Server / Client protocols

    /// <summary>Active action-server handle; owns the entities of all 5 wire-level roles.</summary>
    internal interface ITransportActionServer
    {
        string Name { get; }
        bool IsActive { get; }

        /// <summary>Publish one feedback frame for <paramref name="goalId"/> (CDR with or without header).</summary>
        void PublishFeedback(byte[] goalId, byte[] feedbackCDR);

        /// <summary>Publish the status array: one entry per goal the server tracks.</summary>
        void PublishStatus(IReadOnlyList<ActionStatusEntry> entries);

        void Close();
    }

    /// <summary>Active action-client handle.</summary>
    internal interface ITransportActionClient
    {
        string Name { get; }
        bool IsActive { get; }

        /// <summary>Wait until the server is observable; throws <c>ActionServerUnavailable</c> on timeout.</summary>
        Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default);

        /// <summary>Send a goal (16-byte goal id, CDR-encapsulated goal).</summary>
        Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default);

        /// <summary>Block until the result is available or <paramref name="timeout"/> fires.</summary>
        Task<GetResultAck> GetResultAsync(byte[] goalId, TimeSpan timeout, CancellationToken cancellationToken = default);

        /// <summary>
        /// Cancel one goal, all goals before a stamp, or both. Null goal id cancels by stamp only;
        /// null stamp cancels a single goal; both null cancel every active goal.
        /// </summary>
        Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default);

        void Close();
    }

    // MARK: - ActionStatusEntry

    /// <summary>One status array entry on the wire: uuid (16 bytes) + acceptance stamp + status byte.</summary>
    internal sealed class ActionStatusEntry : IEquatable<ActionStatusEntry>
    {
        public byte[] Uuid { get; }
        public int StampSec { get; }
        public uint StampNanosec { get; }
        public sbyte Status { get; }

        public ActionStatusEntry(byte[] uuid, int stampSec, uint stampNanosec, sbyte status)
        {
            Uuid = uuid;
            StampSec = stampSec;
            StampNanosec = stampNanosec;
            Status = status;
        }

        public bool Equals(ActionStatusEntry? o) => o != null && Uuid.AsSpanEquals(o.Uuid) && StampSec == o.StampSec
            && StampNanosec == o.StampNanosec && Status == o.Status;

        public override bool Equals(object? obj) => Equals(obj as ActionStatusEntry);
        public override int GetHashCode() => ByteArrayComparer.Instance.GetHashCode(Uuid) ^ Status;
    }

    // MARK: - ActionPendingTable

    /// <summary>
    /// Per-action-client table of the per-goal feedback and status streams. On terminal status
    /// (4 / 5 / 6 = succeeded / canceled / aborted) both streams finish and the goal is dropped.
    /// Thread-safe (Swift actor → lock).
    /// </summary>
    internal sealed class ActionPendingTable
    {
        private sealed class Entry
        {
            public readonly AsyncQueue<byte[]> Feedback;
            public readonly AsyncQueue<ActionStatusUpdate> Status;

            public Entry(AsyncQueue<byte[]> feedback, AsyncQueue<ActionStatusUpdate> status)
            {
                Feedback = feedback;
                Status = status;
            }
        }

        private readonly object _lock = new object();
        private readonly Dictionary<byte[], Entry> _pending = new Dictionary<byte[], Entry>(ByteArrayComparer.Instance);

        /// <summary>Register the per-goal streams for an accepted goal. Replaces any existing slots.</summary>
        public void RegisterStreams(byte[] goalId, AsyncQueue<byte[]> feedback, AsyncQueue<ActionStatusUpdate> status)
        {
            lock (_lock) _pending[goalId] = new Entry(feedback, status);
        }

        /// <summary>Yield one feedback frame. Returns false if the goal is unknown.</summary>
        public bool YieldFeedback(byte[] goalId, byte[] cdr)
        {
            Entry? entry;
            lock (_lock)
            {
                if (!_pending.TryGetValue(goalId, out entry)) return false;
                entry.Feedback.TryWrite(cdr);
            }
            return true;
        }

        /// <summary>Yield one status update; a terminal status finishes and drops the goal.</summary>
        public bool YieldStatus(byte[] goalId, sbyte status)
        {
            lock (_lock)
            {
                if (!_pending.TryGetValue(goalId, out var entry)) return false;
                entry.Status.TryWrite(new ActionStatusUpdate(status));
                if (IsTerminal(status))
                {
                    entry.Feedback.Complete();
                    entry.Status.Complete();
                    _pending.Remove(goalId);
                }
                return true;
            }
        }

        /// <summary>Finish a single goal's streams and drop it. Returns true if it was known.</summary>
        public bool Cancel(byte[] goalId)
        {
            lock (_lock)
            {
                if (!_pending.TryGetValue(goalId, out var entry)) return false;
                _pending.Remove(goalId);
                entry.Feedback.Complete();
                entry.Status.Complete();
                return true;
            }
        }

        /// <summary>Finish the streams of every in-flight goal. Used during close.</summary>
        public void FinishAll()
        {
            List<Entry> snapshot;
            lock (_lock)
            {
                snapshot = _pending.Values.ToList();
                _pending.Clear();
            }
            foreach (var entry in snapshot)
            {
                entry.Feedback.Complete();
                entry.Status.Complete();
            }
        }

        /// <summary>Number of currently-tracked goals (tests).</summary>
        public int Count
        {
            get { lock (_lock) return _pending.Count; }
        }

        // STATUS_SUCCEEDED = 4, STATUS_CANCELED = 5, STATUS_ABORTED = 6.
        private static bool IsTerminal(sbyte status) => status == 4 || status == 5 || status == 6;
    }
}
