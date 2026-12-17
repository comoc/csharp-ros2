// Port of swift-ros2 Sources/SwiftROS2/ActionTypes.swift
// Public enums for the ROS 2 Actions API.

using System;
using System.Collections.Generic;

namespace CSharpROS2
{
    /// <summary>Server-side decision for <see cref="IActionServerHandler{TGoal,TResult,TFeedback}.HandleGoalAsync"/>.</summary>
    public enum GoalResponse
    {
        Accept,
        Reject,
    }

    /// <summary>Server-side decision for <see cref="IActionServerHandler{TGoal,TResult,TFeedback}.HandleCancelAsync"/>.</summary>
    public enum CancelResponse
    {
        Accept,
        Reject,
    }

    /// <summary>
    /// <c>action_msgs/msg/GoalStatus</c> raw values exposed to user code (named to avoid colliding with
    /// the wire-level <c>ActionMsgs.Msg.GoalStatus</c>).
    /// </summary>
    public enum ActionGoalStatus : sbyte
    {
        Unknown = 0,
        Accepted = 1,
        Executing = 2,
        Canceling = 3,
        Succeeded = 4,
        Canceled = 5,
        Aborted = 6,
    }

    public static class ActionGoalStatusExtensions
    {
        /// <summary>Every case, in raw-value order.</summary>
        public static readonly ActionGoalStatus[] AllCases =
        {
            ActionGoalStatus.Unknown, ActionGoalStatus.Accepted, ActionGoalStatus.Executing, ActionGoalStatus.Canceling,
            ActionGoalStatus.Succeeded, ActionGoalStatus.Canceled, ActionGoalStatus.Aborted,
        };

        /// <summary>
        /// Whether this is a terminal state: the goal is finished and the per-goal feedback / status
        /// streams close after this value.
        /// </summary>
        public static bool IsTerminal(this ActionGoalStatus status) =>
            status == ActionGoalStatus.Succeeded || status == ActionGoalStatus.Canceled || status == ActionGoalStatus.Aborted;

        /// <summary>The status for a raw value, or null for one the enum does not define (Swift <c>init(rawValue:)</c>).</summary>
        public static ActionGoalStatus? FromRawValue(sbyte raw) =>
            raw >= 0 && raw <= 6 ? (ActionGoalStatus)raw : (ActionGoalStatus?)null;
    }

    /// <summary>
    /// Result of awaiting an action goal's terminal state (<see cref="ActionGoalHandle{TGoal,TResult,TFeedback}.ResultAsync"/>).
    /// It carries the result of a succeeded goal only; to read the result a server sent with a canceled or
    /// aborted goal, await <see cref="ActionGoalHandle{TGoal,TResult,TFeedback}.WrappedResultAsync"/> instead.
    /// </summary>
    public sealed class ActionResult<TResult> : IEquatable<ActionResult<TResult>>
    {
        /// <summary><see cref="ActionGoalStatus.Succeeded"/>, <see cref="ActionGoalStatus.Aborted"/> or <see cref="ActionGoalStatus.Canceled"/>.</summary>
        public ActionGoalStatus Status { get; }

        /// <summary>The result of a succeeded goal; default for the other statuses.</summary>
        public TResult Result { get; }

        /// <summary>The reason of an aborted goal (always null for now, as in Swift).</summary>
        public string? AbortReason { get; }

        private ActionResult(ActionGoalStatus status, TResult result, string? abortReason)
        {
            Status = status;
            Result = result;
            AbortReason = abortReason;
        }

        public static ActionResult<TResult> Succeeded(TResult result) =>
            new ActionResult<TResult>(ActionGoalStatus.Succeeded, result, null);

        public static ActionResult<TResult> Aborted(string? reason = null) =>
            new ActionResult<TResult>(ActionGoalStatus.Aborted, default!, reason);

        public static ActionResult<TResult> Canceled() =>
            new ActionResult<TResult>(ActionGoalStatus.Canceled, default!, null);

        public bool IsSucceeded => Status == ActionGoalStatus.Succeeded;

        public bool Equals(ActionResult<TResult>? other) => other != null && Status == other.Status
            && EqualityComparer<TResult>.Default.Equals(Result, other.Result) && AbortReason == other.AbortReason;

        public override bool Equals(object? obj) => Equals(obj as ActionResult<TResult>);
        public override int GetHashCode() => (int)Status;
        public override string ToString() => Status == ActionGoalStatus.Succeeded ? $"Succeeded({Result})" : Status.ToString();
    }

    /// <summary>
    /// The terminal status of an action goal and the result the server sent with it, for every terminal
    /// status (rclcpp_action's <c>WrappedResult</c>). A server that sets no result for a canceled or
    /// aborted goal sends a default one, so <see cref="Result"/> is then that default value, not null.
    /// </summary>
    public sealed class ActionWrappedResult<TResult> : IEquatable<ActionWrappedResult<TResult>>
    {
        /// <summary>The terminal status: succeeded, canceled or aborted.</summary>
        public ActionGoalStatus Status { get; }

        /// <summary>
        /// The result the server sent with the terminal status. Never null when <see cref="Status"/> is
        /// succeeded. For a canceled or aborted goal it is null when the reply carries no result that decodes.
        /// </summary>
        public TResult? Result { get; }

        /// <summary>The same terminal state as an <see cref="ActionResult{TResult}"/> (result dropped unless succeeded).</summary>
        public ActionResult<TResult> ActionResult { get; }

        /// <summary>A succeeded goal and its result.</summary>
        internal static ActionWrappedResult<TResult> Succeeded(TResult result) =>
            new ActionWrappedResult<TResult>(ActionGoalStatus.Succeeded, result, ActionResult<TResult>.Succeeded(result));

        /// <summary>A canceled or aborted goal and the result its reply carried, if it decoded.</summary>
        internal static ActionWrappedResult<TResult> Unsuccessful(ActionGoalStatus status, TResult? result)
        {
            if (status != ActionGoalStatus.Canceled && status != ActionGoalStatus.Aborted)
                throw new ArgumentException($"not an unsuccessful terminal status: {status}", nameof(status));
            return new ActionWrappedResult<TResult>(status, result,
                status == ActionGoalStatus.Canceled ? ActionResult<TResult>.Canceled() : ActionResult<TResult>.Aborted());
        }

        private ActionWrappedResult(ActionGoalStatus status, TResult? result, ActionResult<TResult> actionResult)
        {
            Status = status;
            Result = result;
            ActionResult = actionResult;
        }

        /// <summary>Equal when the statuses and results are.</summary>
        public bool Equals(ActionWrappedResult<TResult>? other) => other != null && Status == other.Status
            && EqualityComparer<TResult?>.Default.Equals(Result, other.Result);

        public override bool Equals(object? obj) => Equals(obj as ActionWrappedResult<TResult>);
        public override int GetHashCode() => (int)Status;
        public override string ToString() => $"ActionWrappedResult({Status}, {Result})";
    }

    /// <summary>The cases of Swift's <c>CancelRejection</c>.</summary>
    public enum CancelRejectionKind
    {
        /// <summary>The server declined the request (<c>ERROR_REJECTED</c>, return code 1).</summary>
        Rejected,
        /// <summary>The server does not know the goal id (<c>ERROR_UNKNOWN_GOAL_ID</c>, return code 2).</summary>
        UnknownGoal,
        /// <summary>The goal had already reached a terminal state (<c>ERROR_GOAL_TERMINATED</c>, return code 3).</summary>
        GoalTerminated,
        /// <summary>A non-zero return code that <c>action_msgs/srv/CancelGoal</c> does not define.</summary>
        Unknown,
    }

    /// <summary>Why a server refused to cancel a goal (carried by <see cref="ActionErrorKind.CancelRejected"/>).</summary>
    public readonly struct CancelRejection : IEquatable<CancelRejection>
    {
        public CancelRejectionKind Kind { get; }

        /// <summary>The <c>action_msgs/srv/CancelGoal</c> return code.</summary>
        public sbyte ReturnCode { get; }

        /// <summary>The reason for a non-zero return code (0 is <c>ERROR_NONE</c>, which callers check first).</summary>
        public CancelRejection(sbyte returnCode)
        {
            ReturnCode = returnCode;
            switch (returnCode)
            {
                case 1: Kind = CancelRejectionKind.Rejected; break;
                case 2: Kind = CancelRejectionKind.UnknownGoal; break;
                case 3: Kind = CancelRejectionKind.GoalTerminated; break;
                default: Kind = CancelRejectionKind.Unknown; break;
            }
        }

        /// <summary>A short, human-readable description of the reason.</summary>
        public string Message
        {
            get
            {
                switch (Kind)
                {
                    case CancelRejectionKind.Rejected: return "the server rejected the request";
                    case CancelRejectionKind.UnknownGoal: return "the server does not know the goal";
                    case CancelRejectionKind.GoalTerminated: return "the goal had already finished";
                    default: return $"unexpected return code {ReturnCode}";
                }
            }
        }

        public bool Equals(CancelRejection other) =>
            Kind == other.Kind && (Kind != CancelRejectionKind.Unknown || ReturnCode == other.ReturnCode);

        public override bool Equals(object? obj) => obj is CancelRejection o && Equals(o);
        public override int GetHashCode() => Kind == CancelRejectionKind.Unknown ? 100 + ReturnCode : (int)Kind;
        public static bool operator ==(CancelRejection a, CancelRejection b) => a.Equals(b);
        public static bool operator !=(CancelRejection a, CancelRejection b) => !a.Equals(b);
        public override string ToString() => Kind == CancelRejectionKind.Unknown ? $"Unknown({ReturnCode})" : Kind.ToString();
    }

    /// <summary>The cases of Swift's <c>ActionError</c>.</summary>
    public enum ActionErrorKind
    {
        ActionServerUnavailable,
        GoalRejected,
        AcceptanceTimedOut,
        ResultTimedOut,
        /// <summary>The server answered a cancel request with a non-zero return code (<see cref="ActionException.CancelRejection"/>).</summary>
        CancelRejected,
        WrongSide,
        ClientClosed,
        ServerClosed,
        RequestEncodingFailed,
        ResponseDecodingFailed,
        /// <summary>An underlying error (<see cref="Exception.InnerException"/>).</summary>
        Mapping,
    }

    /// <summary>Errors thrown by the action API.</summary>
    public sealed class ActionException : Exception
    {
        public ActionErrorKind Kind { get; }

        /// <summary>The reason of <see cref="ActionErrorKind.CancelRejected"/>, else null.</summary>
        public CancelRejection? CancelRejection { get; }

        /// <summary>The message of the encoding / decoding kinds, else null.</summary>
        public string? Detail { get; }

        private ActionException(ActionErrorKind kind, string message, string? detail = null,
            CancelRejection? rejection = null, Exception? inner = null) : base(message, inner)
        {
            Kind = kind;
            Detail = detail;
            CancelRejection = rejection;
        }

        public static ActionException ActionServerUnavailable() =>
            new ActionException(ActionErrorKind.ActionServerUnavailable, "Action server is not reachable");

        public static ActionException GoalRejected() =>
            new ActionException(ActionErrorKind.GoalRejected, "Action goal was rejected by the server");

        public static ActionException AcceptanceTimedOut() =>
            new ActionException(ActionErrorKind.AcceptanceTimedOut, "Action goal acceptance timed out");

        public static ActionException ResultTimedOut() =>
            new ActionException(ActionErrorKind.ResultTimedOut, "Action goal result timed out");

        public static ActionException CancelRejected(CancelRejection reason) =>
            new ActionException(ActionErrorKind.CancelRejected, $"Action cancel request was rejected: {reason.Message}",
                rejection: reason);

        public static ActionException WrongSide() => new ActionException(ActionErrorKind.WrongSide,
            "Operation is not valid on this side (e.g. PublishFeedback called on a client-side handle)");

        public static ActionException ClientClosed() =>
            new ActionException(ActionErrorKind.ClientClosed, "Action client is closed");

        public static ActionException ServerClosed() =>
            new ActionException(ActionErrorKind.ServerClosed, "Action server is closed");

        public static ActionException RequestEncodingFailed(string m) =>
            new ActionException(ActionErrorKind.RequestEncodingFailed, $"Encoding failed: {m}", m);

        public static ActionException ResponseDecodingFailed(string m) =>
            new ActionException(ActionErrorKind.ResponseDecodingFailed, $"Decoding failed: {m}", m);

        public static ActionException Mapping(Exception e) =>
            new ActionException(ActionErrorKind.Mapping, $"Underlying error: {e.Message}", inner: e);
    }

    /// <summary>Goal ids: 16 RFC 4122 bytes on the wire, <see cref="Guid"/> in the API.</summary>
    internal static class ActionGoalIds
    {
        /// <summary>A goal id from the 16 bytes of an <c>action_msgs/GoalInfo</c> UUID.</summary>
        public static Guid FromBytes(byte[] b)
        {
            if (b.Length != 16) throw new ArgumentException("goal id must have 16 bytes", nameof(b));
            return new UniqueIdentifierMsgs.Msg.UUID { Uuid = b }.ToGuid();
        }

        /// <summary>The 16 bytes of this goal id, as <c>action_msgs/GoalInfo</c> carries them.</summary>
        public static byte[] ToBytes(Guid id) => UniqueIdentifierMsgs.Msg.UUID.FromGuid(id).Uuid;
    }
}
