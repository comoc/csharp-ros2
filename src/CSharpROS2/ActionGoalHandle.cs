// Port of swift-ros2 Sources/SwiftROS2/ActionGoalHandle.swift
// Typed per-goal handle, shared between server and client sides.

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;

namespace CSharpROS2
{
    /// <summary>
    /// Handle for a single in-flight ROS 2 action goal. Created by
    /// <see cref="Ros2ActionClient{TGoal,TResult,TFeedback}.SendGoalAsync"/> (client side) or by the accept path of
    /// <see cref="Ros2ActionServer{TGoal,TResult,TFeedback}"/> (server side). Calling
    /// <see cref="PublishFeedbackAsync"/> on a client-side handle, or <see cref="ResultAsync"/> /
    /// <see cref="WrappedResultAsync"/> / <see cref="CancelAsync"/> on a server-side handle, throws
    /// <see cref="ActionErrorKind.WrongSide"/>. Thread-safe.
    /// </summary>
    public sealed class ActionGoalHandle<TGoal, TResult, TFeedback>
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        internal enum Side
        {
            Server,
            Client,
        }

        /// <summary>The goal id.</summary>
        public Guid GoalId { get; }

        /// <summary>When the server accepted the goal.</summary>
        public Time AcceptedAt { get; }

        /// <summary>
        /// Per-goal feedback stream: one decoded feedback per <c>_action/feedback</c> arrival for this goal.
        /// Finishes on terminal status. Enumerate it once.
        /// </summary>
        public IAsyncEnumerable<TFeedback> Feedback { get; }

        /// <summary>Per-goal status updates. Finishes on terminal status. Enumerate it once.</summary>
        public IAsyncEnumerable<ActionGoalStatus> StatusUpdates { get; }

        private readonly Side _side;
        private readonly Func<TimeSpan?, CancellationToken, Task<ActionWrappedResult<TResult>>> _wrappedResultProvider;

        private readonly object _stateLock = new object();
        private bool _isCancelRequested;
        private Action<byte[]>? _publishFeedback;
        private Func<TimeSpan, CancellationToken, Task>? _cancelClosure;
        private readonly Ros2Distro _distro;

        internal ActionGoalHandle(
            Side side,
            Guid goalId,
            Time acceptedAt,
            IAsyncEnumerable<TFeedback> feedbackStream,
            IAsyncEnumerable<ActionGoalStatus> statusStream,
            Ros2Distro distro,
            Func<TimeSpan?, CancellationToken, Task<ActionWrappedResult<TResult>>> wrappedResultProvider)
        {
            _side = side;
            GoalId = goalId;
            AcceptedAt = acceptedAt;
            Feedback = feedbackStream;
            StatusUpdates = statusStream;
            _distro = distro;
            _wrappedResultProvider = wrappedResultProvider;
        }

        /// <summary>Server-side: install the closure that sends feedback CDR over the wire.</summary>
        internal void AttachPublishFeedback(Action<byte[]> fn)
        {
            lock (_stateLock) _publishFeedback = fn;
        }

        /// <summary>Client-side: install the closure that issues a <c>cancel_goal</c> request.</summary>
        internal void AttachCancelClosure(Func<TimeSpan, CancellationToken, Task> c)
        {
            lock (_stateLock) _cancelClosure = c;
        }

        /// <summary>
        /// Server-side: whether the client requested cancellation and the handler accepted it. The
        /// executing goal's cancellation token is cancelled at the same time.
        /// </summary>
        public bool IsCancelRequested
        {
            get
            {
                lock (_stateLock) return _isCancelRequested;
            }
        }

        internal void SetCancelRequested(bool value)
        {
            lock (_stateLock) _isCancelRequested = value;
        }

        /// <summary>Server-side: publish a typed feedback message for this goal.</summary>
        public Task PublishFeedbackAsync(TFeedback feedback)
        {
            if (_side != Side.Server) throw ActionException.WrongSide();
            var encoder = new CdrEncoder(_distro);
            encoder.WriteEncapsulationHeader();
            try
            {
                feedback.Encode(encoder);
            }
            catch (Exception e)
            {
                throw ActionException.RequestEncodingFailed(e.Message);
            }
            var cdr = encoder.ToArray();
            Action<byte[]>? publisher;
            lock (_stateLock) publisher = _publishFeedback;
            if (publisher == null) throw ActionException.ServerClosed();
            try
            {
                publisher(cdr);
            }
            catch (Exception e)
            {
                throw ActionException.Mapping(e);
            }
            return Task.CompletedTask;
        }

        /// <summary>
        /// Client-side: wait for the goal's terminal state and decoded result. <paramref name="timeout"/>
        /// null waits forever. The result of a canceled or aborted goal is not returned; await
        /// <see cref="WrappedResultAsync"/> to read it.
        /// </summary>
        public async Task<ActionResult<TResult>> ResultAsync(TimeSpan? timeout = null,
            CancellationToken cancellationToken = default)
        {
            var wrapped = await WrappedResultAsync(timeout, cancellationToken).ConfigureAwait(false);
            return wrapped.ActionResult;
        }

        /// <summary>
        /// Client-side: wait for the goal's terminal state and the result the server sent with it, for every
        /// terminal status. Throws <see cref="ActionErrorKind.ResultTimedOut"/> when <paramref name="timeout"/>
        /// passes first, <see cref="ActionErrorKind.ResponseDecodingFailed"/> when a succeeded goal's result
        /// cannot be decoded, and <see cref="ActionErrorKind.Mapping"/> for a transport failure or a reply
        /// whose status is not terminal.
        /// </summary>
        public Task<ActionWrappedResult<TResult>> WrappedResultAsync(TimeSpan? timeout = null,
            CancellationToken cancellationToken = default)
        {
            if (_side != Side.Client) throw ActionException.WrongSide();
            return _wrappedResultProvider(timeout, cancellationToken);
        }

        /// <summary>
        /// Client-side: cancel just this goal. Returns once the server accepted the request (the goal is
        /// canceling). Throws <see cref="ActionErrorKind.CancelRejected"/> when the server refuses it.
        /// <paramref name="timeout"/> null means 5 s.
        /// </summary>
        public Task CancelAsync(TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            if (_side != Side.Client) throw ActionException.WrongSide();
            Func<TimeSpan, CancellationToken, Task>? canceler;
            lock (_stateLock) canceler = _cancelClosure;
            if (canceler == null) throw ActionException.ClientClosed();
            return canceler(timeout ?? TimeSpan.FromSeconds(5), cancellationToken);
        }
    }
}
