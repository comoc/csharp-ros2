// Port of swift-ros2 Sources/SwiftROS2/ActionServerHandler.swift
// User-supplied handler for ROS 2 Action servers.

using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Messages;

namespace CSharpROS2
{
    /// <summary>
    /// User-implemented handler of an action server. <see cref="Ros2ActionServer{TGoal,TResult,TFeedback}"/>
    /// runs one task per accepted goal and dispatches into these methods.
    /// </summary>
    /// <remarks>
    /// Lifecycle: <see cref="HandleGoalAsync"/> decides accept / reject; on accept the server starts a task
    /// that calls <see cref="ExecuteAsync"/>; if a cancel arrives during execution, the server calls
    /// <see cref="HandleCancelAsync"/> and, on accept, sets <c>handle.IsCancelRequested</c> and cancels
    /// the token passed to <see cref="ExecuteAsync"/>. Throw <see cref="System.OperationCanceledException"/>
    /// to end the goal as canceled; any other exception aborts it. Derive from
    /// <see cref="ActionServerHandler{TGoal,TResult,TFeedback}"/> to get the default <see cref="DefaultResultAsync"/>.
    /// </remarks>
    public interface IActionServerHandler<TGoal, TResult, TFeedback>
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        /// <summary>Decide whether to accept a new goal.</summary>
        Task<GoalResponse> HandleGoalAsync(TGoal goal);

        /// <summary>Decide whether to honor a cancel request for a goal that is still cancelable.</summary>
        Task<CancelResponse> HandleCancelAsync(ActionGoalHandle<TGoal, TResult, TFeedback> handle);

        /// <summary>
        /// Run the goal. Return the final result, throw <see cref="System.OperationCanceledException"/> to
        /// end as canceled (e.g. <c>cancellationToken.ThrowIfCancellationRequested()</c>), or throw anything
        /// else to abort.
        /// </summary>
        Task<TResult> ExecuteAsync(ActionGoalHandle<TGoal, TResult, TFeedback> handle, CancellationToken cancellationToken);

        /// <summary>
        /// The result sent with a goal that ends without one: canceled, aborted, or unknown to the server.
        /// A ROS 2 GetResult response always carries a complete result. If it throws, the response carries
        /// the status alone, which only a csharp-ros2 / swift-ros2 client can read.
        /// </summary>
        Task<TResult> DefaultResultAsync();
    }

    /// <summary>
    /// Convenience base class whose <see cref="DefaultResultAsync"/> returns a zero-valued result (every
    /// number zero, every bool false, every string and sequence empty, at every nesting level). Override it
    /// to report IDL default values too, e.g. <c>Task.FromResult(new MyAction_Result())</c>.
    /// </summary>
    public abstract class ActionServerHandler<TGoal, TResult, TFeedback> : IActionServerHandler<TGoal, TResult, TFeedback>
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        public abstract Task<GoalResponse> HandleGoalAsync(TGoal goal);

        public abstract Task<CancelResponse> HandleCancelAsync(ActionGoalHandle<TGoal, TResult, TFeedback> handle);

        public abstract Task<TResult> ExecuteAsync(ActionGoalHandle<TGoal, TResult, TFeedback> handle,
            CancellationToken cancellationToken);

        public virtual Task<TResult> DefaultResultAsync() => Task.FromResult(ZeroValuedResult.Make<TResult>());
    }
}
