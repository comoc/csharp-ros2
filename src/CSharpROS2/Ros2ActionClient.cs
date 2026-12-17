// Port of swift-ros2 Sources/SwiftROS2/ROS2ActionClient.swift
// Typed client wrapper around ITransportActionClient.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// Typed action client. Construct one with <see cref="Ros2Node.CreateActionClientAsync"/>. Thread-safe.
    /// </summary>
    /// <example><code>
    /// var client = await node.CreateActionClientAsync(Fibonacci.Descriptor, "fibonacci");
    /// await client.WaitForActionServerAsync(TimeSpan.FromSeconds(5));
    /// var handle = await client.SendGoalAsync(new Fibonacci_Goal { Order = 10 });
    /// await foreach (var fb in handle.Feedback) Console.WriteLine(string.Join(",", fb.Sequence));
    /// var result = await handle.ResultAsync(TimeSpan.FromSeconds(30));
    /// </code></example>
    public sealed class Ros2ActionClient<TGoal, TResult, TFeedback> : INodeEntity, IDisposable
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        private readonly ITransportActionClient _transport;
        private readonly Ros2Distro _distro;
        private readonly object _lock = new object();
        private bool _closed;

        /// <summary>The action name.</summary>
        public string Name => _transport.Name;

        /// <summary>Whether the client is still active.</summary>
        public bool IsActive
        {
            get
            {
                lock (_lock) return !_closed && _transport.IsActive;
            }
        }

        internal Ros2ActionClient(ITransportActionClient transport, Ros2Distro distro)
        {
            _transport = transport;
            _distro = distro;
        }

        /// <summary>Wait until the action server is reachable.</summary>
        public async Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            try
            {
                await _transport.WaitForActionServerAsync(timeout, cancellationToken).ConfigureAwait(false);
            }
            catch (TransportException e) when (e.Kind == TransportErrorKind.ActionServerUnavailable)
            {
                throw ActionException.ActionServerUnavailable();
            }
            catch (Exception e)
            {
                throw ActionException.Mapping(e);
            }
        }

        /// <summary>
        /// Send a goal and return its handle. Throws <see cref="ActionErrorKind.GoalRejected"/> when the server
        /// rejects it and <see cref="ActionErrorKind.AcceptanceTimedOut"/> when no answer comes within
        /// <paramref name="acceptanceTimeout"/> (null: 5 s).
        /// </summary>
        public async Task<ActionGoalHandle<TGoal, TResult, TFeedback>> SendGoalAsync(TGoal goal,
            TimeSpan? acceptanceTimeout = null, CancellationToken cancellationToken = default)
        {
            var goalUuid = Guid.NewGuid();
            var goalIdBytes = ActionGoalIds.ToBytes(goalUuid);

            var encoder = new CdrEncoder(_distro);
            encoder.WriteEncapsulationHeader();
            try
            {
                goal.Encode(encoder);
            }
            catch (Exception e)
            {
                throw ActionException.RequestEncodingFailed(e.Message);
            }
            var goalCDR = encoder.ToArray();

            SendGoalAck ack;
            try
            {
                ack = await _transport.SendGoalAsync(goalIdBytes, goalCDR, acceptanceTimeout ?? TimeSpan.FromSeconds(5),
                    cancellationToken).ConfigureAwait(false);
            }
            catch (TransportException e) when (e.Kind == TransportErrorKind.RequestTimeout)
            {
                throw ActionException.AcceptanceTimedOut();
            }
            catch (Exception e)
            {
                throw ActionException.Mapping(e);
            }

            if (!ack.Accepted) throw ActionException.GoalRejected();

            var schemaDistro = _distro;

            // Typed feedback stream.
            var typedFB = new AsyncQueue<TFeedback>();
            _ = Task.Run(async () =>
            {
                await foreach (var raw in ack.Feedback.ConfigureAwait(false))
                {
                    try
                    {
                        var dec = new CdrDecoder(raw, schemaDistro);
                        var typed = new TFeedback();
                        typed.Decode(dec);
                        typedFB.TryWrite(typed);
                    }
                    catch
                    {
                        // Silent drop: feedback is best-effort.
                    }
                }
                typedFB.Complete();
            });

            // Typed status stream.
            var typedST = new AsyncQueue<ActionGoalStatus>();
            _ = Task.Run(async () =>
            {
                await foreach (var u in ack.Status.ConfigureAwait(false))
                {
                    typedST.TryWrite(ActionGoalStatusExtensions.FromRawValue(u.Status) ?? ActionGoalStatus.Unknown);
                }
                typedST.Complete();
            });

            // WrappedResult provider: single-shot getResult call shared by WrappedResultAsync and ResultAsync.
            // Null timeout waits forever (the transport's largest representable timeout).
            var txn = _transport;
            Func<TimeSpan?, CancellationToken, Task<ActionWrappedResult<TResult>>> provider = async (userTimeout, ct) =>
            {
                GetResultAck r;
                try
                {
                    r = await txn.GetResultAsync(goalIdBytes, userTimeout ?? TimeSpan.MaxValue, ct).ConfigureAwait(false);
                }
                catch (TransportException e) when (e.Kind == TransportErrorKind.RequestTimeout)
                {
                    throw ActionException.ResultTimedOut();
                }
                catch (Exception e)
                {
                    throw ActionException.Mapping(e);
                }
                var status = ActionGoalStatusExtensions.FromRawValue(r.Status) ?? ActionGoalStatus.Unknown;
                switch (status)
                {
                    case ActionGoalStatus.Succeeded:
                        try
                        {
                            return ActionWrappedResult<TResult>.Succeeded(DecodeResult(r.ResultCDR, schemaDistro));
                        }
                        catch (Exception e)
                        {
                            throw ActionException.ResponseDecodingFailed(e.Message);
                        }
                    case ActionGoalStatus.Canceled:
                    case ActionGoalStatus.Aborted:
                        // rcl servers send the full result with every terminal status. A reply without one
                        // (a swift-ros2 server before 3.0 sent the status alone) still ends the goal.
                        TResult? decoded;
                        try
                        {
                            decoded = DecodeResult(r.ResultCDR, schemaDistro);
                        }
                        catch
                        {
                            decoded = default;
                        }
                        return ActionWrappedResult<TResult>.Unsuccessful(status, decoded);
                    default:
                        throw ActionException.Mapping(
                            TransportException.UnsupportedFeature($"unexpected terminal status {r.Status}"));
                }
            };

            // Build the client-side handle.
            var stamp = new Time { Sec = ack.StampSec, Nanosec = ack.StampNanosec };
            var handle = new ActionGoalHandle<TGoal, TResult, TFeedback>(
                ActionGoalHandle<TGoal, TResult, TFeedback>.Side.Client, goalUuid, stamp, typedFB, typedST, _distro, provider);
            var cancelTransport = _transport;
            handle.AttachCancelClosure(async (timeout, ct) =>
            {
                var cancelAck = await cancelTransport.CancelGoalAsync(goalIdBytes, null, null, timeout, ct)
                    .ConfigureAwait(false);
                // 0 is ERROR_NONE; every other code means the goal is not canceling.
                if (cancelAck.ReturnCode != 0) throw ActionException.CancelRejected(new CancelRejection(cancelAck.ReturnCode));
            });
            return handle;
        }

        /// <summary>
        /// The result in a GetResult response. <paramref name="resultCDR"/> is the whole response; the status is
        /// read first so the result keeps the frame's alignment origin.
        /// </summary>
        private static TResult DecodeResult(byte[] resultCDR, Ros2Distro distro)
        {
            var dec = new CdrDecoder(resultCDR, distro);
            dec.ReadInt8();
            var result = new TResult();
            result.Decode(dec);
            return result;
        }

        /// <summary>
        /// Cancel every active goal whose acceptance stamp is at or before <paramref name="beforeStamp"/>.
        /// Returns the ids of the goals now canceling. <paramref name="timeout"/> null means 5 s.
        /// </summary>
        public async Task<IReadOnlyList<Guid>> CancelGoalsAsync(Time beforeStamp, TimeSpan? timeout = null,
            CancellationToken cancellationToken = default)
        {
            CancelGoalAck ack;
            try
            {
                ack = await _transport.CancelGoalAsync(null, beforeStamp.Sec, beforeStamp.Nanosec,
                    timeout ?? TimeSpan.FromSeconds(5), cancellationToken).ConfigureAwait(false);
            }
            catch (Exception e)
            {
                throw ActionException.Mapping(e);
            }
            return ack.GoalsCanceling.Select(entry => ActionGoalIds.FromBytes(entry.Uuid)).ToList();
        }

        /// <summary>Cancel the client; close the underlying transport handle.</summary>
        public void Cancel() => Close();

        /// <summary>Same as <see cref="Cancel"/>.</summary>
        public void Dispose() => Close();

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.ActionClient;

        void INodeEntity.CloseEntity() => Close();

        private void Close()
        {
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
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
    }
}
