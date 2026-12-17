// Port of swift-ros2 Sources/SwiftROS2/Subscription.swift
// ROS 2 Subscription with IAsyncEnumerable and callback support

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Cdr;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// ROS 2 subscription for a specific message type. Thread-safe.
    /// </summary>
    /// <remarks>
    /// <para>Provides both an <see cref="IAsyncEnumerable{T}"/> and a callback:</para>
    /// <code>
    /// var sub = await node.CreateSubscriptionAsync&lt;Imu&gt;("imu");
    /// await foreach (var msg in sub.Messages) { ... }
    ///
    /// sub.OnMessage(msg => ...);
    ///
    /// // Newest message only, handler attached before the first sample can arrive,
    /// // called on the WPF UI thread:
    /// var images = await node.CreateSubscriptionAsync&lt;Image&gt;("camera/image_raw", QosProfile.SensorData,
    ///     SubscriptionDelivery.LatestOnly, img => Show(img), SynchronizationContext.Current);
    /// </code>
    /// <para>
    /// How messages reach <see cref="Messages"/> and the handler depends on the subscription's
    /// <see cref="SubscriptionDelivery"/>. Without a callback context, handlers run on the transport's
    /// receive thread (<see cref="SubscriptionDelivery.Stream"/>) or on the subscription's delivery worker
    /// (<see cref="SubscriptionDelivery.LatestOnly"/>). With a <see cref="SynchronizationContext"/> they are
    /// posted to it (C# addition for UI frameworks); latest-only still has at most one call in flight.
    /// </para>
    /// <para>
    /// A message whose payload does not decode as <typeparamref name="M"/> is dropped. The subscription logs
    /// the first such failure, then at most one line every ten seconds, and counts all of them in
    /// <see cref="DecodeFailureCount"/>. An exception thrown by the handler is logged through
    /// <see cref="Trace"/> and swallowed.
    /// </para>
    /// </remarks>
    public sealed class Ros2Subscription<M> : INodeEntity, IDisposable where M : IRos2Message, new()
    {
        /// <summary>How many messages <see cref="Messages"/> buffers (the newest are kept).</summary>
        internal const int StreamBufferSize = 100;

        private ITransportSubscriber? _transportSubscriber;
        private AsyncQueue<M>? _continuation;
        private Action<M>? _callbackHandler;
        private readonly object _lock = new object();
        private readonly AsyncQueue<M> _messages = new AsyncQueue<M>();
        private readonly DecodeFailureReporter _decodeFailures;
        private readonly Ros2Distro _distro;
        private readonly SynchronizationContext? _callbackContext;

        // LatestOnly state, guarded by _lock.
        private byte[]? _pending;
        private bool _drainScheduled;
        private bool _closed;

        internal Ros2Subscription(
            string topic,
            SubscriptionDelivery delivery = SubscriptionDelivery.Stream,
            Action<M>? handler = null,
            Ros2Distro distro = Ros2Distro.Jazzy,
            DecodeFailureReporter? decodeFailures = null,
            SynchronizationContext? callbackContext = null)
        {
            _decodeFailures = decodeFailures
                ?? new DecodeFailureReporter(topic, Ros2Type<M>.GetTypeInfo(Ros2Distro.Jazzy).TypeName);
            Delivery = delivery;
            _distro = distro;
            _callbackHandler = handler;
            _callbackContext = callbackContext;
            switch (delivery)
            {
                case SubscriptionDelivery.Stream:
                    _continuation = _messages;
                    break;
                default:
                    _messages.Complete();
                    _continuation = null;
                    break;
            }
        }

        /// <summary>
        /// The received messages. On a <see cref="SubscriptionDelivery.Stream"/> subscription it buffers the
        /// newest 100 messages, whether or not anyone reads it; enumerate it once. On a
        /// <see cref="SubscriptionDelivery.LatestOnly"/> subscription it is empty and already finished.
        /// </summary>
        public IAsyncEnumerable<M> Messages => _messages;

        /// <summary>How this subscription delivers its messages.</summary>
        public SubscriptionDelivery Delivery { get; }

        /// <summary>
        /// Sets the handler for received messages, replacing the current one. On a latest-only subscription
        /// the newest message that arrived before the handler was set is delivered once it is set.
        /// </summary>
        public void OnMessage(Action<M> handler)
        {
            bool schedule;
            lock (_lock)
            {
                _callbackHandler = handler;
                schedule = TakeDrainTicketLocked();
            }
            if (schedule) ScheduleDrain();
        }

        /// <summary>
        /// Cancels the subscription: finishes <see cref="Messages"/>, drops the handler and closes the
        /// transport subscriber. It does not wait for a handler call in progress (on wire Zenoh, a cancel
        /// from another thread waits for the message being delivered on the topic). On a latest-only
        /// subscription it also drops the undelivered message, and at most one handler call that had
        /// already started its last check may still run after it returns. Safe to call from a handler.
        /// </summary>
        public void Cancel()
        {
            ITransportSubscriber? sub;
            lock (_lock)
            {
                _closed = true;
                _pending = null;
                _continuation?.Complete();
                _continuation = null;
                _callbackHandler = null;
                sub = _transportSubscriber;
            }
            try
            {
                sub?.Close();
            }
            catch
            {
                // Swift `try?`.
            }
        }

        /// <summary>The number of received messages that could not be decoded and were dropped.</summary>
        public int DecodeFailureCount => _decodeFailures.Count;

        /// <summary>The topic this subscription is associated with.</summary>
        public string? Topic
        {
            get
            {
                lock (_lock) return _transportSubscriber?.Topic;
            }
        }

        // Internal: records a payload that could not be decoded.
        internal void ReceiveDecodeFailure(Exception error) => _decodeFailures.Record(error);

        // Internal: called by the transport handler with each raw payload, on its receive thread.
        internal void ReceivePayload(byte[] data)
        {
            if (Delivery == SubscriptionDelivery.Stream)
            {
                M message;
                try
                {
                    message = Decode(data);
                }
                catch (Exception e)
                {
                    ReceiveDecodeFailure(e);
                    return;
                }
                Receive(message);
                return;
            }

            // O(1) under the lock: swap the slot and queue a drain when none is pending.
            bool schedule;
            lock (_lock)
            {
                if (_closed) return;
                _pending = data;
                schedule = TakeDrainTicketLocked();
            }
            if (schedule) ScheduleDrain();
        }

        private M Decode(byte[] data)
        {
            var decoder = new CdrDecoder(data, _distro);
            var message = new M();
            message.Decode(decoder);
            return message;
        }

        /// <summary>Whether the caller must queue a drain; marks it queued. Call with the lock held.</summary>
        private bool TakeDrainTicketLocked()
        {
            if (Delivery != SubscriptionDelivery.LatestOnly || _closed || _drainScheduled || _pending == null
                || _callbackHandler == null)
                return false;
            _drainScheduled = true;
            return true;
        }

        private void ScheduleDrain()
        {
            Task.Run(DrainAsync);
        }

        /// <summary>
        /// Runs on the delivery worker: take the slot, decode outside the lock, call the handler, repeat
        /// until the slot is empty or the subscription is closed. Only one drain runs at a time.
        /// </summary>
        private async Task DrainAsync()
        {
            while (true)
            {
                byte[] data;
                lock (_lock)
                {
                    if (_closed || _pending == null)
                    {
                        _drainScheduled = false;
                        return;
                    }
                    data = _pending;
                    _pending = null;
                }

                M message;
                try
                {
                    message = Decode(data);
                }
                catch (Exception e)
                {
                    _decodeFailures.Record(e);
                    continue;
                }

                // The last check before user code: Cancel() after this point lets at most this one call run.
                Action<M>? handler;
                lock (_lock)
                {
                    handler = _callbackHandler;
                    if (_closed || handler == null)
                    {
                        _drainScheduled = false;
                        return;
                    }
                }

                if (_callbackContext == null)
                {
                    Invoke(handler, message);
                }
                else
                {
                    await PostAsync(_callbackContext, handler, message).ConfigureAwait(false);
                }
            }
        }

        private Task PostAsync(SynchronizationContext context, Action<M> handler, M message)
        {
            var done = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            try
            {
                context.Post(_ =>
                {
                    try
                    {
                        if (!IsClosed) Invoke(handler, message);
                    }
                    finally
                    {
                        done.TrySetResult(true);
                    }
                }, null);
            }
            catch (Exception e)
            {
                Trace.TraceError($"csharp-ros2: posting a subscription callback failed: {e}");
                done.TrySetResult(true);
            }
            return done.Task;
        }

        private bool IsClosed
        {
            get { lock (_lock) return _closed; }
        }

        private static void Invoke(Action<M> handler, M message)
        {
            try
            {
                handler(message);
            }
            catch (Exception e)
            {
                Trace.TraceError($"csharp-ros2: subscription handler threw: {e}");
            }
        }

        // Internal: delivers one decoded message on a stream subscription.
        internal void Receive(M message)
        {
            AsyncQueue<M>? cont;
            Action<M>? callback;
            lock (_lock)
            {
                cont = _continuation;
                callback = _callbackHandler;
                if (cont != null)
                {
                    // bufferingNewest(100): drop the oldest unread message once the buffer is full.
                    cont.TryWrite(message);
                    while (cont.Count > StreamBufferSize && cont.TryRead(out _)) { }
                }
            }

            if (callback == null) return;
            if (_callbackContext == null)
            {
                Invoke(callback, message);
            }
            else
            {
                _callbackContext.Post(_ =>
                {
                    if (!IsClosed) Invoke(callback, message);
                }, null);
            }
        }

        internal void SetTransportSubscriber(ITransportSubscriber subscriber)
        {
            lock (_lock) _transportSubscriber = subscriber;
        }

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.Subscription;

        void INodeEntity.CloseEntity() => Cancel();

        /// <summary>Same as <see cref="Cancel"/>.</summary>
        public void Dispose() => Cancel();
    }
}
