// Port of swift-ros2 Sources/SwiftROS2/MatchedSubscriptionsMonitor.swift
// Samples a publisher's matched-subscription state and reports changes.

using System;
using System.Diagnostics;
using System.Threading;

namespace CSharpROS2
{
    /// <summary>
    /// Samples <c>read</c> and reports every change to the registered handler.
    /// </summary>
    /// <remarks>
    /// Everything that reads the state or calls the handler runs under one private serial lock (Swift's
    /// serial dispatch queue), so calls never overlap or reorder, and <see cref="Stop"/> can wait for
    /// the one in flight. The timer only exists while a handler is registered. Handler calls run on a
    /// thread-pool thread (timer) or on the thread that called <see cref="Start"/> (initial call).
    /// </remarks>
    internal sealed class MatchedSubscriptionsMonitor
    {
        public static readonly TimeSpan DefaultInterval = TimeSpan.FromMilliseconds(50);

        private readonly Func<bool> _read;
        private readonly TimeSpan _interval;
        private readonly object _queue = new object();
        private readonly object _lock = new object();
        private Timer? _timer;
        private Action<bool>? _handler;
        private bool? _last;
        private bool _stopped;

        public MatchedSubscriptionsMonitor(Func<bool> read, TimeSpan? interval = null)
        {
            _read = read;
            _interval = interval ?? DefaultInterval;
        }

        /// <summary>
        /// Registers <paramref name="handler"/> (replacing any previous one), reads the current state and
        /// calls <paramref name="handler"/> with it. That initial call completes before this returns, and
        /// sampling begins after it. Called from a handler, it runs inline. After <see cref="Stop"/> it does nothing.
        /// </summary>
        public void Start(Action<bool> handler)
        {
            lock (_queue)
            {
                var current = _read();
                lock (_lock)
                {
                    if (_stopped) return;
                    _handler = handler;
                    _last = current;
                }
                Invoke(handler, current);
                StartTimerIfNeeded();
            }
        }

        /// <summary>Samples once and reports a change. Internal so tests can drive it.</summary>
        public void Poll()
        {
            lock (_queue)
            {
                var current = _read();
                Action<bool>? h;
                lock (_lock)
                {
                    if (_stopped || _handler == null || current == _last) return;
                    h = _handler;
                    _last = current;
                }
                Invoke(h, current);
            }
        }

        /// <summary>
        /// Stops sampling for good. Waits for a call that is already running; once this returns, no
        /// handler call happens or can start. Called from the handler itself it returns without waiting.
        /// </summary>
        public void Stop()
        {
            Timer? t;
            lock (_lock)
            {
                _stopped = true;
                _handler = null;
                t = _timer;
                _timer = null;
            }
            t?.Dispose();
            if (!Monitor.IsEntered(_queue))
            {
                lock (_queue) { }
            }
        }

        private static void Invoke(Action<bool> handler, bool value)
        {
            try
            {
                handler(value);
            }
            catch (Exception e)
            {
                Trace.TraceError($"csharp-ros2: matched-subscriptions handler threw: {e}");
            }
        }

        /// <summary>Must run under the queue lock, after the initial delivery.</summary>
        private void StartTimerIfNeeded()
        {
            lock (_lock)
            {
                if (_stopped || _timer != null) return;
                _timer = new Timer(_ => Poll(), null, _interval, _interval);
            }
        }
    }
}
