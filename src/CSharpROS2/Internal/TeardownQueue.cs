// Port of swift-ros2 Sources/SwiftROS2/Internal/TeardownQueue.swift
// Runs blocking teardown calls off the thread pool.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Internal
{
    /// <summary>
    /// A private serial queue for the blocking transport calls of a context's teardown.
    /// </summary>
    /// <remarks>
    /// A transport close can block for as long as its link stalls (a wire Zenoh publisher close waits
    /// for a put stuck on a frozen TCP connection; a publisher close waits for a matched-subscriptions
    /// handler call that is running). Made from a thread-pool thread, such a call starves the pool.
    /// <see cref="RunAsync"/> makes the call on this queue's own thread instead and completes the
    /// returned task once it has returned. Each <see cref="Ros2Context"/> owns one queue: the teardown
    /// steps of one context run one at a time, in submission order, and a stuck close never delays the
    /// teardown of another context. The worker thread exists only while work is queued.
    /// </remarks>
    internal sealed class TeardownQueue
    {
        private static int s_serials;

        [ThreadStatic] private static TeardownQueue? t_current;

        private readonly object _lock = new object();
        private readonly Queue<Action> _work = new Queue<Action>();
        private bool _running;

        /// <summary><c>prefix</c> followed by a number unique in the process.</summary>
        public string Label { get; }

        public TeardownQueue(string prefix)
        {
            Label = $"{prefix}.{Interlocked.Increment(ref s_serials)}";
        }

        /// <summary>Whether the caller runs on this queue.</summary>
        public bool IsCurrent => ReferenceEquals(t_current, this);

        /// <summary>
        /// Runs <paramref name="work"/> on the queue, after every block submitted before it; the task
        /// completes once <paramref name="work"/> has returned. Teardown always runs to completion.
        /// <paramref name="work"/> must not wait for another block of this queue.
        /// </summary>
        public Task RunAsync(Action work)
        {
            var tcs = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            Enqueue(() =>
            {
                try
                {
                    work();
                }
                catch (Exception e)
                {
                    Trace.TraceError($"csharp-ros2: teardown step on {Label} threw: {e}");
                }
                finally
                {
                    tcs.TrySetResult(true);
                }
            });
            return tcs.Task;
        }

        /// <summary>
        /// Blocking form of <see cref="RunAsync"/> for <c>Dispose</c>: waits on the calling thread.
        /// Called on the queue itself, it runs <paramref name="work"/> inline.
        /// </summary>
        public void Run(Action work)
        {
            if (IsCurrent)
            {
                work();
                return;
            }
            RunAsync(work).GetAwaiter().GetResult();
        }

        /// <summary>Guards the blocking teardown steps, which must run on this queue (debug builds only).</summary>
        [Conditional("DEBUG")]
        public void AssertOnQueue()
        {
            Debug.Assert(IsCurrent, "a blocking teardown step ran off its context's teardown queue");
        }

        private void Enqueue(Action item)
        {
            lock (_lock)
            {
                _work.Enqueue(item);
                if (_running) return;
                _running = true;
            }
            var thread = new Thread(Drain) { IsBackground = true, Name = Label };
            thread.Start();
        }

        private void Drain()
        {
            t_current = this;
            while (true)
            {
                Action item;
                lock (_lock)
                {
                    if (_work.Count == 0)
                    {
                        _running = false;
                        t_current = null;
                        return;
                    }
                    item = _work.Dequeue();
                }
                item();
            }
        }
    }
}
