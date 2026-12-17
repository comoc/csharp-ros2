// In-house replacement for Swift's AsyncStream (no System.Threading.Channels on Unity).

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2
{
    /// <summary>
    /// An unbounded multi-producer, single-consumer queue that is consumed as an
    /// <see cref="IAsyncEnumerable{T}"/> — the C# counterpart of Swift's <c>AsyncStream</c>.
    /// Producers call <see cref="TryWrite"/>; <see cref="Complete"/> ends the sequence after the
    /// items already queued. Enumerate it once; a second concurrent enumerator throws.
    /// Thread-safe. Continuations run asynchronously, never inline in <see cref="TryWrite"/>.
    /// </summary>
    public sealed class AsyncQueue<T> : IAsyncEnumerable<T>
    {
        private readonly object _lock = new object();
        private readonly Queue<T> _items = new Queue<T>();
        private TaskCompletionSource<bool>? _waiter;
        private bool _completed;
        private bool _enumerating;

        /// <summary>Whether <see cref="Complete"/> was called.</summary>
        public bool IsCompleted
        {
            get { lock (_lock) return _completed; }
        }

        /// <summary>Number of items queued and not yet read.</summary>
        public int Count
        {
            get { lock (_lock) return _items.Count; }
        }

        /// <summary>Queues <paramref name="item"/>. Returns false when the queue is completed (Swift <c>.terminated</c>).</summary>
        public bool TryWrite(T item)
        {
            TaskCompletionSource<bool>? waiter;
            lock (_lock)
            {
                if (_completed) return false;
                _items.Enqueue(item);
                waiter = _waiter;
                _waiter = null;
            }
            waiter?.TrySetResult(true);
            return true;
        }

        /// <summary>Ends the sequence once the queued items are read. Idempotent.</summary>
        public void Complete()
        {
            TaskCompletionSource<bool>? waiter;
            lock (_lock)
            {
                if (_completed) return;
                _completed = true;
                waiter = _waiter;
                _waiter = null;
            }
            waiter?.TrySetResult(false);
        }

        /// <summary>Takes the next item without waiting.</summary>
        public bool TryRead(out T item)
        {
            lock (_lock)
            {
                if (_items.Count > 0)
                {
                    item = _items.Dequeue();
                    return true;
                }
            }
            item = default!;
            return false;
        }

        /// <summary>
        /// Waits until an item is available (true) or the queue is completed and drained (false).
        /// </summary>
        public Task<bool> WaitToReadAsync(CancellationToken cancellationToken = default)
        {
            TaskCompletionSource<bool> tcs;
            lock (_lock)
            {
                if (_items.Count > 0) return Task.FromResult(true);
                if (_completed) return Task.FromResult(false);
                _waiter ??= new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
                tcs = _waiter;
            }
            if (!cancellationToken.CanBeCanceled) return tcs.Task;
            return WithCancellation(tcs.Task, cancellationToken);
        }

        private static async Task<bool> WithCancellation(Task<bool> task, CancellationToken ct)
        {
            var cancelled = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            using (ct.Register(() => cancelled.TrySetCanceled(ct)))
            {
                var done = await Task.WhenAny(task, cancelled.Task).ConfigureAwait(false);
                return await done.ConfigureAwait(false);
            }
        }

        /// <summary>Reads the next item, or null/default with false at the end.</summary>
        public async ValueTask<(bool HasValue, T Value)> ReadAsync(CancellationToken cancellationToken = default)
        {
            while (true)
            {
                if (TryRead(out var item)) return (true, item);
                if (!await WaitToReadAsync(cancellationToken).ConfigureAwait(false))
                {
                    if (TryRead(out item)) return (true, item);
                    return (false, default!);
                }
            }
        }

        public IAsyncEnumerator<T> GetAsyncEnumerator(CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_enumerating) throw new InvalidOperationException("AsyncQueue supports a single enumerator");
                _enumerating = true;
            }
            return new Enumerator(this, cancellationToken);
        }

        private sealed class Enumerator : IAsyncEnumerator<T>
        {
            private readonly AsyncQueue<T> _queue;
            private readonly CancellationToken _ct;

            public Enumerator(AsyncQueue<T> queue, CancellationToken ct)
            {
                _queue = queue;
                _ct = ct;
            }

            public T Current { get; private set; } = default!;

            public async ValueTask<bool> MoveNextAsync()
            {
                var (has, value) = await _queue.ReadAsync(_ct).ConfigureAwait(false);
                if (has) Current = value;
                return has;
            }

            public ValueTask DisposeAsync() => default;
        }
    }
}
