// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/ZenohGraphQueries.swift
// The wire Zenoh topic graph's liveliness queries: one in flight, a deadline, and a budget
// for queries the router never finishes.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport.Internal
{
    /// <summary>The time and count limits of the wire Zenoh graph queries.</summary>
    internal sealed class ZenohGraphLimits : IEquatable<ZenohGraphLimits>
    {
        /// <summary>How long a graph call waits for the router's answer.</summary>
        public TimeSpan Deadline { get; set; }

        /// <summary>How old a query without a final must be before a new one may start.</summary>
        public TimeSpan AbandonAfter { get; set; }

        /// <summary>How many abandoned queries may be pending before the session is graph-stalled.</summary>
        public int StallCap { get; set; }

        public ZenohGraphLimits(TimeSpan deadline, TimeSpan abandonAfter, int stallCap)
        {
            Deadline = deadline;
            AbandonAfter = abandonAfter;
            StallCap = stallCap;
        }

        /// <summary>1.5 s, below a 2 s poll; 10 s; three queries.</summary>
        public static ZenohGraphLimits Standard =>
            new ZenohGraphLimits(TimeSpan.FromMilliseconds(1500), TimeSpan.FromSeconds(10), 3);

        public bool Equals(ZenohGraphLimits? o) =>
            o != null && Deadline == o.Deadline && AbandonAfter == o.AbandonAfter && StallCap == o.StallCap;
        public override bool Equals(object? obj) => Equals(obj as ZenohGraphLimits);
        public override int GetHashCode() => Deadline.GetHashCode() ^ StallCap;
    }

    /// <summary>
    /// Runs the liveliness queries of a wire Zenoh session's topic graph. zenoh-pico ignores a
    /// liveliness query's timeout, so: a call joins the newest query within its deadline; at the
    /// deadline its callers get <c>SessionUnhealthy</c>; a call after the deadline while the query is
    /// younger than <c>AbandonAfter</c> fails at once; an older pending query is abandoned and a new one
    /// starts; with <c>StallCap</c> abandoned queries pending the session is graph-stalled until
    /// <see cref="Reset"/>. Thread-safe.
    /// </summary>
    internal sealed class ZenohGraphQueries
    {
        /// <summary>Starts one liveliness query: <c>onReply</c> for each token, <c>onFinish</c> once at the end.</summary>
        internal delegate void Issue(Action<string> onReply, Action onFinish);

        private sealed class Query
        {
            public readonly ulong Id;
            public readonly TimeSpan StartedAt;
            public readonly List<string> Tokens = new List<string>();
            public bool Resolved;
            public bool Abandoned;
            public readonly TaskCompletionSource<string[]> Result =
                new TaskCompletionSource<string[]>(TaskCreationOptions.RunContinuationsAsynchronously);

            public Query(ulong id, TimeSpan startedAt)
            {
                Id = id;
                StartedAt = startedAt;
            }
        }

        private static readonly Stopwatch Clock = Stopwatch.StartNew();

        private readonly object _lock = new object();
        private ZenohGraphLimits _limits = ZenohGraphLimits.Standard;
        private ulong _nextId;
        private readonly Dictionary<ulong, Query> _pending = new Dictionary<ulong, Query>();
        private Query? _newest;
        private bool _stalled;

        public ZenohGraphLimits Limits
        {
            get
            {
                lock (_lock) return new ZenohGraphLimits(_limits.Deadline, _limits.AbandonAfter, _limits.StallCap);
            }
            set
            {
                lock (_lock) _limits = new ZenohGraphLimits(value.Deadline, value.AbandonAfter, value.StallCap);
            }
        }

        /// <summary>Whether <c>StallCap</c> abandoned queries are pending. Sticky until <see cref="Reset"/>.</summary>
        public bool IsStalled
        {
            get { lock (_lock) return _stalled; }
        }

        /// <summary>
        /// The tokens of the newest query, joining it when it is within its deadline, or of a new one
        /// started with <paramref name="issue"/>.
        /// </summary>
        public Task<string[]> TokensAsync(Issue issue)
        {
            Query query;
            TimeSpan deadline;
            lock (_lock)
            {
                if (_stalled)
                    return Task.FromException<string[]>(
                        TransportException.SessionUnhealthy("the session's topic graph queries have stalled"));
                var now = Clock.Elapsed;
                if (_newest != null && _pending.ContainsKey(_newest.Id))
                {
                    if (!_newest.Resolved) return _newest.Result.Task;
                    if (now - _newest.StartedAt < _limits.AbandonAfter)
                        return Task.FromException<string[]>(
                            TransportException.SessionUnhealthy("the previous topic graph query is still pending"));
                    _newest.Abandoned = true;
                    _newest = null;
                    if (_pending.Values.Count(q => q.Abandoned) >= _limits.StallCap)
                    {
                        _stalled = true;
                        return Task.FromException<string[]>(
                            TransportException.SessionUnhealthy("the session's topic graph queries have stalled"));
                    }
                }
                _nextId = unchecked(_nextId + 1);
                query = new Query(_nextId, now);
                _pending[query.Id] = query;
                _newest = query;
                deadline = _limits.Deadline;
            }
            var id = query.Id;
            _ = ExpireAfterAsync(id, deadline);
            // Off the caller's thread: a send that stalls must not hold the deadline up.
            Task.Run(() => Start(id, issue));
            return query.Result.Task;
        }

        /// <summary>
        /// Forget every query and the stalled mark, and fail the callers still waiting with
        /// <c>NotConnected</c>. A late reply or final of a forgotten query is ignored.
        /// </summary>
        public void Reset()
        {
            List<Query> unresolved;
            lock (_lock)
            {
                unresolved = _pending.Values.Where(q => !q.Resolved).ToList();
                foreach (var q in unresolved) q.Resolved = true;
                _pending.Clear();
                _newest = null;
                _stalled = false;
            }
            foreach (var q in unresolved) q.Result.TrySetException(TransportException.NotConnected());
        }

        // MARK: - Private

        private async Task ExpireAfterAsync(ulong id, TimeSpan deadline)
        {
            try
            {
                await SleepDurationGuard.DelayAsync(deadline).ConfigureAwait(false);
            }
            catch
            {
                // never cancelled
            }
            Expire(id);
        }

        /// <summary>
        /// Issues query <paramref name="id"/>. A final that fires during <paramref name="issue"/> is applied
        /// only once it returned.
        /// </summary>
        private void Start(ulong id, Issue issue)
        {
            var call = new InCall();
            try
            {
                issue(token => Reply(id, token), () =>
                {
                    if (!call.DeferFinish()) Finish(id);
                });
                if (call.End()) Finish(id);
            }
            catch (Exception e)
            {
                call.End();
                Fail(id, TransportException.SessionUnhealthy("topic graph query failed: " + e.Message));
            }
        }

        private void Reply(ulong id, string token)
        {
            lock (_lock)
            {
                if (_pending.TryGetValue(id, out var q) && !q.Resolved) q.Tokens.Add(token);
            }
        }

        private void Finish(ulong id)
        {
            Query? q;
            string[] tokens;
            lock (_lock)
            {
                if (!_pending.TryGetValue(id, out q)) return;
                _pending.Remove(id);
                tokens = q.Tokens.ToArray();
                if (q.Resolved) return;
                q.Resolved = true;
            }
            q.Result.TrySetResult(tokens);
        }

        private void Expire(ulong id)
        {
            Query? q;
            lock (_lock)
            {
                if (!_pending.TryGetValue(id, out q) || q.Resolved) return;
                q.Resolved = true;
            }
            q.Result.TrySetException(
                TransportException.SessionUnhealthy("the router did not answer the topic graph query in time"));
        }

        private void Fail(ulong id, TransportException error)
        {
            Query? q;
            lock (_lock)
            {
                if (!_pending.TryGetValue(id, out q)) return;
                _pending.Remove(id);
                if (q.Resolved) return;
                q.Resolved = true;
            }
            q.Result.TrySetException(error);
        }

        /// <summary>Whether a query's final fired while its issue call was still running.</summary>
        private sealed class InCall
        {
            private readonly object _lock = new object();
            private bool _running = true;
            private bool _finishedDuringCall;

            public bool DeferFinish()
            {
                lock (_lock)
                {
                    if (_running) _finishedDuringCall = true;
                    return _running;
                }
            }

            public bool End()
            {
                lock (_lock)
                {
                    _running = false;
                    return _finishedDuringCall;
                }
            }
        }
    }

    /// <summary>
    /// The publisher (<c>MP</c>) tokens a wire Zenoh session has declared and not yet undeclared.
    /// The topic graph merges them into the router's answer.
    /// </summary>
    internal sealed class ZenohOwnPublisherTokens
    {
        private readonly object _lock = new object();
        private readonly HashSet<string> _tokens = new HashSet<string>();

        public void Insert(string token)
        {
            lock (_lock) _tokens.Add(token);
        }

        public void Remove(string token)
        {
            lock (_lock) _tokens.Remove(token);
        }

        public void RemoveAll()
        {
            lock (_lock) _tokens.Clear();
        }

        public HashSet<string> Snapshot
        {
            get { lock (_lock) return new HashSet<string>(_tokens); }
        }

        /// <summary>Whether <paramref name="token"/> announces a publisher: its entity kind (index 5) is <c>MP</c>.</summary>
        public static bool IsPublisherToken(string token)
        {
            var parts = token.Split(new[] { '/' }, 7);
            return parts.Length > 5 && parts[0] == "@ros2_lv" && parts[5] == "MP";
        }
    }

    /// <summary>A publisher token whose <c>Close()</c> takes it out of the session's own-token set first.</summary>
    internal sealed class ZenohTrackedLivelinessToken : IZenohLivelinessTokenHandle
    {
        private readonly IZenohLivelinessTokenHandle _inner;
        private readonly string _keyExpr;
        private readonly ZenohOwnPublisherTokens _owner;

        public ZenohTrackedLivelinessToken(IZenohLivelinessTokenHandle inner, string keyExpr, ZenohOwnPublisherTokens owner)
        {
            _inner = inner;
            _keyExpr = keyExpr;
            _owner = owner;
        }

        public void Close()
        {
            _owner.Remove(_keyExpr);
            _inner.Close();
        }
    }
}
