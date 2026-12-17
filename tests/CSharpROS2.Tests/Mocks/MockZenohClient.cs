// Port of swift-ros2 Tests/SwiftROS2TransportTests/Mocks/MockZenohClient.swift
// In-memory IZenohClient used by the ZenohTransportSession unit tests. Records every call so
// tests can assert against Puts, PublisherDeclarations, Subscriptions, etc. Lock-protected.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Mocks
{
    internal sealed class MockZenohClient : IZenohClient
    {
        private readonly object _lock = new object();

        // MARK: Configurable behavior

        private bool _isOpen;
        public bool IsOpen
        {
            get { lock (_lock) return _isOpen; }
            set { lock (_lock) _isOpen = value; }
        }

        public string SessionIdValue { get; set; } = "mock-session-id";
        public ZenohException? OpenShouldThrow { get; set; }
        public ZenohException? CloseShouldThrow { get; set; }
        public ZenohException? DeclarePublisherShouldThrow { get; set; }
        public ZenohException? PutShouldThrow { get; set; }

        /// <summary>Successful Subscribe calls before every later one fails; null never fails.</summary>
        public int? SubscribeFailsAfter { get; set; }

        public ZenohException? GetHistoryShouldThrow { get; set; }

        private bool? _healthOverride;
        public bool? HealthOverride
        {
            get { lock (_lock) return _healthOverride; }
            set { lock (_lock) _healthOverride = value; }
        }

        private ZenohException? _declareLivelinessTokenShouldThrow;
        /// <summary>Fails every DeclareLivelinessToken call.</summary>
        public ZenohException? DeclareLivelinessTokenShouldThrow
        {
            get { lock (_lock) return _declareLivelinessTokenShouldThrow; }
            set { lock (_lock) _declareLivelinessTokenShouldThrow = value; }
        }

        private ZenohException? _livelinessGetShouldThrow;
        /// <summary>Fails every LivelinessGet, firing onFinish first as the C bridge does.</summary>
        public ZenohException? LivelinessGetShouldThrow
        {
            get { lock (_lock) return _livelinessGetShouldThrow; }
            set { lock (_lock) _livelinessGetShouldThrow = value; }
        }

        private bool _livelinessEchoesOwnTokens = true;
        /// <summary>Whether liveliness queries reply with the mock's own live declarations.</summary>
        public bool LivelinessEchoesOwnTokens
        {
            get { lock (_lock) return _livelinessEchoesOwnTokens; }
            set { lock (_lock) _livelinessEchoesOwnTokens = value; }
        }

        private bool _livelinessGetHolds;
        /// <summary>Holds every liveliness query instead of answering it (see HeldLivelinessQueries).</summary>
        public bool LivelinessGetHolds
        {
            get { lock (_lock) return _livelinessGetHolds; }
            set { lock (_lock) _livelinessGetHolds = value; }
        }

        private Action<string>? _onDeclareLivelinessToken;
        /// <summary>Runs after each successful DeclareLivelinessToken, outside the lock, before returning.</summary>
        public Action<string>? OnDeclareLivelinessToken
        {
            get { lock (_lock) return _onDeclareLivelinessToken; }
            set { lock (_lock) _onDeclareLivelinessToken = value; }
        }

        // MARK: Recorded invocations

        private readonly List<string> _openedLocators = new List<string>();
        private int _closedCount;
        private readonly List<string> _publisherDeclarations = new List<string>();
        private readonly List<MockPublisherHandle> _publisherHandles = new List<MockPublisherHandle>();
        private readonly List<ZenohPublisherOptions> _publisherOptions = new List<ZenohPublisherOptions>();
        private readonly List<(string Key, byte[] Payload, byte[]? Attachment)> _puts =
            new List<(string, byte[], byte[]?)>();
        private readonly List<(string Key, Action<ZenohSample> Handler)> _subscriptions =
            new List<(string, Action<ZenohSample>)>();
        private readonly List<string> _livelinessDeclarations = new List<string>();
        private readonly List<MockSubscriberHandle> _subscriberHandles = new List<MockSubscriberHandle>();
        private readonly List<MockLivelinessTokenHandle> _livelinessHandles = new List<MockLivelinessTokenHandle>();
        private readonly List<(string Key, Action<IZenohQueryHandle> Handler)> _queryableDeclarations =
            new List<(string, Action<IZenohQueryHandle>)>();
        private readonly List<MockQueryableHandle> _queryableHandles = new List<MockQueryableHandle>();
        private readonly List<(string Key, byte[]? Payload, byte[]? Attachment, uint TimeoutMs)> _gets =
            new List<(string, byte[]?, byte[]?, uint)>();
        private readonly List<MockHistoryQuery> _historyQueries = new List<MockHistoryQuery>();
        private readonly List<string> _livelinessGets = new List<string>();
        private readonly List<MockHistoryQuery> _heldLivelinessQueries = new List<MockHistoryQuery>();
        private List<string> _remoteLivelinessTokens = new List<string>();
        private readonly List<MockQueryHandle> _deliveredQueries = new List<MockQueryHandle>();
        private readonly Dictionary<string, List<(byte[] Payload, byte[]? Attachment)>> _putsByKey =
            new Dictionary<string, List<(byte[], byte[]?)>>();

        private byte[]? _lastQueryReplyPayload;
        private string? _lastQueryReplyError;
        private bool _queryReplied;

        /// <summary>Per-call scripts for Get; a null payload fires only onFinish (timeout).</summary>
        private readonly Queue<(byte[]? Payload, bool IsError)> _getScripts = new Queue<(byte[]?, bool)>();

        private Func<string, byte[]?, byte[]?>? _getReplyHandler;
        /// <summary>
        /// Dynamic reply handler for Get, taking precedence over the scripts: non-null fires a successful
        /// reply, null a timeout. Called outside the mock's lock.
        /// </summary>
        public Func<string, byte[]?, byte[]?>? GetReplyHandler
        {
            get { lock (_lock) return _getReplyHandler; }
            set { lock (_lock) _getReplyHandler = value; }
        }

        public List<string> OpenedLocators { get { lock (_lock) return _openedLocators.ToList(); } }
        public int ClosedCount { get { lock (_lock) return _closedCount; } }
        public List<string> PublisherDeclarations { get { lock (_lock) return _publisherDeclarations.ToList(); } }
        public List<MockPublisherHandle> PublisherHandles { get { lock (_lock) return _publisherHandles.ToList(); } }
        public List<ZenohPublisherOptions> PublisherOptions { get { lock (_lock) return _publisherOptions.ToList(); } }
        public List<(string Key, byte[] Payload, byte[]? Attachment)> Puts { get { lock (_lock) return _puts.ToList(); } }
        public List<(string Key, Action<ZenohSample> Handler)> Subscriptions { get { lock (_lock) return _subscriptions.ToList(); } }
        public List<string> LivelinessDeclarations { get { lock (_lock) return _livelinessDeclarations.ToList(); } }
        public List<MockSubscriberHandle> SubscriberHandles { get { lock (_lock) return _subscriberHandles.ToList(); } }
        public List<MockLivelinessTokenHandle> LivelinessHandles { get { lock (_lock) return _livelinessHandles.ToList(); } }
        public List<(string Key, Action<IZenohQueryHandle> Handler)> QueryableDeclarations { get { lock (_lock) return _queryableDeclarations.ToList(); } }
        public List<MockQueryableHandle> QueryableHandles { get { lock (_lock) return _queryableHandles.ToList(); } }
        public List<(string Key, byte[]? Payload, byte[]? Attachment, uint TimeoutMs)> Gets { get { lock (_lock) return _gets.ToList(); } }

        /// <summary>Recorded GetHistory calls; tests answer them through these.</summary>
        public List<MockHistoryQuery> HistoryQueries { get { lock (_lock) return _historyQueries.ToList(); } }

        /// <summary>Key expressions of the liveliness queries, in order.</summary>
        public List<string> LivelinessGets { get { lock (_lock) return _livelinessGets.ToList(); } }

        /// <summary>The liveliness queries held while LivelinessGetHolds is set, in order.</summary>
        public List<MockHistoryQuery> HeldLivelinessQueries { get { lock (_lock) return _heldLivelinessQueries.ToList(); } }

        /// <summary>Tokens alive on the simulated network besides the mock's own declarations.</summary>
        public List<string> RemoteLivelinessTokens
        {
            get { lock (_lock) return _remoteLivelinessTokens.ToList(); }
            set { lock (_lock) _remoteLivelinessTokens = value.ToList(); }
        }

        /// <summary>Every query handed to a queryable by DeliverQuery / DeliverQueryToQueryable.</summary>
        public List<MockQueryHandle> DeliveredQueries { get { lock (_lock) return _deliveredQueries.ToList(); } }

        /// <summary>Per-key capture of every put.</summary>
        public Dictionary<string, List<(byte[] Payload, byte[]? Attachment)>> PutsByKey
        {
            get
            {
                lock (_lock) return _putsByKey.ToDictionary(p => p.Key, p => p.Value.ToList());
            }
        }

        public List<(byte[] Payload, byte[]? Attachment)> PutsFor(string key)
        {
            lock (_lock) return _putsByKey.TryGetValue(key, out var l) ? l.ToList() : new List<(byte[], byte[]?)>();
        }

        /// <summary>Alias of LivelinessDeclarations used by the action transport tests.</summary>
        public List<string> DeclaredLivelinessTokens => LivelinessDeclarations;

        public byte[]? LastQueryReplyPayload { get { lock (_lock) return _lastQueryReplyPayload; } }
        public string? LastQueryReplyError { get { lock (_lock) return _lastQueryReplyError; } }

        // MARK: IZenohClient

        public void Open(string locator)
        {
            lock (_lock)
            {
                if (OpenShouldThrow != null) throw OpenShouldThrow;
                _openedLocators.Add(locator);
                _isOpen = true;
            }
        }

        public void Close()
        {
            lock (_lock)
            {
                _closedCount += 1;
                if (CloseShouldThrow != null) throw CloseShouldThrow;
                _isOpen = false;
            }
        }

        public bool IsSessionHealthy()
        {
            lock (_lock) return _healthOverride ?? _isOpen;
        }

        public string GetSessionId()
        {
            lock (_lock) return SessionIdValue;
        }

        public IZenohPublisherHandle DeclarePublisher(string keyExpr, ZenohPublisherOptions options)
        {
            lock (_lock)
            {
                if (DeclarePublisherShouldThrow != null) throw DeclarePublisherShouldThrow;
                _publisherDeclarations.Add(keyExpr);
                _publisherOptions.Add(options);
                var handle = new MockPublisherHandle(keyExpr, this);
                _publisherHandles.Add(handle);
                return handle;
            }
        }

        /// <summary>Records a put made through a MockPublisherHandle; fails with PutShouldThrow when set.</summary>
        internal void RecordPublisherPut(string key, byte[] payload, byte[]? attachment)
        {
            lock (_lock)
            {
                if (PutShouldThrow != null) throw PutShouldThrow;
                _puts.Add((key, payload, attachment));
                if (!_putsByKey.TryGetValue(key, out var list)) _putsByKey[key] = list = new List<(byte[], byte[]?)>();
                list.Add((payload, attachment));
            }
        }

        public IZenohSubscriberHandle Subscribe(string keyExpr, Action<ZenohSample> handler)
        {
            lock (_lock)
            {
                if (SubscribeFailsAfter is int limit && _subscriptions.Count >= limit)
                    throw new ZenohException(ZenohErrorKind.SubscribeFailed, "scripted failure");
                _subscriptions.Add((keyExpr, handler));
                var handle = new MockSubscriberHandle();
                _subscriberHandles.Add(handle);
                return handle;
            }
        }

        public IZenohLivelinessTokenHandle DeclareLivelinessToken(string keyExpr)
        {
            MockLivelinessTokenHandle handle;
            Action<string>? hook;
            lock (_lock)
            {
                if (_declareLivelinessTokenShouldThrow != null) throw _declareLivelinessTokenShouldThrow;
                _livelinessDeclarations.Add(keyExpr);
                handle = new MockLivelinessTokenHandle();
                _livelinessHandles.Add(handle);
                hook = _onDeclareLivelinessToken;
            }
            hook?.Invoke(keyExpr);
            return handle;
        }

        public void LivelinessGet(string keyExpr, uint timeoutMs, Action<ZenohReply> handler, Action onFinish)
        {
            List<string> alive;
            ZenohException? error;
            lock (_lock)
            {
                _livelinessGets.Add(keyExpr);
                error = _livelinessGetShouldThrow;
            }
            if (error != null)
            {
                onFinish();
                throw error;
            }
            lock (_lock)
            {
                if (_livelinessGetHolds)
                {
                    _heldLivelinessQueries.Add(new MockHistoryQuery(keyExpr, "", timeoutMs, handler, onFinish));
                    return;
                }
                var own = _livelinessEchoesOwnTokens
                    ? _livelinessDeclarations.Zip(_livelinessHandles, (k, h) => (k, h))
                        .Where(t => t.h.CloseCount == 0).Select(t => t.k).ToList()
                    : new List<string>();
                alive = own.Concat(_remoteLivelinessTokens).ToList();
            }
            var matches = alive.Where(t => MockKeyExprMatcher.Matches(keyExpr, t)).ToList();
            Task.Run(() =>
            {
                foreach (var token in matches)
                    handler(ZenohReply.Success(new ZenohSample(token, Array.Empty<byte>(), null)));
                onFinish();
            });
        }

        public IZenohQueryableHandle DeclareQueryable(string keyExpr, Action<IZenohQueryHandle> handler)
        {
            lock (_lock)
            {
                _queryableDeclarations.Add((keyExpr, handler));
                var handle = new MockQueryableHandle();
                _queryableHandles.Add(handle);
                return handle;
            }
        }

        public void Get(string keyExpr, byte[]? payload, byte[]? attachment, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish)
        {
            Func<string, byte[]?, byte[]?>? dyn;
            (byte[]? Payload, bool IsError)? scripted = null;
            lock (_lock)
            {
                _gets.Add((keyExpr, payload, attachment, timeoutMs));
                dyn = _getReplyHandler;
                if (dyn == null && _getScripts.Count > 0) scripted = _getScripts.Dequeue();
            }

            (byte[]? Payload, bool IsError)? script;
            if (dyn != null) script = (dyn(keyExpr, payload), false);
            else script = scripted;

            // Fire on a background thread, mirroring the zenoh-pico-owned callback thread.
            Task.Run(() =>
            {
                if (script is { } s && s.Payload != null)
                {
                    if (s.IsError)
                        handler(ZenohReply.Failure(new ZenohException(ZenohErrorKind.QueryReplyError,
                            Encoding.UTF8.GetString(s.Payload))));
                    else
                        handler(ZenohReply.Success(new ZenohSample(keyExpr, s.Payload, null)));
                }
                onFinish();
            });
        }

        public void GetHistory(string keyExpr, string parameters, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish)
        {
            lock (_lock)
            {
                if (GetHistoryShouldThrow != null) throw GetHistoryShouldThrow;
                _historyQueries.Add(new MockHistoryQuery(keyExpr, parameters, timeoutMs, handler, onFinish));
            }
        }

        // MARK: Test helpers

        /// <summary>
        /// Deliver a synthetic query to every queryable registered on <paramref name="keyExpr"/> and collect
        /// the successful reply payloads, polling up to 1 s until every handler replied.
        /// </summary>
        public async Task<List<byte[]>> DeliverQueryAsync(string keyExpr, byte[] payload, byte[]? attachment = null)
        {
            List<Action<IZenohQueryHandle>> handlers;
            lock (_lock) handlers = _queryableDeclarations.Where(q => q.Key == keyExpr).Select(q => q.Handler).ToList();
            if (handlers.Count == 0) return new List<byte[]>();

            var replies = new List<MockQueryHandle.ReplyRecord>();
            var replyLock = new object();
            foreach (var handler in handlers)
            {
                var q = new MockQueryHandle(keyExpr, payload, attachment, reply =>
                {
                    lock (replyLock) replies.Add(reply);
                });
                lock (_lock) _deliveredQueries.Add(q);
                handler(q);
            }
            var sw = Stopwatch.StartNew();
            while (sw.Elapsed < TimeSpan.FromSeconds(1))
            {
                lock (replyLock)
                {
                    if (replies.Count >= handlers.Count)
                        return replies.Where(r => r.IsSuccess).Select(r => r.Payload!).ToList();
                }
                await Task.Delay(5).ConfigureAwait(false);
            }
            lock (replyLock) return replies.Where(r => r.IsSuccess).Select(r => r.Payload!).ToList();
        }

        /// <summary>Deliver a synthetic sample to every subscriber registered on <paramref name="keyExpr"/>.</summary>
        public void DeliverSubscriberSample(string keyExpr, byte[] payload, byte[]? attachment)
        {
            List<Action<ZenohSample>> handlers;
            lock (_lock) handlers = _subscriptions.Where(s => s.Key == keyExpr).Select(s => s.Handler).ToList();
            var sample = new ZenohSample(keyExpr, payload, attachment);
            foreach (var handler in handlers) handler(sample);
        }

        /// <summary>Deliver a sample to all subscriber handlers registered on <paramref name="key"/>.</summary>
        public void Deliver(ZenohSample sample, string key)
        {
            List<Action<ZenohSample>> handlers;
            lock (_lock) handlers = _subscriptions.Where(s => s.Key == key).Select(s => s.Handler).ToList();
            foreach (var handler in handlers) handler(sample);
        }

        /// <summary>
        /// Deliver a synthetic query to the most recently declared queryable whose key prefix matches;
        /// replies are recorded into LastQueryReplyPayload / LastQueryReplyError.
        /// </summary>
        public void DeliverQueryToQueryable(string keyExpr, byte[] payload, byte[]? attachment)
        {
            (string Key, Action<IZenohQueryHandle> Handler)? target;
            lock (_lock)
            {
                var matching = _queryableDeclarations
                    .Where(q => keyExpr.StartsWith(q.Key, StringComparison.Ordinal) || q.Key.StartsWith(keyExpr, StringComparison.Ordinal))
                    .ToList();
                if (matching.Count > 0) target = matching[matching.Count - 1];
                else if (_queryableDeclarations.Count > 0) target = _queryableDeclarations[_queryableDeclarations.Count - 1];
                else target = null;
            }
            if (target == null) return;
            var query = new MockQueryHandle(keyExpr, payload, attachment, reply =>
            {
                lock (_lock)
                {
                    if (reply.IsSuccess) _lastQueryReplyPayload = reply.Payload;
                    else _lastQueryReplyError = reply.Message;
                    _queryReplied = true;
                }
            });
            lock (_lock) _deliveredQueries.Add(query);
            target.Value.Handler(query);
        }

        /// <summary>Poll until a queryable reply has been recorded or the timeout elapses.</summary>
        public async Task AwaitQueryReplyAsync(TimeSpan timeout)
        {
            var sw = Stopwatch.StartNew();
            while (sw.Elapsed < timeout)
            {
                lock (_lock)
                {
                    if (_queryReplied) return;
                }
                await Task.Delay(5).ConfigureAwait(false);
            }
            throw new TimeoutException("awaitQueryReply timed out");
        }

        /// <summary>Script the next Get to return <paramref name="payload"/> before firing onFinish.</summary>
        public void ScriptGetReply(byte[] payload, bool isError)
        {
            lock (_lock) _getScripts.Enqueue((payload, isError));
        }

        /// <summary>Script the next Get to fire only onFinish (timeout).</summary>
        public void ScriptGetTimeout()
        {
            lock (_lock) _getScripts.Enqueue((null, false));
        }
    }

    internal sealed class MockPublisherHandle : IZenohPublisherHandle
    {
        public string KeyExpr { get; }
        private readonly WeakReference<MockZenohClient> _client;
        private readonly object _lock = new object();
        private bool? _matching = false;
        private int _closeCount;

        public MockPublisherHandle(string keyExpr, MockZenohClient client)
        {
            KeyExpr = keyExpr;
            _client = new WeakReference<MockZenohClient>(client);
        }

        public bool? Matching
        {
            get { lock (_lock) return _matching; }
            set { lock (_lock) _matching = value; }
        }

        public int CloseCount { get { lock (_lock) return _closeCount; } }

        public void Put(byte[] payload, byte[]? attachment)
        {
            if (!_client.TryGetTarget(out var client))
                throw new ZenohException(ZenohErrorKind.PutFailed, "mock client released");
            client.RecordPublisherPut(KeyExpr, payload, attachment);
        }

        public bool? MatchingStatus() => Matching;

        public void Close()
        {
            lock (_lock) _closeCount += 1;
        }
    }

    internal sealed class MockSubscriberHandle : IZenohSubscriberHandle
    {
        private readonly object _lock = new object();
        private int _closeCount;
        public int CloseCount { get { lock (_lock) return _closeCount; } }

        public void Close()
        {
            lock (_lock) _closeCount += 1;
        }
    }

    internal sealed class MockLivelinessTokenHandle : IZenohLivelinessTokenHandle
    {
        private readonly object _lock = new object();
        private int _closeCount;
        public int CloseCount { get { lock (_lock) return _closeCount; } }

        public void Close()
        {
            lock (_lock) _closeCount += 1;
        }
    }

    internal sealed class MockQueryableHandle : IZenohQueryableHandle
    {
        private readonly object _lock = new object();
        private int _closeCount;
        public int CloseCount { get { lock (_lock) return _closeCount; } }

        public void Close()
        {
            lock (_lock) _closeCount += 1;
        }
    }

    /// <summary>Synthetic in-process query handle; replies are reported through the recorder.</summary>
    internal sealed class MockQueryHandle : IZenohQueryHandle
    {
        internal sealed class ReplyRecord
        {
            public bool IsSuccess { get; }
            public byte[]? Payload { get; }
            public string? Message { get; }

            private ReplyRecord(bool ok, byte[]? payload, string? message)
            {
                IsSuccess = ok;
                Payload = payload;
                Message = message;
            }

            public static ReplyRecord Success(byte[] payload) => new ReplyRecord(true, payload, null);
            public static ReplyRecord Failure(string message) => new ReplyRecord(false, null, message);
        }

        public string KeyExpr { get; }
        public byte[] Payload { get; }
        public byte[]? Attachment { get; }

        private readonly Action<ReplyRecord> _recorder;
        private readonly object _lock = new object();
        private bool _consumed;
        private byte[]? _replyAttachment;

        public MockQueryHandle(string keyExpr, byte[] payload, byte[]? attachment, Action<ReplyRecord> recorder)
        {
            KeyExpr = keyExpr;
            Payload = payload;
            Attachment = attachment;
            _recorder = recorder;
        }

        /// <summary>The attachment of the successful reply, once one was sent.</summary>
        public byte[]? ReplyAttachment { get { lock (_lock) return _replyAttachment; } }

        public void Reply(byte[] payload, byte[]? attachment)
        {
            Claim();
            lock (_lock) _replyAttachment = attachment;
            _recorder(ReplyRecord.Success(payload));
        }

        public void ReplyError(string message)
        {
            Claim();
            _recorder(ReplyRecord.Failure(message));
        }

        private void Claim()
        {
            lock (_lock)
            {
                if (_consumed) throw new ZenohException(ZenohErrorKind.InvalidParameter, "query handle already consumed");
                _consumed = true;
            }
        }
    }

    /// <summary>A recorded GetHistory (or held liveliness) call; the test drives its replies and its end.</summary>
    internal sealed class MockHistoryQuery
    {
        public string KeyExpr { get; }
        public string Parameters { get; }
        public uint TimeoutMs { get; }
        private readonly Action<ZenohReply> _handler;
        private readonly Action _onFinish;

        public MockHistoryQuery(string keyExpr, string parameters, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish)
        {
            KeyExpr = keyExpr;
            Parameters = parameters;
            TimeoutMs = timeoutMs;
            _handler = handler;
            _onFinish = onFinish;
        }

        public void Reply(ZenohSample sample) => _handler(ZenohReply.Success(sample));

        public void ReplyError(string message) =>
            _handler(ZenohReply.Failure(new ZenohException(ZenohErrorKind.QueryReplyError, message)));

        public void Finish() => _onFinish();
    }

    /// <summary>
    /// Zenoh key-expression matching for the mock: <c>*</c> matches one chunk, <c>**</c> any number of
    /// chunks (including none); other chunks match verbatim.
    /// </summary>
    internal static class MockKeyExprMatcher
    {
        public static bool Matches(string pattern, string key) =>
            Match(pattern.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries), 0,
                key.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries), 0);

        private static bool Match(string[] p, int pi, string[] k, int ki)
        {
            if (pi == p.Length) return ki == k.Length;
            var head = p[pi];
            if (head == "**")
            {
                for (int t = ki; t <= k.Length; t++)
                    if (Match(p, pi + 1, k, t)) return true;
                return false;
            }
            if (ki == k.Length) return false;
            if (head != "*" && head != k[ki]) return false;
            return Match(p, pi + 1, k, ki + 1);
        }
    }
}
