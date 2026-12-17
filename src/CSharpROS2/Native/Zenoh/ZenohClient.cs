// Port of swift-ros2 Sources/SwiftROS2Zenoh/ZenohClient.swift
// The default IZenohClient implementation, over the zenoh-pico C bridge (csros2_zenoh).
//
// Native callbacks land in the static [MonoPInvokeCallback] methods of ZenohCallbacks, whose
// delegates are rooted in static fields. Each entity's managed context travels as a
// GCHandle IntPtr; no exception ever escapes into native code.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using CSharpROS2.Transport;

namespace CSharpROS2.Native.Zenoh
{
    // MARK: - Declared Publisher

    /// <summary>A declared zenoh-pico publisher; reports whether any subscriber matches it.</summary>
    internal sealed unsafe class ZenohDeclaredPublisher : IZenohPublisherHandle
    {
        private IntPtr _handle;
        private readonly ZenohClient _session;
        private readonly object _lock = new object();

        internal ZenohDeclaredPublisher(IntPtr handle, ZenohClient session)
        {
            _handle = handle;
            _session = session;
        }

        public void Put(byte[] payload, byte[]? attachment)
        {
            sbyte result;
            lock (_lock)
            {
                if (_handle == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.PutFailed, "Publisher closed");
                var sess = _session.SessionHandle;
                if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.PutFailed, "Session not open");
                fixed (byte* p = payload)
                fixed (byte* a = attachment)
                {
                    result = ZenohNative.zenoh_publisher_put(sess, _handle, p, (UIntPtr)payload.Length,
                        attachment == null ? null : a, (UIntPtr)(attachment?.Length ?? 0));
                }
            }
            if (result == ZenohNative.ErrorSessionClosed)
            {
                // Router connection lost.
                _session.MarkSessionLost();
                throw new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");
            }
            if (result == ZenohNative.ErrorTransportLost)
            {
                // The session lost its router but is still open: keep it so that Close() can release it.
                throw new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");
            }
            if (result < 0) throw new ZenohException(ZenohErrorKind.PutFailed, $"Error code: {result}");
        }

        /// <summary>Takes only this publisher's lock; null when the session lost its router.</summary>
        public bool? MatchingStatus()
        {
            lock (_lock)
            {
                if (_handle == IntPtr.Zero) return null;
                byte matching = 0;
                return ZenohNative.zenoh_publisher_matching_status(_handle, &matching) == 0 ? matching != 0 : (bool?)null;
            }
        }

        /// <summary>
        /// Takes the handle out under the lock and undeclares outside it: undeclaring a publisher with a
        /// heartbeat waits for the session thread, whose handler may be about to publish here.
        /// </summary>
        public void Close()
        {
            IntPtr h;
            lock (_lock)
            {
                h = _handle;
                _handle = IntPtr.Zero;
            }
            if (h == IntPtr.Zero) return;
            var result = ZenohNative.zenoh_undeclare_publisher(&h);
            if (result < 0) throw new ZenohException(ZenohErrorKind.InternalError, $"Publisher undeclare failed: {result}");
        }
    }

    // MARK: - Subscriber

    internal sealed class SubscriberContext
    {
        public readonly Action<ZenohSample> Handler;

        public SubscriberContext(Action<ZenohSample> handler) => Handler = handler;
    }

    /// <summary>An active subscription.</summary>
    internal sealed unsafe class ZenohSubscriber : IZenohSubscriberHandle
    {
        private IntPtr _handle;
        private readonly ZenohClient _session;
        private GCHandle _context;
        private readonly object _lock = new object();

        internal ZenohSubscriber(IntPtr handle, ZenohClient session, GCHandle context)
        {
            _handle = handle;
            _session = session;
            _context = context;
        }

        /// <summary>
        /// Only one caller undeclares: an undeclare from another thread waits for the handler call in
        /// progress, and that handler may close this subscription too.
        /// </summary>
        public void Close()
        {
            IntPtr h;
            lock (_lock)
            {
                h = _handle;
                _handle = IntPtr.Zero;
            }
            if (h == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Subscriber already closed");

            var sess = _session.SessionHandle;
            // Deviation from Swift: the context is released only once the native side is known to be
            // done with it (a successful undeclare); otherwise a late callback could reach a freed handle.
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Session is no longer valid");
            var result = ZenohNative.zenoh_undeclare_subscriber(sess, &h);
            if (result < 0) throw new ZenohException(ZenohErrorKind.UnsubscribeFailed, $"Error code: {result}");
            if (_context.IsAllocated) _context.Free();
        }
    }

    // MARK: - Liveliness Token

    /// <summary>An active liveliness token for ROS 2 discovery.</summary>
    internal sealed unsafe class LivelinessToken : IZenohLivelinessTokenHandle
    {
        private IntPtr _handle;
        private readonly ZenohClient _session;
        private readonly object _lock = new object();

        internal LivelinessToken(IntPtr handle, ZenohClient session)
        {
            _handle = handle;
            _session = session;
        }

        public void Close()
        {
            lock (_lock)
            {
                if (_handle == IntPtr.Zero)
                    throw new ZenohException(ZenohErrorKind.InternalError, "Liveliness token already closed");
                var sess = _session.SessionHandle;
                if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Session is no longer valid");
                var h = _handle;
                var result = ZenohNative.zenoh_undeclare_liveliness_token(sess, &h);
                if (result < 0)
                    throw new ZenohException(ZenohErrorKind.InternalError,
                        $"Failed to undeclare liveliness token: error code {result}");
                _handle = IntPtr.Zero;
            }
        }
    }

    // MARK: - Zenoh Client

    /// <summary>
    /// Default <see cref="IZenohClient"/>, backed by zenoh-pico via the csros2_zenoh bridge.
    /// Not safe for concurrent Open / Close; the tracked-resource lists are lock-protected.
    /// </summary>
    internal sealed unsafe class ZenohClient : IZenohClient, IDisposable
    {
        private IntPtr _session;
        private readonly List<ZenohDeclaredPublisher> _declaredPublishers = new List<ZenohDeclaredPublisher>();
        private readonly List<ZenohSubscriber> _subscribers = new List<ZenohSubscriber>();
        private readonly List<LivelinessToken> _livelinessTokens = new List<LivelinessToken>();
        private readonly List<ZenohQueryable> _queryables = new List<ZenohQueryable>();
        private readonly object _resourceLock = new object();

        internal IntPtr SessionHandle => Volatile.Read(ref _session);

        /// <summary>The largest message zenoh-pico reassembles from fragments.</summary>
        public static ulong MaxFragmentedMessageSize => ZenohNative.zenoh_max_fragmented_message_size().ToUInt64();

        // MARK: Session Management

        /// <summary>Opens a Zenoh session, e.g. <c>tcp/127.0.0.1:7447</c>.</summary>
        public void Open(string locator)
        {
            if (SessionHandle != IntPtr.Zero)
                throw new ZenohException(ZenohErrorKind.SessionCreationFailed, "Session already open");
            Debug.WriteLine($"[Zenoh] Opening session with locator: {locator}");

            IntPtr sessionPtr = IntPtr.Zero;
            sbyte result;
            fixed (byte* l = ZenohNative.Utf8(locator))
            {
                result = ZenohNative.zenoh_open_session(l, &sessionPtr);
            }
            if (result < 0 || sessionPtr == IntPtr.Zero)
            {
                throw new ZenohException(ZenohErrorKind.SessionCreationFailed,
                    $"Connection failed (error code: {result}). Please verify:\n"
                    + "• Router address and port\n"
                    + "• Network connectivity\n"
                    + "• Local Network permission is enabled in Settings");
            }
            Volatile.Write(ref _session, sessionPtr);
        }

        /// <summary>Closes the session and every resource it tracks.</summary>
        public void Close()
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.SessionCloseFailed, "Session not open");

            List<ZenohDeclaredPublisher> publishers;
            List<LivelinessToken> tokens;
            List<ZenohSubscriber> subscribers;
            List<ZenohQueryable> queryables;
            lock (_resourceLock)
            {
                publishers = new List<ZenohDeclaredPublisher>(_declaredPublishers);
                tokens = new List<LivelinessToken>(_livelinessTokens);
                subscribers = new List<ZenohSubscriber>(_subscribers);
                queryables = new List<ZenohQueryable>(_queryables);
                _declaredPublishers.Clear();
                _livelinessTokens.Clear();
                _subscribers.Clear();
                _queryables.Clear();
            }

            // Publishers before the tokens and the session.
            foreach (var p in publishers) TryIgnore(p.Close);
            foreach (var t in tokens) TryIgnore(t.Close);
            foreach (var s in subscribers) TryIgnore(s.Close);
            foreach (var q in queryables) TryIgnore(q.Close);

            var mutable = sess;
            var result = ZenohNative.zenoh_close_session(&mutable);
            if (result < 0) throw new ZenohException(ZenohErrorKind.SessionCloseFailed, $"Error code: {result}");
            Volatile.Write(ref _session, IntPtr.Zero);
        }

        public void Dispose()
        {
            if (SessionHandle != IntPtr.Zero) TryIgnore(Close);
        }

        private static void TryIgnore(Action action)
        {
            try
            {
                action();
            }
            catch
            {
                // Swift `try?`
            }
        }

        /// <summary>The session ID as 32 hex characters.</summary>
        public string GetSessionId()
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Session not open");
            var buffer = stackalloc byte[33]; // 32 hex chars + null terminator
            for (int i = 0; i < 33; i++) buffer[i] = 0;
            var result = ZenohNative.zenoh_get_session_id(sess, buffer, (UIntPtr)33);
            if (result < 0)
                throw new ZenohException(ZenohErrorKind.InternalError, $"Failed to get session ID: error code {result}");
            return ZenohNative.FromUtf8(buffer);
        }

        /// <summary>False when not open, stale after sleep/wake, or the router is gone.</summary>
        public bool IsSessionHealthy()
        {
            var sess = SessionHandle;
            return sess != IntPtr.Zero && ZenohNative.zenoh_is_session_healthy(sess) != 0;
        }

        /// <summary>Drops the session after zenoh-pico reported it closed (router lost).</summary>
        internal void MarkSessionLost() => Volatile.Write(ref _session, IntPtr.Zero);

        // MARK: Publishers

        /// <summary>
        /// Declares a publisher. <c>CacheDepth &gt; 0</c> declares an advanced (TRANSIENT_LOCAL) publisher;
        /// a build without advanced publication falls back to a plain one.
        /// </summary>
        public IZenohPublisherHandle DeclarePublisher(string keyExpr, ZenohPublisherOptions options)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.KeyExprDeclarationFailed, "Session not open");
            IntPtr publisherPtr = IntPtr.Zero;
            sbyte result;
            byte block = options.BlockOnCongestion ? (byte)1 : (byte)0;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            {
                result = options.CacheDepth > 0
                    ? ZenohNative.zenoh_declare_advanced_publisher(sess, k, (UIntPtr)options.CacheDepth,
                        options.HeartbeatMs, block, &publisherPtr)
                    : ZenohNative.zenoh_declare_publisher(sess, k, block, &publisherPtr);
            }
            if (result == ZenohNative.MatchingUnknown && options.CacheDepth > 0)
            {
                // No advanced publication in this build.
                return DeclarePublisher(keyExpr, new ZenohPublisherOptions(options.BlockOnCongestion));
            }
            if (result < 0 || publisherPtr == IntPtr.Zero)
                throw new ZenohException(ZenohErrorKind.KeyExprDeclarationFailed,
                    $"Publisher declaration failed, error code: {result}");
            var publisher = new ZenohDeclaredPublisher(publisherPtr, this);
            lock (_resourceLock) _declaredPublishers.Add(publisher);
            return publisher;
        }

        // MARK: Subscription

        public IZenohSubscriberHandle Subscribe(string keyExpr, Action<ZenohSample> handler)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.SubscribeFailed, "Session not open");
            var context = GCHandle.Alloc(new SubscriberContext(handler));
            IntPtr subscriberPtr = IntPtr.Zero;
            sbyte result;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            {
                result = ZenohNative.zenoh_declare_subscriber(sess, k, ZenohCallbacks.SubscriberPtr,
                    GCHandle.ToIntPtr(context), &subscriberPtr);
            }
            if (result < 0 || subscriberPtr == IntPtr.Zero)
            {
                context.Free();
                throw new ZenohException(ZenohErrorKind.SubscribeFailed, $"Error code: {result}");
            }
            var subscriber = new ZenohSubscriber(subscriberPtr, this, context);
            lock (_resourceLock) _subscribers.Add(subscriber);
            return subscriber;
        }

        // MARK: Liveliness Tokens

        public IZenohLivelinessTokenHandle DeclareLivelinessToken(string keyExpr)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Session not open");
            IntPtr tokenPtr = IntPtr.Zero;
            sbyte result;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            {
                result = ZenohNative.zenoh_declare_liveliness_token(sess, k, &tokenPtr);
            }
            if (result < 0 || tokenPtr == IntPtr.Zero)
                throw new ZenohException(ZenohErrorKind.InternalError,
                    $"Failed to declare liveliness token: error code {result}");
            var token = new LivelinessToken(tokenPtr, this);
            lock (_resourceLock) _livelinessTokens.Add(token);
            return token;
        }

        // MARK: Queryable

        public IZenohQueryableHandle DeclareQueryable(string keyExpr, Action<IZenohQueryHandle> handler)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InvalidParameter, "Session not open");
            var queryableContext = new QueryableContext(handler);
            var context = GCHandle.Alloc(queryableContext);
            IntPtr queryablePtr = IntPtr.Zero;
            sbyte result;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            {
                result = ZenohNative.zenoh_declare_queryable(sess, k, ZenohCallbacks.QueryablePtr,
                    GCHandle.ToIntPtr(context), &queryablePtr);
            }
            if (result < 0 || queryablePtr == IntPtr.Zero)
            {
                context.Free();
                throw new ZenohException(ZenohErrorKind.InternalError, $"Failed to declare queryable: error code {result}");
            }
            var queryable = new ZenohQueryable(queryablePtr, this, context, queryableContext.Outstanding);
            lock (_resourceLock) _queryables.Add(queryable);
            return queryable;
        }

        // MARK: Get

        /// <summary>Issues a query (service client side). <paramref name="onFinish"/> fires exactly once.</summary>
        public void Get(string keyExpr, byte[]? payload, byte[]? attachment, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InvalidParameter, "Session not open");
            var context = GCHandle.Alloc(new GetContext(handler, onFinish));
            sbyte result;
            var hasPayload = payload != null && payload.Length > 0;
            var hasAttachment = attachment != null && attachment.Length > 0;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            fixed (byte* p = payload)
            fixed (byte* a = attachment)
            {
                // The bridge fires the finish callback (which frees the context) on every path
                // after its argument checks, failures included.
                result = ZenohNative.zenoh_get(sess, k,
                    hasPayload ? p : null, (UIntPtr)(hasPayload ? payload!.Length : 0),
                    hasAttachment ? a : null, (UIntPtr)(hasAttachment ? attachment!.Length : 0),
                    timeoutMs, ZenohCallbacks.GetReplyPtr, ZenohCallbacks.GetFinishPtr, GCHandle.ToIntPtr(context));
            }
            ThrowIfGetFailed(result);
        }

        public void GetHistory(string keyExpr, string parameters, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InvalidParameter, "Session not open");
            var context = GCHandle.Alloc(new GetContext(handler, onFinish));
            sbyte result;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            fixed (byte* prm = ZenohNative.Utf8(parameters))
            {
                result = ZenohNative.zenoh_get_history(sess, k, prm, timeoutMs, ZenohCallbacks.GetReplyPtr,
                    ZenohCallbacks.GetFinishPtr, GCHandle.ToIntPtr(context));
            }
            ThrowIfGetFailed(result);
        }

        private void ThrowIfGetFailed(sbyte result)
        {
            if (result >= 0) return;
            // The bridge has already fired the finish callback, which freed the context.
            if (result == ZenohNative.ErrorSessionClosed)
            {
                MarkSessionLost();
                throw new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");
            }
            if (result == ZenohNative.ErrorTransportLost)
                throw new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");
            throw new ZenohException(ZenohErrorKind.InternalError, $"zenoh_get failed: error code {result}");
        }

        // MARK: Liveliness Queries

        /// <summary>
        /// Query the liveliness tokens matching <paramref name="keyExpr"/>. zenoh-pico finishes a liveliness
        /// query when the router has sent the current tokens, not at <paramref name="timeoutMs"/>.
        /// </summary>
        public void LivelinessGet(string keyExpr, uint timeoutMs, Action<ZenohReply> handler, Action onFinish)
        {
            var sess = SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InvalidParameter, "Session not open");
            var context = GCHandle.Alloc(new GetContext(handler, onFinish));
            sbyte result;
            fixed (byte* k = ZenohNative.Utf8(keyExpr))
            {
                result = ZenohNative.zenoh_liveliness_get(sess, k, timeoutMs, ZenohCallbacks.GetReplyPtr,
                    ZenohCallbacks.GetFinishPtr, GCHandle.ToIntPtr(context));
            }
            if (result < 0)
            {
                if (result == ZenohNative.ErrorTransportLost || result == ZenohNative.ErrorSessionClosed)
                    throw new ZenohException(ZenohErrorKind.SessionDisconnected, "Router connection lost");
                throw new ZenohException(ZenohErrorKind.InternalError, $"zenoh_liveliness_get failed: error code {result}");
            }
        }
    }

    // MARK: - Queryable / Query / Get (Services)

    internal sealed class QueryableContext
    {
        public readonly Action<IZenohQueryHandle> Handler;
        public readonly OutstandingQueries Outstanding = new OutstandingQueries();

        public QueryableContext(Action<IZenohQueryHandle> handler) => Handler = handler;
    }

    /// <summary>
    /// The queries of one queryable that managed code still holds a <c>zenoh_query_t*</c> for.
    /// <c>zenoh_undeclare_queryable</c> frees every unanswered query, so closing the queryable first takes
    /// the pointer away from each handle listed here. The lock is never held across a bridge call.
    /// </summary>
    internal sealed class OutstandingQueries
    {
        private readonly object _lock = new object();
        private bool _closed;
        private long _nextId;
        private readonly Dictionary<long, WeakReference<QueryHandleImpl>> _handles =
            new Dictionary<long, WeakReference<QueryHandleImpl>>();

        /// <summary>Lists <paramref name="handle"/>; false when the queryable is already closing.</summary>
        public bool Register(QueryHandleImpl handle)
        {
            lock (_lock)
            {
                if (_closed) return false;
                // Handles dropped without a reply (Swift's deinit unregister) are pruned here.
                if (_handles.Count > 0 && _handles.Count % 64 == 0)
                {
                    var dead = new List<long>();
                    foreach (var pair in _handles)
                        if (!pair.Value.TryGetTarget(out _)) dead.Add(pair.Key);
                    foreach (var id in dead) _handles.Remove(id);
                }
                handle.OutstandingId = ++_nextId;
                _handles[handle.OutstandingId] = new WeakReference<QueryHandleImpl>(handle);
                return true;
            }
        }

        public void Unregister(long id)
        {
            lock (_lock) _handles.Remove(id);
        }

        /// <summary>Marks the queryable closing and returns the handles to invalidate.</summary>
        public List<QueryHandleImpl> Close()
        {
            lock (_lock)
            {
                _closed = true;
                var live = new List<QueryHandleImpl>();
                foreach (var weak in _handles.Values)
                    if (weak.TryGetTarget(out var h)) live.Add(h);
                _handles.Clear();
                return live;
            }
        }

        /// <summary>Number of listed live handles (tests only).</summary>
        public int Count
        {
            get
            {
                lock (_lock)
                {
                    int n = 0;
                    foreach (var weak in _handles.Values)
                        if (weak.TryGetTarget(out _)) n++;
                    return n;
                }
            }
        }
    }

    /// <summary>
    /// <see cref="IZenohQueryHandle"/> backed by a <c>zenoh_query_t*</c>. The bridge frees the query exactly
    /// once: on the first reply / reply-error, or when the queryable is undeclared. The lock is held for the
    /// whole bridge call, and <see cref="Invalidate"/> takes it too.
    /// </summary>
    internal sealed unsafe class QueryHandleImpl : IZenohQueryHandle
    {
        public string KeyExpr { get; }
        public byte[] Payload { get; }
        public byte[]? Attachment { get; }

        internal long OutstandingId;
        private readonly object _lock = new object();
        private IntPtr _query;
        private readonly OutstandingQueries _outstanding;

        internal QueryHandleImpl(IntPtr query, string keyExpr, byte[] payload, byte[]? attachment,
            OutstandingQueries outstanding)
        {
            _query = query;
            KeyExpr = keyExpr;
            Payload = payload;
            Attachment = attachment;
            _outstanding = outstanding;
        }

        /// <summary>Takes the query pointer away without consuming it (the undeclare frees it).</summary>
        internal void Invalidate()
        {
            lock (_lock) _query = IntPtr.Zero;
        }

        private delegate sbyte Consumer(IntPtr query);

        private sbyte Consume(Consumer body)
        {
            lock (_lock)
            {
                var handle = _query;
                if (handle == IntPtr.Zero)
                    throw new ZenohException(ZenohErrorKind.InvalidParameter,
                        "query already replied, or its queryable is closed");
                // Consumed up-front: the C call frees the query whether it succeeds or fails.
                _query = IntPtr.Zero;
                try
                {
                    return body(handle);
                }
                finally
                {
                    _outstanding.Unregister(OutstandingId);
                }
            }
        }

        public void Reply(byte[] payload, byte[]? attachment)
        {
            var result = Consume(handle =>
            {
                fixed (byte* p = payload)
                fixed (byte* a = attachment)
                {
                    return ZenohNative.zenoh_query_reply(handle, p, (UIntPtr)payload.Length,
                        attachment == null ? null : a, (UIntPtr)(attachment?.Length ?? 0));
                }
            });
            if (result < 0)
                throw new ZenohException(ZenohErrorKind.InternalError, $"zenoh_query_reply failed: error code {result}");
        }

        public void ReplyError(string message)
        {
            var bytes = ZenohNative.Utf8(message);
            var result = Consume(handle =>
            {
                fixed (byte* m = bytes)
                {
                    return ZenohNative.zenoh_query_reply_err(handle, m, (UIntPtr)(bytes.Length - 1));
                }
            });
            if (result < 0)
                throw new ZenohException(ZenohErrorKind.InternalError,
                    $"zenoh_query_reply_err failed: error code {result}");
        }
    }

    /// <summary>A declared queryable. Mirrors <see cref="ZenohSubscriber"/>.</summary>
    internal sealed unsafe class ZenohQueryable : IZenohQueryableHandle
    {
        private IntPtr _handle;
        private readonly ZenohClient _session;
        private GCHandle _context;
        private readonly object _lock = new object();
        private readonly OutstandingQueries _outstanding;

        internal ZenohQueryable(IntPtr handle, ZenohClient session, GCHandle context, OutstandingQueries outstanding)
        {
            _handle = handle;
            _session = session;
            _context = context;
            _outstanding = outstanding;
        }

        /// <summary>Number of queries managed code still holds a pointer for (tests only).</summary>
        internal int OutstandingQueryCount => _outstanding.Count;

        public void Close()
        {
            IntPtr h;
            lock (_lock)
            {
                h = _handle;
                _handle = IntPtr.Zero;
            }
            if (h == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Queryable already closed");

            // The undeclare frees every unanswered query: take the pointers away first. This waits for
            // replies in progress and makes later ones throw.
            foreach (var query in _outstanding.Close()) query.Invalidate();

            var sess = _session.SessionHandle;
            if (sess == IntPtr.Zero) throw new ZenohException(ZenohErrorKind.InternalError, "Session is no longer valid");
            var result = ZenohNative.zenoh_undeclare_queryable(sess, &h);
            if (result < 0)
                throw new ZenohException(ZenohErrorKind.InternalError, $"Failed to undeclare queryable: error code {result}");
            if (_context.IsAllocated) _context.Free();
        }
    }

    internal sealed class GetContext
    {
        public readonly Action<ZenohReply> Handler;
        public readonly Action OnFinish;

        public GetContext(Action<ZenohReply> handler, Action onFinish)
        {
            Handler = handler;
            OnFinish = onFinish;
        }
    }

    // MARK: - Native callbacks

    /// <summary>
    /// The static entry points native code calls. Their delegates live in static fields so the GC never
    /// collects them; exceptions are caught and reported, never propagated into native code.
    /// </summary>
    internal static unsafe class ZenohCallbacks
    {
        private static readonly ZenohNative.SubscriberCallback SubscriberDelegate = OnSubscriberSample;
        private static readonly ZenohNative.QueryableCallback QueryableDelegate = OnQuery;
        private static readonly ZenohNative.GetReplyCallback GetReplyDelegate = OnGetReply;
        private static readonly ZenohNative.GetFinishCallback GetFinishDelegate = OnGetFinish;

        internal static readonly IntPtr SubscriberPtr = Marshal.GetFunctionPointerForDelegate(SubscriberDelegate);
        internal static readonly IntPtr QueryablePtr = Marshal.GetFunctionPointerForDelegate(QueryableDelegate);
        internal static readonly IntPtr GetReplyPtr = Marshal.GetFunctionPointerForDelegate(GetReplyDelegate);
        internal static readonly IntPtr GetFinishPtr = Marshal.GetFunctionPointerForDelegate(GetFinishDelegate);

        private static void Report(string where, Exception e) =>
            Trace.TraceError($"csharp-ros2: exception in zenoh {where} callback: {e}");

        [AOT.MonoPInvokeCallback(typeof(ZenohNative.SubscriberCallback))]
        private static void OnSubscriberSample(byte* keyexpr, byte* payload, UIntPtr payloadLen, byte* attachment,
            UIntPtr attachmentLen, IntPtr context)
        {
            try
            {
                if (context == IntPtr.Zero) return;
                if (!(GCHandle.FromIntPtr(context).Target is SubscriberContext ctx)) return;
                var sample = new ZenohSample(ZenohNative.FromUtf8(keyexpr), ZenohNative.Copy(payload, payloadLen),
                    ZenohNative.CopyOptional(attachment, attachmentLen));
                ctx.Handler(sample);
            }
            catch (Exception e)
            {
                Report("subscriber", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(ZenohNative.QueryableCallback))]
        private static void OnQuery(IntPtr query, byte* keyexpr, byte* payload, UIntPtr payloadLen, byte* attachment,
            UIntPtr attachmentLen, IntPtr context)
        {
            try
            {
                if (query == IntPtr.Zero || context == IntPtr.Zero) return;
                if (!(GCHandle.FromIntPtr(context).Target is QueryableContext ctx)) return;
                var handle = new QueryHandleImpl(query, ZenohNative.FromUtf8(keyexpr), ZenohNative.Copy(payload, payloadLen),
                    ZenohNative.CopyOptional(attachment, attachmentLen), ctx.Outstanding);
                // The queryable is closing: its undeclare frees this query.
                if (!ctx.Outstanding.Register(handle)) handle.Invalidate();
                ctx.Handler(handle);
            }
            catch (Exception e)
            {
                Report("queryable", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(ZenohNative.GetReplyCallback))]
        private static void OnGetReply(byte* keyexpr, byte* payload, UIntPtr payloadLen, byte* attachment,
            UIntPtr attachmentLen, byte isError, IntPtr context)
        {
            try
            {
                if (context == IntPtr.Zero) return;
                if (!(GCHandle.FromIntPtr(context).Target is GetContext ctx)) return;
                var data = ZenohNative.Copy(payload, payloadLen);
                if (isError != 0)
                {
                    var message = Encoding.UTF8.GetString(data);
                    ctx.Handler(ZenohReply.Failure(new ZenohException(ZenohErrorKind.QueryReplyError, message)));
                }
                else
                {
                    ctx.Handler(ZenohReply.Success(new ZenohSample(ZenohNative.FromUtf8(keyexpr), data,
                        ZenohNative.CopyOptional(attachment, attachmentLen))));
                }
            }
            catch (Exception e)
            {
                Report("get reply", e);
            }
        }

        /// <summary>Fires exactly once per get; releases the context.</summary>
        [AOT.MonoPInvokeCallback(typeof(ZenohNative.GetFinishCallback))]
        private static void OnGetFinish(IntPtr context)
        {
            if (context == IntPtr.Zero) return;
            GCHandle handle;
            try
            {
                handle = GCHandle.FromIntPtr(context);
            }
            catch (Exception e)
            {
                Report("get finish", e);
                return;
            }
            try
            {
                (handle.Target as GetContext)?.OnFinish();
            }
            catch (Exception e)
            {
                Report("get finish", e);
            }
            finally
            {
                try
                {
                    handle.Free();
                }
                catch (Exception e)
                {
                    Report("get finish", e);
                }
            }
        }
    }
}
