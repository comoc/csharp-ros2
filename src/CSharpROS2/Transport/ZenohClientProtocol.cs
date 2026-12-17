// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohClientProtocol.swift
// Protocol abstraction for the Zenoh C-FFI bridge. `ZenohTransportSession` talks to Zenoh
// through it, so unit tests can drive it with a mock. `ZenohClient`
// (CSharpROS2.Native.Zenoh) is the production implementation.

using System;

namespace CSharpROS2.Transport
{
    // MARK: - Handle Protocols

    /// <summary>Handle to a Zenoh subscriber.</summary>
    internal interface IZenohSubscriberHandle
    {
        void Close();
    }

    /// <summary>Handle to a Zenoh liveliness token.</summary>
    internal interface IZenohLivelinessTokenHandle
    {
        void Close();
    }

    /// <summary>Handle to a declared Zenoh queryable (Service Server side).</summary>
    internal interface IZenohQueryableHandle
    {
        void Close();
    }

    /// <summary>Handle to a declared Zenoh publisher.</summary>
    internal interface IZenohPublisherHandle
    {
        void Put(byte[] payload, byte[]? attachment);

        /// <summary>
        /// True when a subscriber matches, false when none does, null when the build cannot tell,
        /// the publisher is closed, or its session has lost its router.
        /// </summary>
        bool? MatchingStatus();

        void Close();
    }

    /// <summary>
    /// A live in-flight Zenoh query held by the C bridge until reply. Consumed by the first
    /// <see cref="Reply"/> or <see cref="ReplyError"/>; later calls throw <c>InvalidParameter</c>.
    /// Closing the queryable invalidates the handle the same way.
    /// </summary>
    internal interface IZenohQueryHandle
    {
        string KeyExpr { get; }

        /// <summary>The query payload (empty if the query carried none).</summary>
        byte[] Payload { get; }

        /// <summary>The query attachment (null if the query carried none).</summary>
        byte[]? Attachment { get; }

        void Reply(byte[] payload, byte[]? attachment);

        void ReplyError(string message);
    }

    // MARK: - Zenoh Sample

    /// <summary>Data received by a Zenoh subscriber.</summary>
    internal sealed class ZenohSample
    {
        public string KeyExpr { get; }
        public byte[] Payload { get; }
        public byte[]? Attachment { get; }

        public ZenohSample(string keyExpr, byte[] payload, byte[]? attachment)
        {
            KeyExpr = keyExpr;
            Payload = payload;
            Attachment = attachment;
        }
    }

    /// <summary>One reply of a get / liveliness get: a sample or an error (Swift <c>Result&lt;ZenohSample, ZenohError&gt;</c>).</summary>
    internal readonly struct ZenohReply
    {
        public ZenohSample? Sample { get; }
        public ZenohException? Error { get; }
        public bool IsSuccess => Sample != null;

        private ZenohReply(ZenohSample? sample, ZenohException? error)
        {
            Sample = sample;
            Error = error;
        }

        public static ZenohReply Success(ZenohSample sample) => new ZenohReply(sample, null);

        public static ZenohReply Failure(ZenohException error) => new ZenohReply(null, error);
    }

    // MARK: - Zenoh Error

    internal enum ZenohErrorKind
    {
        SessionCreationFailed,
        SessionCloseFailed,
        KeyExprDeclarationFailed,
        PutFailed,
        SubscribeFailed,
        UnsubscribeFailed,
        InvalidParameter,
        InternalError,
        SessionDisconnected,

        /// <summary>Reply with <c>is_error == true</c> from a get; carries the remote error payload as UTF-8.</summary>
        QueryReplyError,
    }

    /// <summary>Errors from Zenoh operations (Swift <c>ZenohError</c>).</summary>
    internal sealed class ZenohException : Exception
    {
        public ZenohErrorKind Kind { get; }

        /// <summary>The case's associated message.</summary>
        public string Detail { get; }

        public ZenohException(ZenohErrorKind kind, string detail) : base(Describe(kind, detail))
        {
            Kind = kind;
            Detail = detail;
        }

        private static string Describe(ZenohErrorKind kind, string msg)
        {
            switch (kind)
            {
                case ZenohErrorKind.SessionCreationFailed: return $"Session creation failed: {msg}";
                case ZenohErrorKind.SessionCloseFailed: return $"Session close failed: {msg}";
                case ZenohErrorKind.KeyExprDeclarationFailed: return $"Key expression declaration failed: {msg}";
                case ZenohErrorKind.PutFailed: return $"Put operation failed: {msg}";
                case ZenohErrorKind.SubscribeFailed: return $"Subscribe operation failed: {msg}";
                case ZenohErrorKind.UnsubscribeFailed: return $"Unsubscribe operation failed: {msg}";
                case ZenohErrorKind.InvalidParameter: return $"Invalid parameter: {msg}";
                case ZenohErrorKind.InternalError: return $"Internal error: {msg}";
                case ZenohErrorKind.SessionDisconnected: return $"Session disconnected: {msg}";
                default: return $"Query reply error: {msg}";
            }
        }
    }

    // MARK: - Zenoh Publisher Options

    /// <summary>How a Zenoh publisher is declared.</summary>
    internal readonly struct ZenohPublisherOptions : IEquatable<ZenohPublisherOptions>
    {
        /// <summary>Samples kept for late-joining subscribers; 0 declares a plain publisher.</summary>
        public int CacheDepth { get; }

        /// <summary>Sporadic sample-miss heartbeat period; 0 disables heartbeats.</summary>
        public ulong HeartbeatMs { get; }

        /// <summary>
        /// Wait for a send already in progress on the session instead of failing the put
        /// (zenoh-pico's DROP fails with -100 whenever another thread is sending).
        /// </summary>
        public bool BlockOnCongestion { get; }

        public ZenohPublisherOptions(bool blockOnCongestion, int cacheDepth = 0, ulong heartbeatMs = 0)
        {
            CacheDepth = cacheDepth;
            HeartbeatMs = heartbeatMs;
            BlockOnCongestion = blockOnCongestion;
        }

        public bool Equals(ZenohPublisherOptions o) =>
            CacheDepth == o.CacheDepth && HeartbeatMs == o.HeartbeatMs && BlockOnCongestion == o.BlockOnCongestion;
        public override bool Equals(object? obj) => obj is ZenohPublisherOptions o && Equals(o);
        public override int GetHashCode() => CacheDepth * 31 + (int)HeartbeatMs + (BlockOnCongestion ? 7 : 0);
        public override string ToString() =>
            $"ZenohPublisherOptions(cacheDepth: {CacheDepth}, heartbeatMs: {HeartbeatMs}, blockOnCongestion: {BlockOnCongestion})";
    }

    // MARK: - Zenoh Client Protocol

    /// <summary>
    /// Zenoh session management used by <c>ZenohTransportSession</c> (Swift <c>ZenohClientProtocol</c>).
    /// Swift's protocol-extension stubs for <c>LivelinessGet</c>, <c>DeclareQueryable</c>, <c>Get</c>
    /// and <c>GetHistory</c> (which throw <c>InvalidParameter("... not implemented")</c>) are not
    /// default members here: implementers write them.
    /// </summary>
    internal interface IZenohClient
    {
        /// <summary>Open a Zenoh session.</summary>
        void Open(string locator);

        /// <summary>Close the session and release all resources.</summary>
        void Close();

        /// <summary>Open, not stale after sleep/wake, and still connected to its router.</summary>
        bool IsSessionHealthy();

        /// <summary>The session ID as a hex string.</summary>
        string GetSessionId();

        /// <summary>Declare a publisher; <c>CacheDepth &gt; 0</c> declares an advanced (TRANSIENT_LOCAL) publisher.</summary>
        IZenohPublisherHandle DeclarePublisher(string keyExpr, ZenohPublisherOptions options);

        IZenohSubscriberHandle Subscribe(string keyExpr, Action<ZenohSample> handler);

        /// <summary>Declare a liveliness token for ROS 2 discovery.</summary>
        IZenohLivelinessTokenHandle DeclareLivelinessToken(string keyExpr);

        /// <summary>
        /// Query the liveliness tokens alive on the network that match <paramref name="keyExpr"/>.
        /// <paramref name="handler"/> receives one sample per token; <paramref name="onFinish"/> fires once
        /// after the last reply. The query may finish later than the timeout. Callbacks run on a
        /// zenoh-pico-owned thread.
        /// </summary>
        void LivelinessGet(string keyExpr, uint timeoutMs, Action<ZenohReply> handler, Action onFinish);

        /// <summary>
        /// Declare a queryable. The handler runs on a zenoh-pico-owned thread; do not block.
        /// </summary>
        IZenohQueryableHandle DeclareQueryable(string keyExpr, Action<IZenohQueryHandle> handler);

        /// <summary>
        /// Issue a query; <paramref name="onFinish"/> fires once after the final reply (or the timeout).
        /// </summary>
        void Get(string keyExpr, byte[]? payload, byte[]? attachment, uint timeoutMs, Action<ZenohReply> handler,
            Action onFinish);

        /// <summary>
        /// Query the history of every matching queryable (e.g. advanced publisher caches);
        /// <paramref name="parameters"/> is the selector's parameter string. Same contract as <see cref="Get"/>.
        /// </summary>
        void GetHistory(string keyExpr, string parameters, uint timeoutMs, Action<ZenohReply> handler, Action onFinish);
    }
}
