// Port of swift-ros2 Sources/SwiftROS2Transport/TransportSession.swift
// Transport abstraction protocols

using System;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    // MARK: - Transport Session Protocol

    /// <summary>
    /// Transport session lifecycle and entity creation (Swift <c>TransportSession</c>).
    /// Implementations: Zenoh (zenoh-pico bridge), DDS (CycloneDDS bridge), RCL.
    /// Thread-safe.
    /// </summary>
    internal interface ITransportSession
    {
        bool IsConnected { get; }
        TransportType TransportType { get; }
        string SessionId { get; }

        Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default);
        void Close();

        /// <summary>
        /// Register a ROS 2 node so backends that model real nodes create one with the caller's name.
        /// The Zenoh session announces it with its <c>NN</c> liveliness token. (Swift default: no-op.)
        /// </summary>
        void RegisterNode(string name, string @namespace);

        /// <summary>Tear down a node previously registered. (Swift default: no-op.)</summary>
        void UnregisterNode(string name, string @namespace);

        ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos);

        /// <summary>The handler receives the CDR payload and a receive timestamp in nanoseconds.</summary>
        ITransportSubscriber CreateSubscriber(
            string topic, string typeName, string? typeHash, TransportQoS qos, Action<byte[], ulong> handler);

        /// <summary>
        /// Create a Service Server. <paramref name="serviceTypeName"/> is the ROS-format service type
        /// name (e.g. <c>std_srvs/srv/Trigger</c>); the transport derives wire names from it.
        /// The handler receives raw request CDR and returns raw response CDR.
        /// </summary>
        ITransportService CreateServiceServer(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash,
            TransportQoS qos, Func<byte[], Task<byte[]>> handler);

        ITransportClient CreateServiceClient(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash, TransportQoS qos);

        ITransportActionServer CreateActionServer(
            string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes, TransportQoS qos,
            TransportActionServerHandlers handlers);

        ITransportActionClient CreateActionClient(
            string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes, TransportQoS qos);
    }

    // MARK: - Transport Publisher Protocol

    /// <summary>An active publisher handle that writes pre-serialized CDR payloads.</summary>
    internal interface ITransportPublisher
    {
        void Publish(byte[] data, ulong timestamp, long sequenceNumber);
        void Close();
        string Topic { get; }
        bool IsActive { get; }

        /// <summary>
        /// Whether at least one subscription currently matches this publisher; null when the
        /// transport cannot tell (Swift default) or the publisher is closed. Callable from any thread.
        /// </summary>
        bool? MatchedSubscriptions { get; }
    }

    // MARK: - Transport Subscriber Protocol

    /// <summary>An active subscriber handle that receives raw CDR payloads.</summary>
    internal interface ITransportSubscriber
    {
        string Topic { get; }
        bool IsActive { get; }
        void Close();
    }

    // MARK: - Transport Service / Client

    /// <summary>An active Service Server handle.</summary>
    internal interface ITransportService
    {
        string Name { get; }
        bool IsActive { get; }
        void Close();
    }

    /// <summary>An active Service Client handle operating on raw CDR.</summary>
    internal interface ITransportClient
    {
        string Name { get; }
        bool IsActive { get; }

        Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default);

        /// <summary>
        /// Send pre-encoded CDR request, await pre-encoded CDR response. Throws
        /// <see cref="TransportErrorKind.RequestTimeout"/> on deadline and
        /// <see cref="TransportErrorKind.RequestCancelled"/> when <paramref name="cancellationToken"/> fires.
        /// </summary>
        Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout, CancellationToken cancellationToken = default);

        void Close();
    }

    // MARK: - Transport QoS

    internal enum TransportReliability { Reliable, BestEffort }

    internal enum TransportDurability { Volatile, TransientLocal }

    /// <summary>History policy: keep-last N or keep-all.</summary>
    internal readonly struct TransportHistory : IEquatable<TransportHistory>
    {
        public bool IsKeepAll { get; }

        /// <summary>The keep-last depth; 0 for keep-all.</summary>
        public int Depth { get; }

        private TransportHistory(bool keepAll, int depth)
        {
            IsKeepAll = keepAll;
            Depth = depth;
        }

        public static TransportHistory KeepLast(int depth) => new TransportHistory(false, depth);

        public static readonly TransportHistory KeepAll = new TransportHistory(true, 0);

        public bool Equals(TransportHistory other) => IsKeepAll == other.IsKeepAll && Depth == other.Depth;
        public override bool Equals(object? obj) => obj is TransportHistory o && Equals(o);
        public override int GetHashCode() => IsKeepAll ? -1 : Depth;
        public override string ToString() => IsKeepAll ? "keepAll" : $"keepLast({Depth})";
    }

    /// <summary>Package-internal QoS shape derived from <c>QosProfile</c>.</summary>
    internal readonly struct TransportQoS : IEquatable<TransportQoS>
    {
        public TransportReliability Reliability { get; }
        public TransportDurability Durability { get; }
        private readonly TransportHistory? _history;

        /// <summary>
        /// The history policy. Null-backed so that the zero value (<c>new TransportQoS()</c> /
        /// <c>default</c>) is Swift's <c>TransportQoS()</c>: reliable, volatile, keep-last 10.
        /// </summary>
        public TransportHistory History => _history ?? TransportHistory.KeepLast(10);

        public TransportQoS(
            TransportReliability reliability = TransportReliability.Reliable,
            TransportDurability durability = TransportDurability.Volatile,
            TransportHistory? history = null)
        {
            Reliability = reliability;
            Durability = durability;
            _history = history ?? TransportHistory.KeepLast(10);
        }

        public static readonly TransportQoS SensorData =
            new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, TransportHistory.KeepLast(10));

        public static readonly TransportQoS BestEffort =
            new TransportQoS(TransportReliability.BestEffort, TransportDurability.Volatile, TransportHistory.KeepLast(1));

        public static readonly TransportQoS Default = SensorData;

        /// <summary>Convert to wire-level QoSPolicy for liveliness token encoding.</summary>
        public Wire.QoSPolicy ToQoSPolicy() => Internal.TransportQoSMapper.ToWireQoSPolicy(this);

        public bool Equals(TransportQoS other) =>
            Reliability == other.Reliability && Durability == other.Durability && History.Equals(other.History);
        public override bool Equals(object? obj) => obj is TransportQoS o && Equals(o);
        public override int GetHashCode() => ((int)Reliability * 3 + (int)Durability) * 31 + History.GetHashCode();
        public static bool operator ==(TransportQoS a, TransportQoS b) => a.Equals(b);
        public static bool operator !=(TransportQoS a, TransportQoS b) => !a.Equals(b);
    }

    internal static class TransportQoSEnumExtensions
    {
        public static string RawValue(this TransportReliability r) =>
            r == TransportReliability.Reliable ? "reliable" : "best_effort";

        public static string RawValue(this TransportDurability d) =>
            d == TransportDurability.Volatile ? "volatile" : "transient_local";
    }

    // MARK: - Transport Errors

    /// <summary>The cases of Swift's <c>TransportError</c>.</summary>
    public enum TransportErrorKind
    {
        ConnectionFailed,
        ConnectionTimeout,
        AlreadyConnected,
        NotConnected,
        PublisherCreationFailed,
        SubscriberCreationFailed,
        PublishFailed,
        PublisherClosed,
        SessionUnhealthy,
        SessionClosed,
        InvalidConfiguration,
        UnsupportedFeature,
        RequestTimeout,
        RequestCancelled,
        ServiceHandlerFailed,
        ActionServerUnavailable,
    }

    /// <summary>
    /// Errors thrown by transport session operations such as connect, publish, and subscribe.
    /// Check <see cref="IsRecoverable"/> to decide whether a retry is appropriate.
    /// </summary>
    public sealed class TransportException : Exception
    {
        public TransportErrorKind Kind { get; }

        /// <summary>The associated message of the cases that carry one, else null.</summary>
        public string? Detail { get; }

        /// <summary>The duration of <c>ConnectionTimeout</c> and <c>RequestTimeout</c>, else null.</summary>
        public TimeSpan? Duration { get; }

        private TransportException(TransportErrorKind kind, string? detail, TimeSpan? duration, string message)
            : base(message)
        {
            Kind = kind;
            Detail = detail;
            Duration = duration;
        }

        public static TransportException ConnectionFailed(string msg) =>
            new TransportException(TransportErrorKind.ConnectionFailed, msg, null, $"Connection failed: {msg}");

        public static TransportException ConnectionTimeout(TimeSpan t) =>
            new TransportException(TransportErrorKind.ConnectionTimeout, null, t, $"Connection timed out after {(long)t.TotalSeconds}s");

        public static TransportException AlreadyConnected() =>
            new TransportException(TransportErrorKind.AlreadyConnected, null, null, "Already connected");

        public static TransportException NotConnected() =>
            new TransportException(TransportErrorKind.NotConnected, null, null, "Not connected");

        public static TransportException PublisherCreationFailed(string msg) =>
            new TransportException(TransportErrorKind.PublisherCreationFailed, msg, null, $"Failed to create publisher: {msg}");

        public static TransportException SubscriberCreationFailed(string msg) =>
            new TransportException(TransportErrorKind.SubscriberCreationFailed, msg, null, $"Failed to create subscriber: {msg}");

        public static TransportException PublishFailed(string msg) =>
            new TransportException(TransportErrorKind.PublishFailed, msg, null, $"Publish failed: {msg}");

        public static TransportException PublisherClosed() =>
            new TransportException(TransportErrorKind.PublisherClosed, null, null, "Publisher is closed");

        public static TransportException SessionUnhealthy(string msg) =>
            new TransportException(TransportErrorKind.SessionUnhealthy, msg, null, $"Session unhealthy: {msg}");

        public static TransportException SessionClosed() =>
            new TransportException(TransportErrorKind.SessionClosed, null, null, "Session is closed");

        public static TransportException InvalidConfiguration(string msg) =>
            new TransportException(TransportErrorKind.InvalidConfiguration, msg, null, $"Invalid configuration: {msg}");

        public static TransportException UnsupportedFeature(string f) =>
            new TransportException(TransportErrorKind.UnsupportedFeature, f, null, $"Unsupported feature: {f}");

        public static TransportException RequestTimeout(TimeSpan d) =>
            new TransportException(TransportErrorKind.RequestTimeout, null, d,
                $"Service request timed out after {d.TotalSeconds.ToString(System.Globalization.CultureInfo.InvariantCulture)} seconds");

        public static TransportException RequestCancelled() =>
            new TransportException(TransportErrorKind.RequestCancelled, null, null, "Service request was cancelled");

        public static TransportException ServiceHandlerFailed(string msg) =>
            new TransportException(TransportErrorKind.ServiceHandlerFailed, msg, null, $"Service handler failed: {msg}");

        public static TransportException ActionServerUnavailable() =>
            new TransportException(TransportErrorKind.ActionServerUnavailable, null, null, "Action server is not reachable");

        public bool IsRecoverable
        {
            get
            {
                switch (Kind)
                {
                    case TransportErrorKind.ConnectionFailed:
                    case TransportErrorKind.ConnectionTimeout:
                    case TransportErrorKind.PublishFailed:
                    case TransportErrorKind.SessionUnhealthy:
                    case TransportErrorKind.ActionServerUnavailable:
                        return true;
                    default:
                        return false;
                }
            }
        }
    }
}
