// Port of swift-ros2 Sources/SwiftROS2/Publisher.swift
// ROS 2 Publisher

using System;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>The kinds of entity a node owns, in the order its teardown closes them.</summary>
    internal enum NodeEntityKind
    {
        Publisher,
        Subscription,
        Service,
        Client,
        ActionServer,
        ActionClient,
    }

    /// <summary>An entity a <see cref="Ros2Node"/> owns and closes when the node is destroyed.</summary>
    internal interface INodeEntity
    {
        NodeEntityKind NodeEntityKind { get; }
        void CloseEntity();
    }

    /// <summary>
    /// ROS 2 publisher for a specific message type. Thread-safe.
    /// </summary>
    /// <example><code>
    /// var pub = await node.CreatePublisherAsync&lt;StdMsgs.Msg.String&gt;("chatter");
    /// pub.Publish(new StdMsgs.Msg.String { Data = "hello" });
    /// </code></example>
    public sealed class Ros2Publisher<M> : INodeEntity, IDisposable where M : IRos2Message
    {
        private readonly ITransportPublisher _transportPublisher;
        private readonly Ros2Distro _distro;
        private long _sequenceNumber;
        private readonly object _lock = new object();
        private readonly MatchedSubscriptionsMonitor _matchedMonitor;
        private bool _closed;

        internal Ros2Publisher(ITransportPublisher transportPublisher, Ros2Distro distro = Ros2Distro.Jazzy)
        {
            _transportPublisher = transportPublisher;
            _distro = distro;
            _matchedMonitor = new MatchedSubscriptionsMonitor(() => transportPublisher.MatchedSubscriptions ?? true);
        }

        /// <summary>
        /// Publish a message. The publisher writes the 4-byte CDR encapsulation header, then the message.
        /// The attachment's timestamp carries the wall-clock publish time and the sequence number comes
        /// from this publisher's own monotonic counter.
        /// </summary>
        public void Publish(M message)
        {
            var timestamp = (ulong)((DateTime.UtcNow - DateTime.UnixEpoch).Ticks * 100);
            Publish(message, timestamp, null);
        }

        /// <summary>
        /// Publish a message with a caller-supplied source timestamp (nanoseconds since the Unix epoch),
        /// and optionally an explicit attachment sequence number (null: this publisher's own counter).
        /// </summary>
        public void Publish(M message, ulong timestamp, long? sequenceNumber = null)
        {
            var encoder = new CdrEncoder(_distro);
            encoder.WriteEncapsulationHeader();
            message.Encode(encoder);
            var data = encoder.ToArray();

            long seq;
            if (sequenceNumber.HasValue)
            {
                seq = sequenceNumber.Value;
            }
            else
            {
                lock (_lock)
                {
                    seq = _sequenceNumber;
                    _sequenceNumber += 1;
                }
            }

            _transportPublisher.Publish(data, timestamp, seq);
        }

        /// <summary>The topic this publisher is associated with.</summary>
        public string Topic => _transportPublisher.Topic;

        /// <summary>Whether the publisher is active.</summary>
        public bool IsActive => _transportPublisher.IsActive;

        /// <summary>
        /// Whether at least one subscription currently matches this publisher. Fail-open: a transport that
        /// cannot tell reports true (on wire Zenoh that includes a session that lost its router; the next
        /// <see cref="Publish(M)"/> then throws).
        /// </summary>
        public bool HasMatchedSubscriptions => _transportPublisher.MatchedSubscriptions ?? true;

        /// <summary>
        /// Calls <paramref name="handler"/> once with <see cref="HasMatchedSubscriptions"/> before returning,
        /// then on every change until the publisher is closed. The state is sampled every 50 ms; calls never
        /// overlap. Registering a new handler replaces the previous one. Closing the publisher waits for a
        /// call that is already running, so <paramref name="handler"/> must not block on the code that
        /// closes the publisher, nor wait for another teardown of the same context.
        /// </summary>
        public void OnMatchedSubscriptionsChanged(Action<bool> handler) => _matchedMonitor.Start(handler);

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.Publisher;

        void INodeEntity.CloseEntity() => Close();

        private void Close()
        {
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
            }
            _matchedMonitor.Stop();
            try
            {
                _transportPublisher.Close();
            }
            catch
            {
                // Best effort, as Swift's `try?` at the teardown call sites.
            }
        }

        /// <summary>
        /// Closes this publisher on the calling thread (C# addition; Swift closes publishers only through
        /// <c>Ros2Node.DestroyAsync</c> / <c>Ros2Context.ShutdownAsync</c>). Idempotent.
        /// </summary>
        public void Dispose() => Close();
    }
}
