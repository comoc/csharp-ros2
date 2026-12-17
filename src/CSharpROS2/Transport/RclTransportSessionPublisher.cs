// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession+Publisher.swift
// Publisher creation and the RclTransportPublisher concrete type.

namespace CSharpROS2.Transport
{
    internal sealed partial class RclTransportSession
    {
        // ITransportSession (no node identity → single-node fallback).
        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos) =>
            CreatePublisher(topic, typeName, typeHash, qos, null, null);

        // INodeScopedSession (node-aware creation).
        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace)
        {
            if (string.IsNullOrEmpty(topic)) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (string.IsNullOrEmpty(typeName)) throw TransportException.InvalidConfiguration("Type name cannot be empty");
            var node = PreflightPublisher(topic, nodeName, nodeNamespace);
            var handle = Client.CreatePublisher(node, typeName, typeHash, topic, qos);
            var pub = new RclTransportPublisher(Client, handle, topic);
            AppendPublisher(pub);
            return pub;
        }
    }

    internal sealed class RclTransportPublisher : ITransportPublisher
    {
        private readonly IRclClient _client;
        private IRclPublisherHandle? _handle;
        private readonly object _lock = new object();
        private bool _closed;

        public string Topic { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock)
                {
                    if (_closed) return false;
                    return _handle?.IsActive ?? false;
                }
            }
        }

        internal RclTransportPublisher(IRclClient client, IRclPublisherHandle handle, string topic)
        {
            _client = client;
            _handle = handle;
            Topic = topic;
        }

        /// <summary>
        /// <paramref name="timestamp"/> / <paramref name="sequenceNumber"/> are unused: rmw assigns the
        /// source timestamp and the sensor time rides in the CDR header stamp.
        /// </summary>
        public void Publish(byte[] data, ulong timestamp, long sequenceNumber)
        {
            if (data.Length == 0) throw TransportException.PublishFailed("Data is empty");
            if (data.Length < 4) throw TransportException.PublishFailed("Data too short: missing CDR encapsulation header");
            IRclPublisherHandle h;
            lock (_lock)
            {
                if (_closed || _handle == null) throw TransportException.PublisherClosed();
                h = _handle;
            }
            _client.PublishSerialized(h, data);
        }

        /// <summary>Whether at least one subscription is matched; null once closed or when unknown.</summary>
        public bool? MatchedSubscriptions
        {
            get
            {
                IRclPublisherHandle? h;
                lock (_lock) h = _closed ? null : _handle;
                if (h == null) return null;
                var n = _client.PublisherMatchedCount(h);
                return n.HasValue ? n.Value > 0 : (bool?)null;
            }
        }

        public void Close()
        {
            IRclPublisherHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            h?.Close();
        }
    }
}
