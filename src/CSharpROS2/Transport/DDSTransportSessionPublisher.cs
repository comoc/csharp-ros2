// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Publisher.swift
// Publisher creation and the DDSTransportPublisherImpl concrete type.

using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class DDSTransportSession
    {
        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos)
        {
            if (string.IsNullOrEmpty(topic)) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (string.IsNullOrEmpty(typeName)) throw TransportException.InvalidConfiguration("Type name cannot be empty");

            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
                if (_publishers.ContainsKey(topic))
                    throw TransportException.PublisherCreationFailed($"Publisher already exists for topic: {topic}");
            }

            // Convert ROS 2 names to DDS names
            var ddsCodec = new DDSWireCodec();
            var writerHandle = Client.CreateRawWriter(
                ddsCodec.DdsTopic(topic), ddsCodec.DdsTypeName(typeName), BridgeQoS(qos), ddsCodec.UserDataString(typeHash));

            var publisher = new DDSTransportPublisherImpl(Client, writerHandle, topic);
            lock (_lock) _publishers[topic] = publisher;
            return publisher;
        }
    }

    // MARK: - DDS Transport Publisher

    internal sealed class DDSTransportPublisherImpl : ITransportPublisher
    {
        private readonly IDDSClient _client;
        private IDDSWriterHandle? _writer;
        private readonly object _lock = new object();
        private bool _closed;

        public string Topic { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock) return !_closed && (_writer?.IsActive ?? false);
            }
        }

        public bool? MatchedSubscriptions
        {
            get
            {
                IDDSWriterHandle? w;
                lock (_lock) w = _closed ? null : _writer;
                if (w == null) return null;
                var count = _client.PublicationMatchedCount(w);
                return count.HasValue ? count.Value > 0 : (bool?)null;
            }
        }

        internal DDSTransportPublisherImpl(IDDSClient client, IDDSWriterHandle writer, string topic)
        {
            _client = client;
            _writer = writer;
            Topic = topic;
        }

        public void Publish(byte[] data, ulong timestamp, long sequenceNumber)
        {
            if (data.Length == 0) throw TransportException.PublishFailed("Data is empty");
            if (data.Length < 4) throw TransportException.PublishFailed("Data too short: missing CDR encapsulation header");

            IDDSWriterHandle? w;
            lock (_lock)
            {
                if (_closed || _writer == null) throw TransportException.PublisherClosed();
                w = _writer;
            }
            _client.WriteRawCDR(w, data, timestamp);
        }

        public void Close()
        {
            IDDSWriterHandle? w;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                w = _writer;
                _writer = null;
            }
            if (w != null) _client.DestroyWriter(w);
        }
    }
}
