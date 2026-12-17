// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Subscriber.swift
// Subscriber creation and the DDSTransportSubscriberImpl concrete type.

using System;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class DDSTransportSession
    {
        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler)
        {
            if (string.IsNullOrEmpty(topic)) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (string.IsNullOrEmpty(typeName)) throw TransportException.InvalidConfiguration("Type name cannot be empty");
            EnsureOpen();

            // Convert ROS 2 names to DDS names
            var ddsCodec = new DDSWireCodec();
            IDDSReaderHandle readerHandle;
            try
            {
                readerHandle = Client.CreateRawReader(ddsCodec.DdsTopic(topic), ddsCodec.DdsTypeName(typeName),
                    BridgeQoS(qos), ddsCodec.UserDataString(typeHash), handler);
            }
            catch (DDSException e)
            {
                throw TransportException.SubscriberCreationFailed(e.Message);
            }

            var subscriber = new DDSTransportSubscriberImpl(Client, readerHandle, topic);
            lock (_lock) _subscribers.Add(subscriber);
            return subscriber;
        }
    }

    // MARK: - DDS Transport Subscriber

    internal sealed class DDSTransportSubscriberImpl : ITransportSubscriber
    {
        private readonly IDDSClient _client;
        private IDDSReaderHandle? _reader;
        private readonly object _lock = new object();
        private bool _closed;

        public string Topic { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock) return !_closed && (_reader?.IsActive ?? false);
            }
        }

        internal DDSTransportSubscriberImpl(IDDSClient client, IDDSReaderHandle reader, string topic)
        {
            _client = client;
            _reader = reader;
            Topic = topic;
        }

        public void Close()
        {
            IDDSReaderHandle? r;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                r = _reader;
                _reader = null;
            }
            if (r != null) _client.DestroyReader(r);
        }
    }
}
