// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession+Subscriber.swift
// Subscriber creation and the RclTransportSubscriber concrete type.

using System;

namespace CSharpROS2.Transport
{
    internal sealed partial class RclTransportSession
    {
        // ITransportSession (no node identity → single-node fallback).
        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler) =>
            CreateSubscriber(topic, typeName, typeHash, qos, null, null, handler);

        // INodeScopedSession (node-aware creation).
        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace, Action<byte[], ulong> handler)
        {
            if (string.IsNullOrEmpty(topic)) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (string.IsNullOrEmpty(typeName)) throw TransportException.InvalidConfiguration("Type name cannot be empty");
            // typeHash is forwarded so the route-(b) raw-CDR reader can emit the USER_DATA typehash;
            // the bundled path ignores it (rcl derives the hash from the typesupport).
            var node = PreflightSubscriber(nodeName, nodeNamespace);
            var handle = Client.CreateSubscription(node, typeName, typeHash, topic, qos, handler);
            var sub = new RclTransportSubscriber(Client, handle, topic);
            AppendSubscriber(sub);
            return sub;
        }
    }

    internal sealed class RclTransportSubscriber : ITransportSubscriber
    {
        private readonly IRclClient _client;
        private IRclSubscriptionHandle? _handle;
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

        internal RclTransportSubscriber(IRclClient client, IRclSubscriptionHandle handle, string topic)
        {
            _client = client;
            _handle = handle;
            Topic = topic;
        }

        public void Close()
        {
            IRclSubscriptionHandle? h;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                h = _handle;
                _handle = null;
            }
            // Blocks until any in-flight handler invocation has returned.
            if (h != null) _client.DestroySubscription(h);
        }
    }
}
