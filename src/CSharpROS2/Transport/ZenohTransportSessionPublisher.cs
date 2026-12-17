// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Publisher.swift
// Publisher creation and the ZenohTransportPublisher concrete type.

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos) =>
            CreatePublisher(topic, typeName, typeHash, qos, null, null);

        /// <summary>
        /// Declare a publisher of the node <paramref name="nodeName"/> in <paramref name="nodeNamespace"/> and
        /// announce it with an <c>MP</c> token under that node.
        /// </summary>
        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace)
        {
            var (config, codec) = OpenState();
            var ddsTypeName = TypeNameConverter.ToDDSTypeName(typeName);
            var keyExpr = codec.MakeEntityKeyExpr(config.DomainId, topic, ddsTypeName, typeHash);

            var publisherOptions = ZenohPublisherOptionsFor(qos);
            IZenohPublisherHandle zenohPublisher;
            try
            {
                zenohPublisher = Client.DeclarePublisher(keyExpr, publisherOptions);
            }
            catch (ZenohException e)
            {
                throw TransportException.PublisherCreationFailed(e.Message);
            }

            // Announce the publisher to the ROS graph, under its node. Best effort.
            var livelinessKeyExpr = MakeEntityToken("MP", codec, config.DomainId, topic, ddsTypeName, typeHash, qos,
                NodeIdentity(nodeName, nodeNamespace));
            IZenohLivelinessTokenHandle? livelinessToken = null;
            try
            {
                livelinessToken = DeclareToken(livelinessKeyExpr);
            }
            catch
            {
            }

            // Every publisher has its own GID: the one rmw_zenoh_cpp derives from its token, unless the
            // session was given one.
            var gid = GidManager?.GetOrCreateGid() ?? ZenohWireCodec.EntityGid(livelinessKeyExpr);

            var publisher = new ZenohTransportPublisher(zenohPublisher, livelinessToken, codec, gid, topic);
            lock (_publishersLock) _publishers[topic] = publisher;
            return publisher;
        }

        /// <summary>
        /// Maps the topic QoS to the zenoh publisher options: a reliable publisher blocks on congestion,
        /// a best-effort one drops; TRANSIENT_LOCAL caches the history depth (keep-all as 1000) and sends
        /// 500 ms heartbeats when reliable.
        /// </summary>
        internal ZenohPublisherOptions ZenohPublisherOptionsFor(TransportQoS qos)
        {
            var blockOnCongestion = qos.Reliability == TransportReliability.Reliable;
            if (qos.Durability != TransportDurability.TransientLocal)
                return new ZenohPublisherOptions(blockOnCongestion);
            int depth = qos.History.IsKeepAll ? 1000 : Math.Max(1, qos.History.Depth);
            return new ZenohPublisherOptions(
                blockOnCongestion,
                cacheDepth: depth,
                heartbeatMs: qos.Reliability == TransportReliability.Reliable ? 500UL : 0UL);
        }

        private List<ZenohTransportPublisher> TakeAllPublishers()
        {
            lock (_publishersLock)
            {
                var pubs = _publishers.Values.ToList();
                _publishers.Clear();
                return pubs;
            }
        }
    }

    // MARK: - Zenoh Transport Publisher

    /// <summary>ITransportPublisher using Zenoh.</summary>
    internal sealed class ZenohTransportPublisher : ITransportPublisher
    {
        private IZenohPublisherHandle? _publisher;
        private IZenohLivelinessTokenHandle? _livelinessToken;
        private readonly ZenohWireCodec _codec;
        private readonly byte[] _gid;
        private readonly object _lock = new object();
        private bool _closed;

        public string Topic { get; }

        public bool IsActive
        {
            get { lock (_lock) return !_closed && _publisher != null; }
        }

        public bool? MatchedSubscriptions
        {
            get
            {
                IZenohPublisherHandle? p;
                lock (_lock) p = _closed ? null : _publisher;
                return p?.MatchingStatus();
            }
        }

        internal ZenohTransportPublisher(IZenohPublisherHandle publisher, IZenohLivelinessTokenHandle? livelinessToken,
            ZenohWireCodec codec, byte[] gid, string topic)
        {
            _publisher = publisher;
            _livelinessToken = livelinessToken;
            _codec = codec;
            _gid = gid;
            Topic = topic;
        }

        public void Publish(byte[] data, ulong timestamp, long sequenceNumber)
        {
            IZenohPublisherHandle? p;
            lock (_lock)
            {
                if (_closed || _publisher == null) throw TransportException.PublisherClosed();
                p = _publisher;
            }

            var attachment = _codec.BuildAttachment(sequenceNumber, unchecked((long)timestamp), _gid);
            try
            {
                p.Put(data, attachment);
            }
            catch (ZenohException e)
            {
                if (e.Kind == ZenohErrorKind.SessionDisconnected) throw TransportException.SessionUnhealthy(e.Message);
                throw TransportException.PublishFailed(e.Message);
            }
        }

        public void Close()
        {
            IZenohLivelinessTokenHandle? token;
            IZenohPublisherHandle? p;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                token = _livelinessToken;
                p = _publisher;
                _livelinessToken = null;
                _publisher = null;
            }
            if (p != null) ZenohTransportSession.TryIgnore(p.Close);
            if (token != null) ZenohTransportSession.TryIgnore(token.Close);
        }
    }
}
