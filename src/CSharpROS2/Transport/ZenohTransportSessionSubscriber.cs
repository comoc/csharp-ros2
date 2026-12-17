// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Subscriber.swift
// Subscriber creation and the ZenohTransportSubscriberWrapper concrete type.

using System;
using System.Collections.Generic;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler) =>
            CreateSubscriber(topic, typeName, typeHash, qos, null, null, handler);

        /// <summary>
        /// Subscribe for the node <paramref name="nodeName"/> in <paramref name="nodeNamespace"/> and announce
        /// the subscription with an <c>MS</c> token under that node.
        /// </summary>
        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace, Action<byte[], ulong> handler)
        {
            var (config, codec) = OpenState();
            var keyExpr = codec.MakeEntityKeyExpr(config.DomainId, topic, TypeNameConverter.ToDDSTypeName(typeName), typeHash);

            Action<ZenohSample> onSample = sample =>
            {
                var timestampNs = (ulong)ZenohServiceAttachment.NowNsec();
                handler(sample.Payload, timestampNs);
            };

            // A transient-local subscription also fetches what the publishers' caches hold, and delivers
            // it before the live samples that arrive meanwhile.
            var historyGate = qos.Durability == TransportDurability.TransientLocal ? new ZenohHistoryGate(onSample) : null;
            Action<ZenohSample> onLiveSample = historyGate != null ? (Action<ZenohSample>)historyGate.ReceiveLive : onSample;

            // From Lyrical, rmw_zenoh publishers of messages with a uint8[] field send to CPU-only
            // subscriptions on `<key>/_buf_cpu`; listen on both keys (not for transient-local).
            var handles = new List<IZenohSubscriberHandle>();
            var usesCPUGroup = codec.Distro.UsesZenohBufferEndpoints() && qos.Durability != TransportDurability.TransientLocal;
            try
            {
                handles.Add(Client.Subscribe(keyExpr, onLiveSample));
                if (usesCPUGroup)
                    handles.Add(Client.Subscribe(codec.MakeCPUBufferGroupKeyExpr(keyExpr), onSample));
            }
            catch
            {
                foreach (var h in handles) TryIgnore(h.Close);
                throw;
            }

            // Announce the subscription to the ROS graph, under its node. Best effort.
            var livelinessToken = DeclareSubscriptionLivelinessToken(codec, config.DomainId, topic, typeName, typeHash, qos,
                usesCPUGroup, NodeIdentity(nodeName, nodeNamespace));

            if (historyGate != null)
            {
                FetchHistory(codec, keyExpr, qos.History.IsKeepAll ? (int?)null : qos.History.Depth, historyGate);
            }

            return new ZenohTransportSubscriberWrapper(handles, livelinessToken, historyGate, topic);
        }

        /// <summary>How long a late joiner waits for the publishers' caches before it lets live samples through.</summary>
        internal const uint HistoryQueryTimeoutMs = 5000;

        /// <summary>
        /// Query the caches of the topic's transient-local publishers and hand the replies to
        /// <paramref name="gate"/>. Best effort.
        /// </summary>
        private void FetchHistory(ZenohWireCodec codec, string keyExpr, int? maxSamples, ZenohHistoryGate gate)
        {
            try
            {
                Client.GetHistory(
                    codec.MakeHistoryQueryKeyExpr(keyExpr),
                    codec.MakeHistoryQueryParameters(maxSamples),
                    HistoryQueryTimeoutMs,
                    reply =>
                    {
                        if (reply.IsSuccess) gate.ReceiveHistory(reply.Sample!);
                    },
                    gate.Finish);
            }
            catch
            {
                gate.Finish();
            }
        }

        /// <summary>
        /// Declare the <c>MS</c> token of a subscription, with the <c>backends:cpu:</c> component of a
        /// CPU-only buffer-aware subscription when <paramref name="cpuBufferBackend"/> is set.
        /// </summary>
        private IZenohLivelinessTokenHandle? DeclareSubscriptionLivelinessToken(ZenohWireCodec codec, int domainId,
            string topic, string typeName, string? typeHash, TransportQoS qos, bool cpuBufferBackend, ZenohNodeIdentity node)
        {
            var token = codec.MakeEntityLivelinessToken(
                "MS", domainId, SessionId, node.Id,
                EntityManager.GetNextEntityId().ToString(System.Globalization.CultureInfo.InvariantCulture),
                node.Namespace, node.Name, topic, TypeNameConverter.ToDDSTypeName(typeName), typeHash, qos.ToQoSPolicy());
            try
            {
                return Client.DeclareLivelinessToken(
                    cpuBufferBackend ? $"{token}/{ZenohWireCodec.CpuBufferBackendsComponent}" : token);
            }
            catch
            {
                return null;
            }
        }
    }

    // MARK: - Zenoh Transport Subscriber Wrapper

    internal sealed class ZenohTransportSubscriberWrapper : ITransportSubscriber
    {
        private readonly List<IZenohSubscriberHandle> _handles;
        private readonly IZenohLivelinessTokenHandle? _livelinessToken;
        private readonly ZenohHistoryGate? _historyGate;
        private readonly object _lock = new object();
        private bool _isActive = true;
        private bool _closed;

        public string Topic { get; }

        public bool IsActive
        {
            get { lock (_lock) return _isActive; }
        }

        internal ZenohTransportSubscriberWrapper(List<IZenohSubscriberHandle> handles,
            IZenohLivelinessTokenHandle? livelinessToken, ZenohHistoryGate? historyGate, string topic)
        {
            _handles = handles;
            _livelinessToken = livelinessToken;
            _historyGate = historyGate;
            Topic = topic;
        }

        public void Close()
        {
            // The first close does the work; a later one returns (it may run inside a handler).
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                _isActive = false;
            }
            _historyGate?.Close();
            if (_livelinessToken != null) ZenohTransportSession.TryIgnore(_livelinessToken.Close);
            Exception? firstError = null;
            foreach (var handle in _handles)
            {
                try
                {
                    handle.Close();
                }
                catch (Exception e)
                {
                    firstError ??= e;
                }
            }
            if (firstError != null) throw firstError;
        }
    }
}
