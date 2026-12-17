// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/TransportQoSMapper.swift
// Mapping helpers from TransportQoS to wire and DDS-bridge QoS.

using CSharpROS2.Wire;

namespace CSharpROS2.Transport.Internal
{
    internal static class TransportQoSMapper
    {
        internal static QoSPolicy ToWireQoSPolicy(TransportQoS qos)
        {
            var rel = qos.Reliability == TransportReliability.Reliable
                ? QoSPolicy.ReliabilityKind.Reliable : QoSPolicy.ReliabilityKind.BestEffort;
            var dur = qos.Durability == TransportDurability.TransientLocal
                ? QoSPolicy.DurabilityKind.TransientLocal : QoSPolicy.DurabilityKind.Volatile;
            QoSPolicy.HistoryPolicyKind hist;
            int depth;
            if (qos.History.IsKeepAll)
            {
                hist = QoSPolicy.HistoryPolicyKind.KeepAll;
                depth = 1000;
            }
            else
            {
                hist = QoSPolicy.HistoryPolicyKind.KeepLast;
                depth = qos.History.Depth;
            }
            return new QoSPolicy(rel, dur, hist, depth);
        }

        internal static DDSBridgeQoSConfig ToDDSBridgeQoSConfig(TransportQoS qos)
        {
            DDSBridgeQoSConfig.HistoryKindValue kind;
            int depth;
            if (qos.History.IsKeepAll)
            {
                kind = DDSBridgeQoSConfig.HistoryKindValue.KeepAll;
                depth = 0;
            }
            else
            {
                kind = DDSBridgeQoSConfig.HistoryKindValue.KeepLast;
                depth = qos.History.Depth;
            }
            return new DDSBridgeQoSConfig(
                qos.Reliability == TransportReliability.Reliable
                    ? DDSBridgeQoSConfig.ReliabilityKind.Reliable : DDSBridgeQoSConfig.ReliabilityKind.BestEffort,
                qos.Durability == TransportDurability.TransientLocal
                    ? DDSBridgeQoSConfig.DurabilityKind.TransientLocal : DDSBridgeQoSConfig.DurabilityKind.Volatile,
                kind,
                depth);
        }
    }
}
