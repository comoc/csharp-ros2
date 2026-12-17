// Port of swift-ros2 Sources/SwiftROS2Wire/WireCodec.swift
// QoS policy shared by the wire codecs

using System;

namespace CSharpROS2.Wire
{
    /// <summary>QoS policy for wire format encoding (transport-agnostic).</summary>
    internal struct QoSPolicy : IEquatable<QoSPolicy>
    {
        internal enum ReliabilityKind { BestEffort = 0, Reliable = 1 }

        internal enum DurabilityKind { TransientLocal = 1, Volatile = 2 }

        internal enum HistoryPolicyKind { KeepLast = 0, KeepAll = 1 }

        public ReliabilityKind Reliability;
        public DurabilityKind Durability;
        public HistoryPolicyKind HistoryPolicy;
        public int HistoryDepth;

        public QoSPolicy(
            ReliabilityKind reliability = ReliabilityKind.BestEffort,
            DurabilityKind durability = DurabilityKind.Volatile,
            HistoryPolicyKind historyPolicy = HistoryPolicyKind.KeepLast,
            int historyDepth = 10)
        {
            Reliability = reliability;
            Durability = durability;
            HistoryPolicy = historyPolicy;
            HistoryDepth = historyDepth;
        }

        /// <summary>
        /// Encode QoS for liveliness token:
        /// <c>reliability:durability:history,depth:deadline:lifespan:liveliness</c>
        /// (rmw_zenoh_cpp <c>qos_to_keyexpr</c>; a field equal to the rmw_zenoh default is empty).
        /// </summary>
        public string ToKeyExpr()
        {
            var relStr = Reliability == ReliabilityKind.BestEffort ? "2" : "";
            var durStr = Durability == DurabilityKind.Volatile ? "" : "1";
            var histStr = HistoryPolicy == HistoryPolicyKind.KeepLast ? "" : "2";
            var depthStr = HistoryDepth.ToString(System.Globalization.CultureInfo.InvariantCulture);
            return $"{relStr}:{durStr}:{histStr},{depthStr}:,:,:,,";
        }

        // MARK: - Presets

        public static readonly QoSPolicy SensorData = new QoSPolicy(
            ReliabilityKind.BestEffort, DurabilityKind.Volatile, HistoryPolicyKind.KeepLast, 10);

        public static readonly QoSPolicy Latched = new QoSPolicy(
            ReliabilityKind.Reliable, DurabilityKind.TransientLocal, HistoryPolicyKind.KeepLast, 1);

        public static readonly QoSPolicy ReliableSensor = new QoSPolicy(
            ReliabilityKind.Reliable, DurabilityKind.Volatile, HistoryPolicyKind.KeepLast, 10);

        public static readonly QoSPolicy ServicesDefault = new QoSPolicy(
            ReliabilityKind.Reliable, DurabilityKind.Volatile, HistoryPolicyKind.KeepLast, 10);

        public bool Equals(QoSPolicy other) =>
            Reliability == other.Reliability && Durability == other.Durability
            && HistoryPolicy == other.HistoryPolicy && HistoryDepth == other.HistoryDepth;

        public override bool Equals(object? obj) => obj is QoSPolicy o && Equals(o);

        public override int GetHashCode() =>
            ((int)Reliability * 31 + (int)Durability) * 31 + (int)HistoryPolicy * 17 + HistoryDepth;

        public static bool operator ==(QoSPolicy a, QoSPolicy b) => a.Equals(b);
        public static bool operator !=(QoSPolicy a, QoSPolicy b) => !a.Equals(b);
    }
}
