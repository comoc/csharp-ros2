// Port of swift-ros2 Sources/SwiftROS2/QoSProfile.swift
// ROS 2 Quality of Service profiles

using System;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>QoS reliability.</summary>
    public enum QosReliability
    {
        Reliable,
        BestEffort,
    }

    /// <summary>QoS durability.</summary>
    public enum QosDurability
    {
        Volatile,
        TransientLocal,
    }

    /// <summary>QoS history: keep-last N or keep-all.</summary>
    public readonly struct QosHistory : IEquatable<QosHistory>
    {
        /// <summary>Whether this is keep-all.</summary>
        public bool IsKeepAll { get; }

        /// <summary>The keep-last depth; 0 for keep-all.</summary>
        public int Depth { get; }

        private QosHistory(bool keepAll, int depth)
        {
            IsKeepAll = keepAll;
            Depth = depth;
        }

        public static QosHistory KeepLast(int depth) => new QosHistory(false, depth);

        public static readonly QosHistory KeepAll = new QosHistory(true, 0);

        public bool Equals(QosHistory other) => IsKeepAll == other.IsKeepAll && Depth == other.Depth;
        public override bool Equals(object? obj) => obj is QosHistory o && Equals(o);
        public override int GetHashCode() => IsKeepAll ? -1 : Depth;
        public static bool operator ==(QosHistory a, QosHistory b) => a.Equals(b);
        public static bool operator !=(QosHistory a, QosHistory b) => !a.Equals(b);
        public override string ToString() => IsKeepAll ? "keepAll" : $"keepLast({Depth})";
    }

    /// <summary>ROS 2 QoS profile for publishers, subscriptions, services and actions. Immutable.</summary>
    public sealed class QosProfile : IEquatable<QosProfile>
    {
        public QosReliability Reliability { get; }
        public QosDurability Durability { get; }
        public QosHistory History { get; }

        /// <summary>Defaults: best effort, volatile, keep-last 10.</summary>
        public QosProfile(
            QosReliability reliability = QosReliability.BestEffort,
            QosDurability durability = QosDurability.Volatile,
            QosHistory? history = null)
        {
            Reliability = reliability;
            Durability = durability;
            History = history ?? QosHistory.KeepLast(10);
        }

        // MARK: - Presets

        /// <summary>Default for sensor data (best effort, volatile, keep last 10).</summary>
        public static readonly QosProfile SensorData =
            new QosProfile(QosReliability.BestEffort, QosDurability.Volatile, QosHistory.KeepLast(10));

        /// <summary>Reliable sensor data.</summary>
        public static readonly QosProfile ReliableSensor =
            new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(10));

        /// <summary>Latched topic (reliable, transient local, keep last 1).</summary>
        public static readonly QosProfile Latched =
            new QosProfile(QosReliability.Reliable, QosDurability.TransientLocal, QosHistory.KeepLast(1));

        /// <summary>
        /// <c>rmw_qos_profile_parameter_events</c>: reliable, transient-local, keep-last 1000. Used by the
        /// <c>/parameter_events</c> topic so a late-joining subscriber sees recent events.
        /// </summary>
        public static readonly QosProfile ParameterEvents =
            new QosProfile(QosReliability.Reliable, QosDurability.TransientLocal, QosHistory.KeepLast(1000));

        /// <summary>Default for services.</summary>
        public static readonly QosProfile ServicesDefault =
            new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(10));

        /// <summary>
        /// Default QoS for ROS 2 Action services and topics: reliable, volatile, keep-last 10. The status
        /// topic is bumped to transient-local keep-last 1 inside the transport layer.
        /// </summary>
        public static readonly QosProfile ActionDefault =
            new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(10));

        /// <summary>Default profile (<see cref="SensorData"/>).</summary>
        public static readonly QosProfile Default = SensorData;

        // MARK: - Conversion

        /// <summary>Convert to transport-level QoS.</summary>
        internal TransportQoS ToTransportQoS()
        {
            var rel = Reliability == QosReliability.Reliable ? TransportReliability.Reliable : TransportReliability.BestEffort;
            var dur = Durability == QosDurability.TransientLocal ? TransportDurability.TransientLocal : TransportDurability.Volatile;
            var hist = History.IsKeepAll ? TransportHistory.KeepAll : TransportHistory.KeepLast(History.Depth);
            return new TransportQoS(rel, dur, hist);
        }

        public bool Equals(QosProfile? other) => other != null && Reliability == other.Reliability
            && Durability == other.Durability && History == other.History;

        public override bool Equals(object? obj) => Equals(obj as QosProfile);
        public override int GetHashCode() => ((int)Reliability * 3 + (int)Durability) * 31 + History.GetHashCode();
        public static bool operator ==(QosProfile? a, QosProfile? b) => a is null ? b is null : a.Equals(b);
        public static bool operator !=(QosProfile? a, QosProfile? b) => !(a == b);
        public override string ToString() => $"QosProfile({Reliability}, {Durability}, {History})";
    }
}
