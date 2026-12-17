// Port of swift-ros2 Sources/SwiftROS2Wire/ZenohWireCodec+Graph.swift
// Reading the publishers of the ROS graph from rmw_zenoh liveliness tokens.

using System;
using System.Linq;
using CSharpROS2.Messages;

namespace CSharpROS2.Wire
{
    /// <summary>One publisher announced by an <c>MP</c> liveliness token.</summary>
    internal sealed class ZenohPublisherTokenInfo : IEquatable<ZenohPublisherTokenInfo>
    {
        public string TopicName { get; }
        public string TypeName { get; }
        public QoSPolicy.ReliabilityKind Reliability { get; }
        public QoSPolicy.DurabilityKind Durability { get; }
        public string NodeName { get; }
        public string NodeNamespace { get; }

        public ZenohPublisherTokenInfo(string topicName, string typeName, QoSPolicy.ReliabilityKind reliability,
            QoSPolicy.DurabilityKind durability, string nodeName, string nodeNamespace)
        {
            TopicName = topicName;
            TypeName = typeName;
            Reliability = reliability;
            Durability = durability;
            NodeName = nodeName;
            NodeNamespace = nodeNamespace;
        }

        public bool Equals(ZenohPublisherTokenInfo? o) => o != null && TopicName == o.TopicName && TypeName == o.TypeName
            && Reliability == o.Reliability && Durability == o.Durability && NodeName == o.NodeName
            && NodeNamespace == o.NodeNamespace;

        public override bool Equals(object? obj) => Equals(obj as ZenohPublisherTokenInfo);

        public override int GetHashCode() => TopicName.GetHashCode() ^ NodeName.GetHashCode();
    }

    public readonly partial struct ZenohWireCodec
    {
        /// <summary>The liveliness query for every publisher (<c>MP</c> token) of the domain.</summary>
        internal string MakePublisherLivelinessQuery(int domainId) => $"@ros2_lv/{domainId}/*/*/*/MP/**";

        /// <summary>
        /// Read a publisher's liveliness token. Returns null for a token that is not <c>MP</c>,
        /// has fewer than 12 components, or whose QoS component is malformed.
        /// </summary>
        internal static ZenohPublisherTokenInfo? ParsePublisherToken(string token)
        {
            var parts = token.Split('/');
            if (parts.Length < 12 || parts[0] != "@ros2_lv" || parts[5] != "MP") return null;
            int qosIndex = IsTypeHashComponent(parts[11]) ? 12 : 11;
            if (qosIndex >= parts.Length) return null;
            if (!ParseTokenQoS(parts[qosIndex], out var reliability, out var durability)) return null;
            var nodeName = parts[8];
            var topic = Demangle(parts[9]);
            if (nodeName.Length == 0 || topic == "/" || parts[10].Length == 0) return null;
            return new ZenohPublisherTokenInfo(
                topic,
                TypeNameConverter.ToROSTypeName(parts[10]),
                reliability,
                durability,
                nodeName,
                Demangle(parts[7]));
        }

        private static bool IsTypeHashComponent(string component) =>
            component.StartsWith("RIHS01_", StringComparison.Ordinal)
            || component == Ros2DistroWireExtensions.TypeHashPlaceholderValue;

        private static bool ParseTokenQoS(string component, out QoSPolicy.ReliabilityKind reliability,
            out QoSPolicy.DurabilityKind durability)
        {
            reliability = default;
            durability = default;
            var fields = component.Split(':');
            if (fields.Length != 6 || !fields[2].Contains(",")) return false;
            reliability = fields[0].Length == 0 || fields[0] == "1"
                ? QoSPolicy.ReliabilityKind.Reliable : QoSPolicy.ReliabilityKind.BestEffort;
            durability = fields[1] == "1" ? QoSPolicy.DurabilityKind.TransientLocal : QoSPolicy.DurabilityKind.Volatile;
            return true;
        }

        private static string Demangle(string mangled) =>
            "/" + string.Join("/", mangled.Split(new[] { '%' }, StringSplitOptions.RemoveEmptyEntries));
    }
}
