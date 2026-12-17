// Port of swift-ros2 Sources/SwiftROS2/TopicGraph.swift
// The published topics of a context's ROS domain.

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// The QoS and the owning node of one publisher in the ROS graph. A reliability the transport cannot
    /// read as RELIABLE is reported as best effort, and a durability it cannot read as TRANSIENT_LOCAL as
    /// volatile, so a subscriber QoS derived from these values never asks for more than a publisher offers.
    /// </summary>
    public sealed class EndpointQos : IEquatable<EndpointQos>
    {
        public QosReliability Reliability { get; }

        /// <summary>Transient-local means late joiners can get its cached samples.</summary>
        public QosDurability Durability { get; }

        /// <summary>The owning node's name, or <c>_NODE_NAME_UNKNOWN_</c> when the transport cannot attribute it.</summary>
        public string NodeName { get; }

        /// <summary>The node's absolute namespace (<c>/</c> for root), or <c>_NODE_NAMESPACE_UNKNOWN_</c>.</summary>
        public string NodeNamespace { get; }

        public EndpointQos(QosReliability reliability, QosDurability durability, string nodeName, string nodeNamespace)
        {
            Reliability = reliability;
            Durability = durability;
            NodeName = nodeName;
            NodeNamespace = nodeNamespace;
        }

        internal static EndpointQos FromGraphEndpoint(GraphPublisherEndpoint endpoint) => new EndpointQos(
            endpoint.Reliability == TransportReliability.Reliable ? QosReliability.Reliable : QosReliability.BestEffort,
            endpoint.Durability == TransportDurability.TransientLocal ? QosDurability.TransientLocal : QosDurability.Volatile,
            endpoint.NodeName, endpoint.NodeNamespace);

        /// <summary>Node namespace, node name, then reliable before best effort, then volatile before transient-local.</summary>
        internal static int GraphOrder(EndpointQos lhs, EndpointQos rhs)
        {
            int c = string.CompareOrdinal(lhs.NodeNamespace, rhs.NodeNamespace);
            if (c != 0) return c;
            c = string.CompareOrdinal(lhs.NodeName, rhs.NodeName);
            if (c != 0) return c;
            c = Rank(lhs.Reliability == QosReliability.Reliable).CompareTo(Rank(rhs.Reliability == QosReliability.Reliable));
            if (c != 0) return c;
            return Rank(lhs.Durability == QosDurability.Volatile).CompareTo(Rank(rhs.Durability == QosDurability.Volatile));
        }

        private static int Rank(bool first) => first ? 0 : 1;

        public bool Equals(EndpointQos? o) => o != null && Reliability == o.Reliability && Durability == o.Durability
            && NodeName == o.NodeName && NodeNamespace == o.NodeNamespace;

        public override bool Equals(object? obj) => Equals(obj as EndpointQos);
        public override int GetHashCode() => (Reliability, Durability, NodeName, NodeNamespace).GetHashCode();
        public override string ToString() => $"{NodeNamespace} {NodeName} {Reliability}/{Durability}";
    }

    /// <summary>One published topic of the ROS graph, with the publishers of one type.</summary>
    public sealed class TopicInfo : IEquatable<TopicInfo>
    {
        /// <summary>The absolute topic name, for example <c>/kachaka/mapping/map</c>.</summary>
        public string Name { get; }

        /// <summary>
        /// The ROS type name, for example <c>nav_msgs/msg/OccupancyGrid</c>. A topic published with two types
        /// appears as two <see cref="TopicInfo"/> values with the same name.
        /// </summary>
        public string TypeName { get; }

        /// <summary>
        /// Every known publisher of the topic with this type, never empty. Sorted by node namespace, node
        /// name, reliability (reliable first) and durability (volatile first).
        /// </summary>
        public IReadOnlyList<EndpointQos> Publishers { get; }

        public TopicInfo(string name, string typeName, IReadOnlyList<EndpointQos> publishers)
        {
            Name = name;
            TypeName = typeName;
            Publishers = publishers;
        }

        /// <summary>
        /// Groups <paramref name="endpoints"/> by topic name and type and sorts the groups and their publishers,
        /// the shape <see cref="Ros2Context.TopicGraphAsync"/> returns on every transport.
        /// </summary>
        internal static IReadOnlyList<TopicInfo> FromEndpoints(IEnumerable<GraphPublisherEndpoint> endpoints)
        {
            var result = endpoints
                .GroupBy(e => (e.TopicName, e.TypeName))
                .Select(g =>
                {
                    var pubs = g.Select(EndpointQos.FromGraphEndpoint).ToList();
                    pubs.Sort(EndpointQos.GraphOrder);
                    return new TopicInfo(g.Key.TopicName, g.Key.TypeName, pubs);
                })
                .ToList();
            result.Sort((a, b) =>
            {
                int c = string.CompareOrdinal(a.Name, b.Name);
                return c != 0 ? c : string.CompareOrdinal(a.TypeName, b.TypeName);
            });
            return result;
        }

        public bool Equals(TopicInfo? o) => o != null && Name == o.Name && TypeName == o.TypeName
            && Publishers.SequenceEqual(o.Publishers);

        public override bool Equals(object? obj) => Equals(obj as TopicInfo);
        public override int GetHashCode() => (Name, TypeName).GetHashCode();
        public override string ToString() => $"{Name} [{TypeName}] ({Publishers.Count} publishers)";
    }
}
