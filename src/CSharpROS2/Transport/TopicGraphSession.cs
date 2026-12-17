// Port of swift-ros2 Sources/SwiftROS2Transport/TopicGraphSession.swift
// The seam the umbrella's topic graph reads publishers through.

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    /// <summary>One publisher of the ROS graph as a transport sees it.</summary>
    internal sealed class GraphPublisherEndpoint : IEquatable<GraphPublisherEndpoint>
    {
        /// <summary>The node name <c>ros2 topic info -v</c> shows for a publisher it cannot attribute.</summary>
        public const string UnknownNodeName = "_NODE_NAME_UNKNOWN_";

        /// <summary>The node namespace <c>ros2 topic info -v</c> shows for a publisher it cannot attribute.</summary>
        public const string UnknownNodeNamespace = "_NODE_NAMESPACE_UNKNOWN_";

        public string TopicName { get; }
        public string TypeName { get; }
        public TransportReliability Reliability { get; }
        public TransportDurability Durability { get; }
        public string NodeName { get; }
        public string NodeNamespace { get; }

        public GraphPublisherEndpoint(string topicName, string typeName, TransportReliability reliability,
            TransportDurability durability, string nodeName, string nodeNamespace)
        {
            TopicName = topicName;
            TypeName = typeName;
            Reliability = reliability;
            Durability = durability;
            NodeName = nodeName;
            NodeNamespace = nodeNamespace;
        }

        public bool Equals(GraphPublisherEndpoint? o) => o != null && TopicName == o.TopicName && TypeName == o.TypeName
            && Reliability == o.Reliability && Durability == o.Durability && NodeName == o.NodeName
            && NodeNamespace == o.NodeNamespace;

        public override bool Equals(object? obj) => Equals(obj as GraphPublisherEndpoint);

        public override int GetHashCode() =>
            (TopicName, TypeName, Reliability, Durability, NodeName, NodeNamespace).GetHashCode();

        public override string ToString() =>
            $"{TopicName} [{TypeName}] {Reliability}/{Durability} {NodeNamespace} {NodeName}";
    }

    /// <summary>
    /// A session that can list the publishers of its ROS domain. <c>Ros2Context.TopicGraph()</c> casts
    /// its session to this interface and reports the topic graph as unsupported when the cast fails.
    /// </summary>
    internal interface ITopicGraphSession : ITransportSession
    {
        /// <summary>
        /// Every publisher of the domain the session can see, including its own, in any order.
        /// Throws <c>NotConnected</c> when the session is closed or lost, <c>SessionUnhealthy</c> when
        /// the graph cannot be read right now.
        /// </summary>
        Task<IReadOnlyList<GraphPublisherEndpoint>> PublisherEndpointsAsync(CancellationToken cancellationToken = default);
    }
}
