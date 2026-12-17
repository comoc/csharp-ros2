// Port of swift-ros2 Sources/SwiftROS2Transport/NodeScopedSession.swift
// Node-aware entity creation seam.

using System;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// Entity creation bound to a specific ROS 2 node. <c>Ros2Node</c> casts its session to this
    /// interface and passes the owning node's name / namespace; when the cast fails it falls back
    /// to the plain <see cref="ITransportSession"/> create methods. Passing null for the node falls
    /// back to the session's single-node behaviour.
    /// </summary>
    /// <remarks>
    /// Swift provides default implementations of the two <c>serviceTypeHash</c> overloads that
    /// forward to the overloads without it; C# implementers write them explicitly.
    /// </remarks>
    internal interface INodeScopedSession
    {
        ITransportPublisher CreatePublisher(
            string topic, string typeName, string? typeHash, TransportQoS qos, string? nodeName, string? nodeNamespace);

        ITransportSubscriber CreateSubscriber(
            string topic, string typeName, string? typeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Action<byte[], ulong> handler);

        ITransportService CreateServiceServer(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace, Func<byte[], Task<byte[]>> handler);

        ITransportClient CreateServiceClient(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace);

        /// <summary>
        /// Create a Service Server keyed by the service-level type hash
        /// (<c>Ros2ServiceTypeInfo.ServiceTypeHash</c>), which rmw_zenoh_cpp keys services with.
        /// </summary>
        ITransportService CreateServiceServer(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash,
            string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler);

        /// <summary>Create a Service Client keyed by the service-level type hash.</summary>
        ITransportClient CreateServiceClient(
            string name, string serviceTypeName, string? requestTypeHash, string? responseTypeHash,
            string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace);

        ITransportActionServer CreateActionServer(
            string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes, TransportQoS qos,
            string? nodeName, string? nodeNamespace, TransportActionServerHandlers handlers);

        ITransportActionClient CreateActionClient(
            string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes, TransportQoS qos,
            string? nodeName, string? nodeNamespace);
    }
}
