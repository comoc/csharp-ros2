// Port of swift-ros2 Sources/SwiftROS2Transport/RclClientProtocol.swift
// FFI seam for the real-rcl backend. Interfaces only: the RCL session and client are
// ported separately.

using System;
using System.Collections.Generic;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    /// <summary>Opaque handle to an rcl node owned by the client.</summary>
    internal interface IRclNodeHandle
    {
    }

    /// <summary>Opaque handle to an rcl publisher owned by the client.</summary>
    internal interface IRclPublisherHandle
    {
        bool IsActive { get; }
        void Close();
    }

    internal interface IRclSubscriptionHandle
    {
        bool IsActive { get; }
    }

    internal interface IRclServiceHandle
    {
        bool IsActive { get; }
    }

    internal interface IRclClientHandle
    {
        bool IsActive { get; }
    }

    internal interface IRclActionServerHandle
    {
        bool IsActive { get; }
    }

    internal interface IRclActionClientHandle
    {
        bool IsActive { get; }
    }

    /// <summary>rcl_action goal state-machine events (mirrors <c>rcl_action_goal_event_t</c>).</summary>
    internal enum RclGoalEvent
    {
        Execute = 0,
        CancelGoal = 1,
        Succeed = 2,
        Abort = 3,
        Canceled = 4,
    }

    /// <summary>One <c>action_msgs/msg/GoalStatus</c> entry as taken by the rcl action client.</summary>
    internal sealed class RclGoalStatusRecord : IEquatable<RclGoalStatusRecord>
    {
        public byte[] GoalId { get; }
        public int StampSec { get; }
        public uint StampNanosec { get; }
        public sbyte Status { get; }

        public RclGoalStatusRecord(byte[] goalId, int stampSec, uint stampNanosec, sbyte status)
        {
            GoalId = goalId;
            StampSec = stampSec;
            StampNanosec = stampNanosec;
            Status = status;
        }

        public bool Equals(RclGoalStatusRecord? o) => o != null && GoalId.AsSpanEquals(o.GoalId)
            && StampSec == o.StampSec && StampNanosec == o.StampNanosec && Status == o.Status;
        public override bool Equals(object? obj) => Equals(obj as RclGoalStatusRecord);
        public override int GetHashCode() => ByteArrayComparer.Instance.GetHashCode(GoalId) ^ Status;
    }

    /// <summary>
    /// Wait-thread callbacks of an rcl action server: raw request CDR (with header) plus the opaque
    /// 24-byte request-id blob to echo into the matching send call.
    /// </summary>
    internal sealed class RclActionServerCallbacks
    {
        public Action<byte[], byte[]> OnGoalRequest { get; }
        public Action<byte[], byte[]> OnCancelRequest { get; }
        public Action<byte[], byte[]> OnResultRequest { get; }

        public RclActionServerCallbacks(Action<byte[], byte[]> onGoalRequest, Action<byte[], byte[]> onCancelRequest,
            Action<byte[], byte[]> onResultRequest)
        {
            OnGoalRequest = onGoalRequest;
            OnCancelRequest = onCancelRequest;
            OnResultRequest = onResultRequest;
        }
    }

    /// <summary>Wait-thread callbacks of an rcl action client.</summary>
    internal sealed class RclActionClientCallbacks
    {
        public Action<long, byte[]> OnGoalResponse { get; }
        public Action<long, byte[]> OnCancelResponse { get; }
        public Action<long, byte[]> OnResultResponse { get; }
        public Action<byte[]> OnFeedback { get; }
        public Action<IReadOnlyList<RclGoalStatusRecord>> OnStatus { get; }

        public RclActionClientCallbacks(Action<long, byte[]> onGoalResponse, Action<long, byte[]> onCancelResponse,
            Action<long, byte[]> onResultResponse, Action<byte[]> onFeedback,
            Action<IReadOnlyList<RclGoalStatusRecord>> onStatus)
        {
            OnGoalResponse = onGoalResponse;
            OnCancelResponse = onCancelResponse;
            OnResultResponse = onResultResponse;
            OnFeedback = onFeedback;
            OnStatus = onStatus;
        }
    }

    /// <summary>One publisher as rcl's graph reports it, with rmw's own QoS policy values.</summary>
    internal sealed class RclGraphPublisherRecord : IEquatable<RclGraphPublisherRecord>
    {
        /// <summary><c>RMW_QOS_POLICY_RELIABILITY_RELIABLE</c>; every other value reads as best effort.</summary>
        public const int RmwReliabilityReliable = 1;

        /// <summary><c>RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL</c>; every other value reads as volatile.</summary>
        public const int RmwDurabilityTransientLocal = 1;

        public string TopicName { get; }
        public string TypeName { get; }
        public int Reliability { get; }
        public int Durability { get; }
        public string NodeName { get; }
        public string NodeNamespace { get; }

        public RclGraphPublisherRecord(string topicName, string typeName, int reliability, int durability,
            string nodeName, string nodeNamespace)
        {
            TopicName = topicName;
            TypeName = typeName;
            Reliability = reliability;
            Durability = durability;
            NodeName = nodeName;
            NodeNamespace = nodeNamespace;
        }

        public bool Equals(RclGraphPublisherRecord? o) => o != null && TopicName == o.TopicName && TypeName == o.TypeName
            && Reliability == o.Reliability && Durability == o.Durability && NodeName == o.NodeName
            && NodeNamespace == o.NodeNamespace;
        public override bool Equals(object? obj) => Equals(obj as RclGraphPublisherRecord);
        public override int GetHashCode() => TopicName.GetHashCode() ^ NodeName.GetHashCode();
    }

    /// <summary>
    /// Lifecycle + publish + subscribe + service + action operations of the rcl C bridge
    /// (Swift <c>RclClientProtocol</c>). Swift defaults: <c>PublisherMatchedCount</c> → null;
    /// <c>GraphPublishers</c> → throws <c>UnsupportedFeature("topic graph")</c>.
    /// </summary>
    internal interface IRclClient
    {
        bool IsAvailable { get; }

        /// <summary>
        /// <paramref name="transportType"/> selects the rmw where that is a runtime choice and is
        /// authoritative: do not re-infer it from <paramref name="zenohRouterLocator"/>.
        /// </summary>
        void CreateContext(int domainId, TransportType transportType, IReadOnlyList<string> unicastPeerAddresses,
            string? networkInterface, string? zenohRouterLocator);

        void DestroyContext();

        IRclNodeHandle CreateNode(string name, string @namespace);
        void DestroyNode(IRclNodeHandle node);

        IRclPublisherHandle CreatePublisher(IRclNodeHandle node, string typeName, string? typeHash, string topic, TransportQoS qos);

        /// <summary>Publish pre-serialized CDR bytes (XCDR1 incl. the 4-byte encapsulation header).</summary>
        void PublishSerialized(IRclPublisherHandle publisher, byte[] data);

        int? PublisherMatchedCount(IRclPublisherHandle publisher);

        IRclSubscriptionHandle CreateSubscription(IRclNodeHandle node, string typeName, string? typeHash, string topic,
            TransportQoS qos, Action<byte[], ulong> handler);

        void DestroySubscription(IRclSubscriptionHandle subscription);

        IRclServiceHandle CreateServiceServer(IRclNodeHandle node, string srvTypeName, string serviceName, TransportQoS qos,
            Action<byte[], byte[]> onRequest);

        void SendResponse(IRclServiceHandle service, byte[] requestId, byte[] data);

        void DestroyServiceServer(IRclServiceHandle service);

        IRclClientHandle CreateServiceClient(IRclNodeHandle node, string srvTypeName, string serviceName, TransportQoS qos,
            Action<long, byte[]> onResponse);

        long SendRequest(IRclClientHandle client, byte[] data);

        bool ServerAvailable(IRclClientHandle client);

        void DestroyServiceClient(IRclClientHandle client);

        // MARK: Actions

        IRclActionServerHandle CreateActionServer(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionServerCallbacks callbacks);

        void SendGoalResponse(IRclActionServerHandle server, byte[] requestId, byte[] data);
        void SendCancelResponse(IRclActionServerHandle server, byte[] requestId, byte[] data);
        void SendResultResponse(IRclActionServerHandle server, byte[] requestId, byte[] data);
        void PublishActionFeedback(IRclActionServerHandle server, byte[] data);
        void PublishActionStatus(IRclActionServerHandle server);
        void AcceptGoal(IRclActionServerHandle server, byte[] goalId, int stampSec, uint stampNanosec);
        void UpdateGoalState(IRclActionServerHandle server, byte[] goalId, RclGoalEvent @event);
        void NotifyGoalDone(IRclActionServerHandle server);
        void DestroyActionServer(IRclActionServerHandle server);

        IRclActionClientHandle CreateActionClient(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionClientCallbacks callbacks);

        long SendGoalRequest(IRclActionClientHandle client, byte[] data);
        long SendCancelRequest(IRclActionClientHandle client, byte[] data);
        long SendResultRequest(IRclActionClientHandle client, byte[] data);
        bool ActionServerAvailable(IRclActionClientHandle client);
        void DestroyActionClient(IRclActionClientHandle client);

        // MARK: Graph

        /// <summary>Every publisher in <paramref name="node"/>'s view of the ROS graph.</summary>
        IReadOnlyList<RclGraphPublisherRecord> GraphPublishers(IRclNodeHandle node);
    }
}
