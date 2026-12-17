// Port of swift-ros2 Sources/SwiftROS2Wire/DDSWireCodec.swift
// Wire format codec for DDS (rmw_cyclonedds) compatibility

using System;

namespace CSharpROS2.Wire
{
    /// <summary>DDS topic naming and type name mangling for rmw_cyclonedds_cpp compatibility.</summary>
    public readonly struct DDSWireCodec
    {
        /// <summary>"/robot/imu" -> "rt/robot/imu"</summary>
        public string DdsTopic(string rosTopic) => "rt/" + TypeNameConverter.StripLeadingSlash(rosTopic);

        /// <summary>"sensor_msgs/msg/Imu" -> "sensor_msgs::msg::dds_::Imu_"</summary>
        public string DdsTypeName(string rosTypeName) => TypeNameConverter.ToDDSTypeName(rosTypeName);

        /// <summary>USER_DATA QoS string for DDS discovery: "typehash=RIHS01_...;"</summary>
        public string? UserDataString(string? typeHash) =>
            string.IsNullOrEmpty(typeHash) ? null : $"typehash={typeHash};";

        /// <summary>Names emitted for a DDS service: paired request / reply topics + DDS type names.</summary>
        public sealed class ServiceTopicNames : IEquatable<ServiceTopicNames>
        {
            public string RequestTopic { get; }
            public string ReplyTopic { get; }
            public string RequestTypeName { get; }
            public string ReplyTypeName { get; }

            public ServiceTopicNames(string requestTopic, string replyTopic, string requestTypeName, string replyTypeName)
            {
                RequestTopic = requestTopic;
                ReplyTopic = replyTopic;
                RequestTypeName = requestTypeName;
                ReplyTypeName = replyTypeName;
            }

            public bool Equals(ServiceTopicNames? o) => o != null && RequestTopic == o.RequestTopic
                && ReplyTopic == o.ReplyTopic && RequestTypeName == o.RequestTypeName && ReplyTypeName == o.ReplyTypeName;

            public override bool Equals(object? obj) => Equals(obj as ServiceTopicNames);

            public override int GetHashCode() => RequestTopic.GetHashCode() ^ ReplyTypeName.GetHashCode();
        }

        /// <summary>rq/&lt;service&gt;Request and rr/&lt;service&gt;Reply plus their DDS type names.</summary>
        public ServiceTopicNames GetServiceTopicNames(string serviceName, string serviceTypeName)
        {
            var cleanService = TypeNameConverter.StripLeadingSlash(serviceName);
            return new ServiceTopicNames(
                $"rq/{cleanService}Request",
                $"rr/{cleanService}Reply",
                TypeNameConverter.ToDDSServiceRequestTypeName(serviceTypeName),
                TypeNameConverter.ToDDSServiceResponseTypeName(serviceTypeName));
        }

        /// <summary>Names emitted for a DDS action: 6 rq/rr topics + 2 rt topics + their DDS type names.</summary>
        public sealed class ActionTopicNames : IEquatable<ActionTopicNames>
        {
            public string SendGoalRequestTopic { get; set; } = "";
            public string SendGoalReplyTopic { get; set; } = "";
            public string CancelGoalRequestTopic { get; set; } = "";
            public string CancelGoalReplyTopic { get; set; } = "";
            public string GetResultRequestTopic { get; set; } = "";
            public string GetResultReplyTopic { get; set; } = "";
            public string FeedbackTopic { get; set; } = "";
            public string StatusTopic { get; set; } = "";

            public string SendGoalRequestTypeName { get; set; } = "";
            public string SendGoalReplyTypeName { get; set; } = "";
            public string CancelGoalRequestTypeName { get; set; } = "";
            public string CancelGoalReplyTypeName { get; set; } = "";
            public string GetResultRequestTypeName { get; set; } = "";
            public string GetResultReplyTypeName { get; set; } = "";
            public string FeedbackTypeName { get; set; } = "";
            public string StatusTypeName { get; set; } = "";

            private string Key => string.Join("|", SendGoalRequestTopic, SendGoalReplyTopic, CancelGoalRequestTopic,
                CancelGoalReplyTopic, GetResultRequestTopic, GetResultReplyTopic, FeedbackTopic, StatusTopic,
                SendGoalRequestTypeName, SendGoalReplyTypeName, CancelGoalRequestTypeName, CancelGoalReplyTypeName,
                GetResultRequestTypeName, GetResultReplyTypeName, FeedbackTypeName, StatusTypeName);

            public bool Equals(ActionTopicNames? other) => other != null && Key == other.Key;

            public override bool Equals(object? obj) => Equals(obj as ActionTopicNames);

            public override int GetHashCode() => Key.GetHashCode();
        }

        /// <summary>The DDS topic / type names for an action under <c>&lt;ns&gt;/&lt;name&gt;/_action/</c>.</summary>
        public ActionTopicNames GetActionTopicNames(string @namespace, string actionName, string actionTypeName)
        {
            var cleanNS = TypeNameConverter.StripLeadingSlash(@namespace);
            var cleanAction = TypeNameConverter.StripLeadingSlash(actionName);
            var actionPath = cleanNS.Length == 0 ? cleanAction : $"{cleanNS}/{cleanAction}";
            var basePath = $"{actionPath}/_action";

            return new ActionTopicNames
            {
                SendGoalRequestTopic = $"rq/{basePath}/send_goalRequest",
                SendGoalReplyTopic = $"rr/{basePath}/send_goalReply",
                CancelGoalRequestTopic = $"rq/{basePath}/cancel_goalRequest",
                CancelGoalReplyTopic = $"rr/{basePath}/cancel_goalReply",
                GetResultRequestTopic = $"rq/{basePath}/get_resultRequest",
                GetResultReplyTopic = $"rr/{basePath}/get_resultReply",
                FeedbackTopic = $"rt/{basePath}/feedback",
                StatusTopic = $"rt/{basePath}/status",
                SendGoalRequestTypeName = TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "SendGoal", "Request"),
                SendGoalReplyTypeName = TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "SendGoal", "Response"),
                CancelGoalRequestTypeName = TypeNameConverter.CancelGoalRequestDDSTypeName,
                CancelGoalReplyTypeName = TypeNameConverter.CancelGoalResponseDDSTypeName,
                GetResultRequestTypeName = TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "GetResult", "Request"),
                GetResultReplyTypeName = TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "GetResult", "Response"),
                FeedbackTypeName = TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "FeedbackMessage", null),
                StatusTypeName = TypeNameConverter.GoalStatusArrayDDSTypeName,
            };
        }
    }
}
