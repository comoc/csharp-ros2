// Port of swift-ros2 Sources/SwiftROS2Wire/TypeNameConverter.swift
// Utilities for ROS 2 / DDS type name conversion

using System;
using System.Linq;

namespace CSharpROS2.Wire
{
    /// <summary>Shared utilities for ROS 2 type and topic name conversion.</summary>
    public static class TypeNameConverter
    {
        /// <summary>DDS type name for <c>action_msgs/srv/CancelGoal_Request</c>.</summary>
        public const string CancelGoalRequestDDSTypeName = "action_msgs::srv::dds_::CancelGoal_Request_";

        /// <summary>DDS type name for <c>action_msgs/srv/CancelGoal_Response</c>.</summary>
        public const string CancelGoalResponseDDSTypeName = "action_msgs::srv::dds_::CancelGoal_Response_";

        /// <summary>DDS type name of the <c>action_msgs/srv/CancelGoal</c> service.</summary>
        public const string CancelGoalServiceDDSTypeName = "action_msgs::srv::dds_::CancelGoal_";

        /// <summary>DDS type name for <c>action_msgs/msg/GoalStatusArray</c>.</summary>
        public const string GoalStatusArrayDDSTypeName = "action_msgs::msg::dds_::GoalStatusArray_";

        /// <summary>Strip leading "/" from a namespace.</summary>
        public static string StripLeadingSlash(string ns) => ns.StartsWith("/", StringComparison.Ordinal) ? ns.Substring(1) : ns;

        /// <summary>"sensor_msgs/msg/Imu" -> "sensor_msgs::msg::dds_::Imu_"</summary>
        public static string ToDDSTypeName(string typeName) => DdsName(typeName, "");

        /// <summary>"std_srvs/srv/Trigger" -> "std_srvs::srv::dds_::Trigger_"</summary>
        public static string ToDDSServiceTypeName(string serviceTypeName) => ToDDSTypeName(serviceTypeName);

        /// <summary>"example_interfaces/srv/AddTwoInts" -> "example_interfaces::srv::dds_::AddTwoInts_Request_"</summary>
        public static string ToDDSServiceRequestTypeName(string serviceTypeName) => DdsName(serviceTypeName, "_Request");

        /// <summary>"example_interfaces/srv/AddTwoInts" -> "example_interfaces::srv::dds_::AddTwoInts_Response_"</summary>
        public static string ToDDSServiceResponseTypeName(string serviceTypeName) => DdsName(serviceTypeName, "_Response");

        /// <summary>
        /// The DDS type name for one of an action's per-action synthesized roles
        /// (<c>SendGoal</c>, <c>GetResult</c>, <c>FeedbackMessage</c>).
        /// </summary>
        public static string ToDDSActionRoleTypeName(string actionTypeName, string role, string? suffix) =>
            DdsName(actionTypeName, "_" + role + (suffix != null ? "_" + suffix : ""));

        /// <summary>
        /// Convert a DDS type name back to the ROS form: the inverse of <see cref="ToDDSTypeName"/>.
        /// </summary>
        internal static string ToROSTypeName(string ddsName)
        {
            var parts = ddsName.Split(new[] { "::" }, StringSplitOptions.None);
            if (parts.Length != 4 || parts[2] != "dds_" || parts[3].Length <= 1 || !parts[3].EndsWith("_", StringComparison.Ordinal)
                || parts[0].Length == 0 || parts[1].Length == 0)
            {
                return string.Join("/", parts);
            }
            return $"{parts[0]}/{parts[1]}/{parts[3].Substring(0, parts[3].Length - 1)}";
        }

        private static string DdsName(string rosName, string suffix)
        {
            var parts = rosName.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length != 3)
                return rosName.Replace("/", "::") + suffix + "_";
            return $"{parts[0]}::{parts[1]}::dds_::{parts[2]}{suffix}_";
        }
    }
}
