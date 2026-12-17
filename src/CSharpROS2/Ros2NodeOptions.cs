// Port of swift-ros2 Sources/SwiftROS2/ROS2NodeOptions.swift

using System;

namespace CSharpROS2
{
    /// <summary>Configuration toggles applied at <see cref="Ros2Node"/> construction time.</summary>
    public sealed class Ros2NodeOptions : IEquatable<Ros2NodeOptions>
    {
        /// <summary>
        /// Whether <see cref="Ros2Context.CreateNodeAsync"/> registers the six <c>rcl_interfaces</c>
        /// parameter services (<c>get_parameters</c>, <c>set_parameters</c>, <c>set_parameters_atomically</c>,
        /// <c>list_parameters</c>, <c>describe_parameters</c>, <c>get_parameter_types</c>) under
        /// <c>&lt;node_fqn&gt;/&lt;service&gt;</c>. rclcpp / rclpy register these unconditionally.
        /// </summary>
        public bool StartParameterServices { get; }

        public Ros2NodeOptions(bool startParameterServices = true)
        {
            StartParameterServices = startParameterServices;
        }

        /// <summary>Default options: auto-register parameter services.</summary>
        public static readonly Ros2NodeOptions Default = new Ros2NodeOptions();

        public bool Equals(Ros2NodeOptions? other) => other != null && StartParameterServices == other.StartParameterServices;
        public override bool Equals(object? obj) => Equals(obj as Ros2NodeOptions);
        public override int GetHashCode() => StartParameterServices ? 1 : 0;
    }
}
