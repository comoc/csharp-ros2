// Port of swift-ros2 Sources/SwiftROS2Wire/ROS2Distro+Wire.swift
// Wire-format facts per distribution.

using CSharpROS2.Messages;

namespace CSharpROS2.Wire
{
    public static class Ros2DistroWireExtensions
    {
        /// <summary>Placeholder written in key expressions for distributions without type hashes.</summary>
        public const string TypeHashPlaceholderValue = "TypeHashNotSupported";

        /// <summary>Placeholder written in key expressions for distributions without type hashes.</summary>
        public static string TypeHashPlaceholder(this Ros2Distro distro) => TypeHashPlaceholderValue;

        /// <summary>The type-hash component of a key expression.</summary>
        public static string FormatTypeHash(this Ros2Distro distro, string? typeHash) =>
            distro.SupportsTypeHash() ? (typeHash ?? "") : TypeHashPlaceholderValue;

        /// <summary>Whether the key expression always includes the type-hash segment.</summary>
        public static bool AlwaysIncludeTypeHashInKey(this Ros2Distro distro) => distro.IsLegacySchema();

        /// <summary>
        /// Whether rmw_zenoh on this distribution routes messages with <c>uint8[]</c> fields
        /// through buffer endpoints (Lyrical and later).
        /// </summary>
        public static bool UsesZenohBufferEndpoints(this Ros2Distro distro)
        {
            switch (distro)
            {
                case Ros2Distro.Humble:
                case Ros2Distro.Jazzy:
                case Ros2Distro.Kilted:
                    return false;
                default:
                    return true;
            }
        }
    }
}
