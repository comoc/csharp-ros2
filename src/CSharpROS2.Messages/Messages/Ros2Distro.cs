// Port of swift-ros2-rosidl SwiftROS2Messages/ROS2Distro.swift (Apache-2.0).

using System;

namespace CSharpROS2.Messages
{
    /// <summary>
    /// ROS 2 distributions. The numeric value is the release order, so distributions compare
    /// with &lt; and &gt;. New distributions are added in minor releases: a switch over this
    /// enum must have a default branch.
    /// </summary>
    public enum Ros2Distro
    {
        Humble = 0,
        Jazzy = 1,
        Kilted = 2,
        Lyrical = 3,
        Rolling = 4,
    }

    public static class Ros2DistroExtensions
    {
        /// <summary>All distributions, oldest first.</summary>
        public static readonly Ros2Distro[] All =
        {
            Ros2Distro.Humble, Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical, Ros2Distro.Rolling,
        };

        /// <summary>Humble predates type hashes (RIHS01) and some schema changes.</summary>
        public static bool IsLegacySchema(this Ros2Distro distro) => distro == Ros2Distro.Humble;

        public static bool SupportsTypeHash(this Ros2Distro distro) => !distro.IsLegacySchema();

        /// <summary>The lowercase name ROS uses, e.g. <c>jazzy</c>.</summary>
        public static string RawValue(this Ros2Distro distro) => distro.ToString().ToLowerInvariant();

        /// <summary>The capitalized name, e.g. <c>Jazzy</c>.</summary>
        public static string DisplayName(this Ros2Distro distro) => distro.ToString();

        public static bool TryParse(string? name, out Ros2Distro distro)
        {
            distro = default;
            if (string.IsNullOrEmpty(name)) return false;
            return Enum.TryParse(name, true, out distro) && Enum.IsDefined(typeof(Ros2Distro), distro);
        }
    }
}
