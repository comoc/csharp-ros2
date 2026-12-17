// Port of swift-ros2 Sources/SwiftROS2/Internal/WireModeMismatch.swift
// Detects and logs a Ros2Context whose transport wireMode differs from its distro.

using System;
using System.Diagnostics;
using CSharpROS2.Messages;

namespace CSharpROS2.Internal
{
    /// <summary>
    /// The check that warns when a context's explicit <see cref="Transport.TransportConfig.WireMode"/>
    /// and its distro name different distributions.
    /// </summary>
    internal static class WireModeMismatch
    {
        /// <summary>The log line, or null when there is nothing to report.</summary>
        public static string? Warning(Ros2Distro? wireMode, Ros2Distro distro)
        {
            if (wireMode == null || wireMode.Value == distro) return null;
            return $"Ros2Context was created with TransportConfig.WireMode {wireMode.Value.RawValue()} and distro "
                + $"{distro.RawValue()}. The wireMode decides the wire format of the session (Zenoh key "
                + "expressions and tokens, DDS ros_discovery_info), and the distro still decides the type "
                + "hash and schema handling of the entities. Pass the host's distribution as both, or "
                + "leave wireMode unset.";
        }

        /// <summary>The default sink: <see cref="Trace"/>.</summary>
        public static readonly Action<string> LogToSystem = line => Trace.TraceWarning("csharp-ros2: warning: " + line);
    }
}
