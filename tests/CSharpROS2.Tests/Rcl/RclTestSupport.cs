// Test helpers for the tests that drive the real csros2_rcl bridge (Tests/SwiftROS2RCLTests).
//
// csros2_rcl.dll links rcl / rmw / rosidl from a ROS 2 install, so it loads only when that install's
// bin directory is on PATH (call the install's local_setup.ps1 first, see docs/RCL-WINDOWS.md).
// XCTest compiled these tests out without SWIFT_ROS2_RCL; here they are reported as skipped instead.

using System;
using System.IO;
using System.Runtime.InteropServices;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    /// <summary>
    /// The native rcl tests run one at a time: they mutate process-global env slots
    /// (CYCLONEDDS_URI, ZENOH_*, RMW_IMPLEMENTATION) and rcl contexts read them.
    /// </summary>
    [CollectionDefinition(Name, DisableParallelization = true)]
    public sealed class RclNativeCollection
    {
        public const string Name = "RclNative";
    }

    internal static class RclTestSupport
    {
        private static readonly Lazy<string?> LoadFailure = new Lazy<string?>(() =>
        {
            var path = Path.Combine(AppContext.BaseDirectory, RclNative.LibraryName + ".dll");
            if (RuntimeInformation.IsOSPlatform(OSPlatform.Windows) && !File.Exists(path))
                return "csros2_rcl.dll not built (native/build-rcl, see docs/RCL-WINDOWS.md)";
            if (NativeLibrary.TryLoad(RclNative.LibraryName, typeof(RclNative).Assembly, null, out _)) return null;
            return "csros2_rcl could not be loaded (put the ROS 2 install's bin on PATH, see docs/RCL-WINDOWS.md)";
        });

        /// <summary>Null when csros2_rcl loads; otherwise why it does not.</summary>
        internal static string? NativeSkipReason => LoadFailure.Value;

        /// <summary>
        /// Null when an rcl context can be opened: csros2_rcl loads and AMENT_PREFIX_PATH points at
        /// the install (rmw_implementation finds the rmw through the ament index).
        /// </summary>
        internal static string? LiveSkipReason
        {
            get
            {
                if (NativeSkipReason != null) return NativeSkipReason;
                if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable("AMENT_PREFIX_PATH")))
                    return "AMENT_PREFIX_PATH is not set (source the ROS 2 install's local_setup.ps1)";
                return null;
            }
        }

        internal static string? Env(string name) => NativeEnvironment.Get(name);

        internal static void SetEnv(string name, string? value) => NativeEnvironment.Set(name, value);
    }

    /// <summary>A fact that needs csros2_rcl.dll loadable; skipped otherwise.</summary>
    public sealed class RclFactAttribute : FactAttribute
    {
        public RclFactAttribute()
        {
            var reason = RclTestSupport.NativeSkipReason;
            if (reason != null) Skip = reason;
        }
    }

    /// <summary>A fact that opens a real rcl context; skipped without the ROS 2 runtime.</summary>
    public sealed class RclLiveFactAttribute : FactAttribute
    {
        public RclLiveFactAttribute()
        {
            var reason = RclTestSupport.LiveSkipReason;
            if (reason != null) Skip = reason;
        }
    }

    /// <summary>Snapshots env slots and restores them on dispose (Swift's setUp / tearDown pairs).</summary>
    internal sealed class EnvSnapshot : IDisposable
    {
        private readonly (string Name, string? Value)[] _saved;

        internal EnvSnapshot(params string[] names)
        {
            _saved = new (string, string?)[names.Length];
            for (int i = 0; i < names.Length; i++) _saved[i] = (names[i], RclTestSupport.Env(names[i]));
        }

        public void Dispose()
        {
            foreach (var (name, value) in _saved) RclTestSupport.SetEnv(name, value);
        }
    }

    /// <summary>Stand-in node handle: the gates fire before the node handle is inspected.</summary>
    internal sealed class FakeNodeHandle : IRclNodeHandle
    {
    }
}
