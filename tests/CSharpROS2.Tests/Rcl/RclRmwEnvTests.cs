// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclLinuxRmwEnvTests.swift
// Windows uses the Linux runtime-rmw arm: the rmw is process-global and chosen by
// RMW_IMPLEMENTATION, which RclClient sets from the transport type before rcl_init and restores.

using CSharpROS2.Native.Rcl;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclRmwEnvTests
    {
        private const string Rmw = "RMW_IMPLEMENTATION";

        [Fact]
        public void TestZenohSelectsRmwZenohAndRestores()
        {
            using (new EnvSnapshot(Rmw))
            {
                RclTestSupport.SetEnv(Rmw, null);
                var c = new RclClient();
                c.ApplyRmwImplementationEnv(zenoh: true);
                Assert.Equal("rmw_zenoh_cpp", RclTestSupport.Env(Rmw));
                c.RestoreRmwImplementationEnv();
                Assert.Null(RclTestSupport.Env(Rmw));
            }
        }

        [Fact]
        public void TestDdsSelectsRmwCyclonedds()
        {
            using (new EnvSnapshot(Rmw))
            {
                RclTestSupport.SetEnv(Rmw, null);
                var c = new RclClient();
                c.ApplyRmwImplementationEnv(zenoh: false);
                Assert.Equal("rmw_cyclonedds_cpp", RclTestSupport.Env(Rmw));
                c.RestoreRmwImplementationEnv();
                // Restore must unset RMW_IMPLEMENTATION when nothing was set before apply.
                Assert.Null(RclTestSupport.Env(Rmw));
            }
        }

        /// <summary>
        /// Two overlapping contexts must, on the last teardown, restore RMW_IMPLEMENTATION to the
        /// value present BEFORE the first apply — never to an intermediate value.
        /// </summary>
        [Fact]
        public void TestOverlappingContextsRestoreToOriginalValue()
        {
            using (new EnvSnapshot(Rmw))
            {
                RclTestSupport.SetEnv(Rmw, "rmw_original");
                var a = new RclClient();
                var b = new RclClient();
                a.ApplyRmwImplementationEnv(zenoh: true);
                b.ApplyRmwImplementationEnv(zenoh: false);
                Assert.Equal("rmw_cyclonedds_cpp", RclTestSupport.Env(Rmw));
                a.RestoreRmwImplementationEnv(); // inner ref drops; slot must NOT be restored yet
                Assert.Equal("rmw_cyclonedds_cpp", RclTestSupport.Env(Rmw));
                b.RestoreRmwImplementationEnv(); // last ref drops; restore the original
                Assert.Equal("rmw_original", RclTestSupport.Env(Rmw));
            }
        }
    }
}
