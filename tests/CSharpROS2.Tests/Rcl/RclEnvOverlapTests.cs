// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclEnvOverlapTests.swift
// Overlapping-context env discipline for the process-global discovery slots: a non-LIFO teardown
// must neither restore a stale intermediate value nor leave the env pointing at a deleted temp
// config file. Hermetic: no rmw is started.

using System;
using System.IO;
using CSharpROS2.Native.Rcl;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclEnvOverlapTests : IDisposable
    {
        private readonly EnvSnapshot _outer =
            new EnvSnapshot("CYCLONEDDS_URI", "ZENOH_SESSION_CONFIG_URI", "ZENOH_ROUTER_CHECK_ATTEMPTS");

        public RclEnvOverlapTests()
        {
            RclTestSupport.SetEnv("CYCLONEDDS_URI", null);
            RclTestSupport.SetEnv("ZENOH_SESSION_CONFIG_URI", null);
            RclTestSupport.SetEnv("ZENOH_ROUTER_CHECK_ATTEMPTS", null);
        }

        public void Dispose() => _outer.Dispose();

        // Non-LIFO teardown: the FIRST applier restores first. The slot must keep serving the
        // surviving holder and only return to the pre-first value when the LAST holder drops.
        [RclFact]
        public void TestOverlappingDiscoveryEnvRestoresPreFirstValueOnLastTeardown()
        {
            var a = new RclClient();
            var b = new RclClient();
            Assert.True(a.ApplyDiscoveryEnv(0, new[] { "10.0.0.1" }, null));
            Assert.True(b.ApplyDiscoveryEnv(0, new[] { "10.0.0.2" }, null));

            a.RestoreDiscoveryEnv();
            var midValue = RclTestSupport.Env("CYCLONEDDS_URI");
            Assert.NotNull(midValue); // first-applier teardown must not clear the live slot
            Assert.Contains("10.0.0.2", midValue);

            b.RestoreDiscoveryEnv();
            Assert.Null(RclTestSupport.Env("CYCLONEDDS_URI")); // last teardown restores the pre-first value
        }

        [RclFact]
        public void TestDoubleRestoreDoesNotUnderflowTheDiscoveryHold()
        {
            var a = new RclClient();
            var b = new RclClient();
            Assert.True(a.ApplyDiscoveryEnv(0, new[] { "10.0.0.1" }, null));
            Assert.True(b.ApplyDiscoveryEnv(0, new[] { "10.0.0.2" }, null));
            a.RestoreDiscoveryEnv();
            a.RestoreDiscoveryEnv(); // second restore of the same instance: no-op
            Assert.NotNull(RclTestSupport.Env("CYCLONEDDS_URI"));
            b.RestoreDiscoveryEnv();
            Assert.Null(RclTestSupport.Env("CYCLONEDDS_URI"));
        }

        [Fact]
        public void TestOverlappingZenohEnvKeepsLiveConfigFileUntilLastTeardown()
        {
            var a = new RclClient();
            var b = new RclClient();
            Assert.True(a.ApplyZenohSessionEnv("tcp/10.0.0.1:7447"));
            Assert.True(b.ApplyZenohSessionEnv("tcp/10.0.0.2:7447"));
            var livePath = RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI");
            Assert.NotNull(livePath);

            a.RestoreZenohSessionEnv();
            Assert.Equal(livePath, RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI"));
            Assert.True(File.Exists(livePath), "the exported config file must stay readable while any holder lives");

            b.RestoreZenohSessionEnv();
            Assert.Null(RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI"));
            Assert.Null(RclTestSupport.Env("ZENOH_ROUTER_CHECK_ATTEMPTS"));
            Assert.False(File.Exists(livePath), "the last teardown must delete every held temp config file");
        }
    }
}
