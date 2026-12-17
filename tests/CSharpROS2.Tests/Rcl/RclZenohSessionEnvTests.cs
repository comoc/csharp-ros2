// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclZenohSessionEnvTests.swift
// Router plumbing: the RCL-over-Zenoh path injects the router locator into rmw_zenoh_cpp via a
// generated session-config json5 pointed at by ZENOH_SESSION_CONFIG_URI. Pure: no rmw, no router.

using System.IO;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclZenohSessionEnvTests
    {
        [Fact]
        public void TestSessionConfigCarriesConnectEndpointInClientMode()
        {
            var cfg = new RclClient().MakeZenohSessionConfigJSON5("tcp/192.168.1.85:7447");
            Assert.Contains("\"tcp/192.168.1.85:7447\"", cfg);
            Assert.Contains("mode: \"client\"", cfg);
            Assert.Contains("connect", cfg);
            Assert.Contains("enabled: false", cfg); // multicast scouting must be disabled
            // rmw_zenoh_cpp's publishers need client timestamping in the (wholesale-replacing) config.
            Assert.Contains("timestamping", cfg);
            Assert.Contains("client: true", cfg);
        }

        [Fact]
        public void TestApplyZenohSessionEnvExportsAndRestores()
        {
            using (new EnvSnapshot("ZENOH_SESSION_CONFIG_URI", "ZENOH_ROUTER_CHECK_ATTEMPTS"))
            {
                RclTestSupport.SetEnv("ZENOH_SESSION_CONFIG_URI", null);
                RclTestSupport.SetEnv("ZENOH_ROUTER_CHECK_ATTEMPTS", null);

                var client = new RclClient();
                Assert.True(client.ApplyZenohSessionEnv("tcp/192.168.1.85:7447"));
                var uri = RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI");
                Assert.NotNull(uri);
                Assert.Contains("tcp/192.168.1.85:7447", File.ReadAllText(uri!));
                // Router check attempts pinned to 1 (non-blocking).
                Assert.Equal("1", RclTestSupport.Env("ZENOH_ROUTER_CHECK_ATTEMPTS"));

                client.RestoreZenohSessionEnv();
                Assert.Null(RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI"));
                Assert.Null(RclTestSupport.Env("ZENOH_ROUTER_CHECK_ATTEMPTS"));
                Assert.False(File.Exists(uri), "temp config not cleaned up");
            }
        }

        [Fact]
        public void TestRestoreZenohSessionEnvIsNoOpWhenNothingApplied()
        {
            var outer = RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI");
            new RclClient().RestoreZenohSessionEnv();
            Assert.Equal(outer, RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI"));
        }

        [Fact]
        public async System.Threading.Tasks.Task TestOpenForwardsZenohLocatorToCreateContext()
        {
            // Swift's LocatorRecordingClient is covered by MockRclClient's locator recorder.
            var client = new CSharpROS2.Tests.Mocks.MockRclClient();
            var session = new RclTransportSession(client);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/10.0.0.2:7447"));
            Assert.True(client.ZenohLocatorRecorded);
            Assert.Equal("tcp/10.0.0.2:7447", client.RecordedZenohLocator);
        }

        [Fact]
        public void TestEmbeddableZenohLocatorRule()
        {
            // Legitimate endpoints (incl. IPv6 + a #-metadata tail) embed cleanly.
            Assert.True(RclClient.IsEmbeddableZenohLocator("tcp/192.168.1.85:7447"));
            Assert.True(RclClient.IsEmbeddableZenohLocator("tcp/[::1]:7447#iface=en0"));
            // json5-string-breaking characters must be rejected, not escaped.
            Assert.False(RclClient.IsEmbeddableZenohLocator("tcp/h:7447\"]}"));
            Assert.False(RclClient.IsEmbeddableZenohLocator("tcp/h:7447\\"));
            Assert.False(RclClient.IsEmbeddableZenohLocator("tcp/h:7447\n"));
        }

        /// <summary>
        /// A locator that would corrupt the json5 fails loudly at CreateContext — before any rcl call —
        /// rather than silently falling back to default settings. Needs no live rmw.
        /// </summary>
        [Fact]
        public void TestCreateContextRejectsUninjectableLocatorWithoutSettingEnv()
        {
            using (new EnvSnapshot("RMW_IMPLEMENTATION"))
            {
                var before = RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI");
                var e = Assert.Throws<TransportException>(() => new RclClient().CreateContext(
                    0, TransportType.Zenoh, new string[0], null, "tcp/host:7447\"]}injected"));
                Assert.Equal(TransportErrorKind.InvalidConfiguration, e.Kind);
                Assert.Equal(before, RclTestSupport.Env("ZENOH_SESSION_CONFIG_URI"));
            }
        }
    }
}
