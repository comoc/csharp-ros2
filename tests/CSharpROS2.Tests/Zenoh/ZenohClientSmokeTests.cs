// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohClientSmokeTests.swift, plus P/Invoke smoke
// tests that load csros2_zenoh without a router.

using System;
using CSharpROS2.Native.Zenoh;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohClientSmokeTests
    {
        // A freshly constructed client has no session until Open is called.
        [Fact]
        public void FreshClientIsNotHealthy() => Assert.False(new ZenohClient().IsSessionHealthy());

        /// <summary>Closing a client that was never opened throws SessionCloseFailed.</summary>
        [Fact]
        public void DoubleCloseOnFreshClientThrows()
        {
            var error = Assert.Throws<ZenohException>(() => new ZenohClient().Close());
            Assert.Equal(ZenohErrorKind.SessionCloseFailed, error.Kind);
        }

        // MARK: - P/Invoke smoke (C# only)

        /// <summary>The native library loads and answers a call that needs no session.</summary>
        [Fact]
        public void NativeLibraryLoadsAndReportsFragmentLimit() =>
            Assert.True(ZenohClient.MaxFragmentedMessageSize > 0);

        /// <summary>Opening against a locator nothing listens on fails cleanly, and the client stays usable.</summary>
        [Fact]
        public void OpenAgainstUnreachableLocatorThrowsCleanly()
        {
            var client = new ZenohClient();
            var error = Assert.Throws<ZenohException>(() => client.Open("tcp/127.0.0.1:9"));
            Assert.Equal(ZenohErrorKind.SessionCreationFailed, error.Kind);
            Assert.False(client.IsSessionHealthy());
            Assert.Equal(ZenohErrorKind.InternalError, Assert.Throws<ZenohException>(() => client.GetSessionId()).Kind);
            Assert.Equal(ZenohErrorKind.SessionCloseFailed, Assert.Throws<ZenohException>(() => client.Close()).Kind);
        }

        /// <summary>Operations without a session throw instead of reaching native code.</summary>
        [Fact]
        public void OperationsWithoutSessionThrow()
        {
            var client = new ZenohClient();
            Assert.Throws<ZenohException>(() => client.DeclarePublisher("a/b", new ZenohPublisherOptions(true)));
            Assert.Throws<ZenohException>(() => client.Subscribe("a/b", _ => { }));
            Assert.Throws<ZenohException>(() => client.DeclareLivelinessToken("@ros2_lv/0/x"));
            Assert.Throws<ZenohException>(() => client.DeclareQueryable("a/b", _ => { }));
            Assert.Throws<ZenohException>(() => client.Get("a/b", null, null, 100, _ => { }, () => { }));
            Assert.Throws<ZenohException>(() => client.GetHistory("a/b", "", 100, _ => { }, () => { }));
            Assert.Throws<ZenohException>(() => client.LivelinessGet("a/b", 100, _ => { }, () => { }));
        }
    }
}
