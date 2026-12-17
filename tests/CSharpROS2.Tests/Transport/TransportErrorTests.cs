// Port of swift-ros2 Tests/SwiftROS2TransportTests/TransportErrorTests.swift

using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class TransportErrorTests
    {
        [Fact]
        public void RecoverableErrorsAreTheOnesThatMaySucceedOnRetry()
        {
            Assert.True(TransportException.ConnectionFailed("x").IsRecoverable);
            Assert.True(TransportException.PublishFailed("x").IsRecoverable);
            Assert.True(TransportException.SessionUnhealthy("x").IsRecoverable);
            // Discovery of an action server may succeed later.
            Assert.True(TransportException.ActionServerUnavailable().IsRecoverable);
            // Retrying cannot fix a bad configuration or an unsupported feature.
            Assert.False(TransportException.InvalidConfiguration("x").IsRecoverable);
            Assert.False(TransportException.UnsupportedFeature("x").IsRecoverable);
        }
    }
}
