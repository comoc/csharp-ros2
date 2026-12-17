// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohQueryTimeoutTests.swift
// The millisecond timeout of a zenoh query, shared by service and action clients.

using System;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohQueryTimeoutTests
    {
        [Fact]
        public void DurationsBecomeMilliseconds()
        {
            Assert.Equal(5000u, TimeSpan.FromSeconds(5).ZenohQueryTimeoutMs());
            Assert.Equal(250u, TimeSpan.FromMilliseconds(250).ZenohQueryTimeoutMs());
            // Below a millisecond rounds down.
            Assert.Equal(1u, TimeSpan.FromTicks(1999 * 10).ZenohQueryTimeoutMs());
            Assert.Equal(0u, TimeSpan.Zero.ZenohQueryTimeoutMs());
        }

        [Fact]
        public void OutOfRangeDurationsAreClamped()
        {
            Assert.Equal(0u, TimeSpan.FromSeconds(-3).ZenohQueryTimeoutMs());
            Assert.Equal(uint.MaxValue, TimeSpan.FromSeconds(uint.MaxValue).ZenohQueryTimeoutMs());
            // Swift checks Duration.seconds(Int64.max); TimeSpan.MaxValue is the C# extreme.
            Assert.Equal(uint.MaxValue, TimeSpan.MaxValue.ZenohQueryTimeoutMs());
        }
    }
}
