// Port of swift-ros2 Tests/SwiftROS2TransportTests/GIDManagerTests.swift

using System;
using System.Collections.Generic;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class GIDManagerTests
    {
        [Fact]
        public void GidIsExactlySixteenBytes()
        {
            var gid = new GIDManager().GetOrCreateGid();
            Assert.Equal(GIDManager.GidSize, gid.Length);
            Assert.Equal(16, gid.Length);
        }

        [Fact]
        public void GidIsStableAcrossCallsOnSameInstance()
        {
            var manager = new GIDManager();
            Assert.Equal(manager.GetOrCreateGid(), manager.GetOrCreateGid());
        }

        [Fact]
        public void DistinctInstancesProduceDistinctGids()
        {
            var seen = new HashSet<string>();
            for (int i = 0; i < 100; i++) seen.Add(Convert.ToBase64String(new GIDManager().GetOrCreateGid()));
            Assert.Equal(100, seen.Count);
        }
    }
}
