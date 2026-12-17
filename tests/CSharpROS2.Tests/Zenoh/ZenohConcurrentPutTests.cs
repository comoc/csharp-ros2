// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohConcurrentPutTests.swift
// Concurrent puts on one session through a real router. Requires ZENOH_ROUTER. A publisher declared
// with blockOnCongestion waits for an overlapping send instead of failing with -100.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Native.Zenoh;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohConcurrentPutTests
    {
        [ZenohRouterFact]
        public void BlockingPublishersNeverFailUnderConcurrentPuts()
        {
            using var z = new ZenohClient();
            z.Open(ZenohTestSupport.Router!);
            const int threads = 8;
            const int putsPerThread = 200;
            var publishers = Enumerable.Range(0, threads)
                .Select(t => z.DeclarePublisher($"swift_ros2_test/concurrent_put/{t}", new ZenohPublisherOptions(true)))
                .ToList();
            var payload = Enumerable.Repeat((byte)0xAB, 64).ToArray();
            var attachment = Enumerable.Repeat((byte)0x01, 33).ToArray();
            var failures = new List<string>();
            Parallel.For(0, threads, t =>
            {
                for (int i = 0; i < putsPerThread; i++)
                {
                    try
                    {
                        publishers[t].Put(payload, attachment);
                    }
                    catch (Exception e)
                    {
                        lock (failures) failures.Add($"thread {t} put {i}: {e.Message}");
                    }
                }
            });
            foreach (var p in publishers) p.Close();
            Assert.True(failures.Count == 0, $"{failures.Count} puts failed, first: {failures.FirstOrDefault()}");
        }
    }
}
