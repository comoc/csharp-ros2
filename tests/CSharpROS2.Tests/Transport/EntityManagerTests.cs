// Port of swift-ros2 Tests/SwiftROS2TransportTests/EntityManagerTests.swift

using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class EntityManagerTests
    {
        [Fact]
        public void IDsStartAtZeroAndIncrement()
        {
            var manager = new EntityManager();
            Assert.Equal(0, manager.GetNextEntityId());
            Assert.Equal(1, manager.GetNextEntityId());
            Assert.Equal(2, manager.GetNextEntityId());
        }

        [Fact]
        public void InstancesAreIndependent()
        {
            var a = new EntityManager();
            var b = new EntityManager();
            a.GetNextEntityId();
            a.GetNextEntityId();
            a.GetNextEntityId();
            Assert.Equal(0, b.GetNextEntityId());
        }

        [Fact]
        public void ConcurrentAllocationProducesDistinctIDs()
        {
            var manager = new EntityManager();
            const int iterations = 1000;
            var ids = new List<int>();
            var gate = new object();
            Parallel.For(0, iterations, _ =>
            {
                var id = manager.GetNextEntityId();
                lock (gate) ids.Add(id);
            });
            Assert.Equal(iterations, ids.Count);
            Assert.Equal(iterations, ids.Distinct().Count());
        }
    }
}
