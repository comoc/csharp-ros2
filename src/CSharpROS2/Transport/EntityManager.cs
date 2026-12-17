// Port of swift-ros2 Sources/SwiftROS2Transport/EntityManager.swift

using System.Threading;

namespace CSharpROS2.Transport
{
    /// <summary>Generates unique entity IDs for ROS 2 nodes and entities (per context). Thread-safe.</summary>
    internal sealed class EntityManager
    {
        private int _nextId = -1;

        /// <summary>The next unique entity ID, starting at 0.</summary>
        public int GetNextEntityId() => Interlocked.Increment(ref _nextId);
    }
}
