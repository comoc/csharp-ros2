// Port of swift-ros2 Sources/SwiftROS2Transport/GIDManager.swift

using System.Security.Cryptography;

namespace CSharpROS2.Transport
{
    /// <summary>Manages a stable 16-byte publisher GID. Thread-safe.</summary>
    internal sealed class GIDManager
    {
        public const int GidSize = 16;

        private readonly object _lock = new object();
        private byte[]? _cachedGid;

        /// <summary>A fresh random 16-byte GID.</summary>
        public static byte[] RandomGid()
        {
            var gid = new byte[GidSize];
            using (var rng = RandomNumberGenerator.Create()) rng.GetBytes(gid);
            return gid;
        }

        /// <summary>Get or create a 16-byte publisher GID.</summary>
        public byte[] GetOrCreateGid()
        {
            lock (_lock)
            {
                return _cachedGid ??= RandomGid();
            }
        }
    }
}
