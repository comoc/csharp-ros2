// Value equality for byte[] keys (Swift [UInt8] is a value type).

using System;
using System.Collections.Generic;
using System.Linq;

namespace CSharpROS2.Transport.Internal
{
    internal sealed class ByteArrayComparer : IEqualityComparer<byte[]>
    {
        public static readonly ByteArrayComparer Instance = new ByteArrayComparer();

        public bool Equals(byte[]? x, byte[]? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x == null || y == null) return false;
            return x.AsSpanEquals(y);
        }

        public int GetHashCode(byte[] obj)
        {
            unchecked
            {
                int h = 17;
                foreach (var b in obj) h = h * 31 + b;
                return h;
            }
        }
    }

    internal static class ByteArrayExtensions
    {
        public static bool AsSpanEquals(this byte[] a, byte[] b) =>
            new System.ReadOnlySpan<byte>(a).SequenceEqual(new System.ReadOnlySpan<byte>(b));
    }
}
