// Value equality helpers for generated message types. Swift messages are value types compared
// with ==; the generated C# classes compare their fields with these helpers.

using System;
using System.Collections.Generic;

namespace CSharpROS2.Messages
{
    /// <summary>Element-wise equality and hashing of array fields, used by generated <c>Equals</c>/<c>GetHashCode</c>.</summary>
    public static class Ros2Equality
    {
        /// <summary>Whether both arrays have the same length and equal elements (<c>==</c> for floats, as Swift compares them).</summary>
        public static bool ArrayEquals(float[]? a, float[]? b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null || a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; i++)
                if (a[i] != b[i]) return false;
            return true;
        }

        /// <summary>Whether both arrays have the same length and equal elements (<c>==</c> for doubles, as Swift compares them).</summary>
        public static bool ArrayEquals(double[]? a, double[]? b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null || a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; i++)
                if (a[i] != b[i]) return false;
            return true;
        }

        /// <summary>Whether both arrays have the same length and equal elements.</summary>
        public static bool ArrayEquals<T>(T[]? a, T[]? b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null || a.Length != b.Length) return false;
            var comparer = EqualityComparer<T>.Default;
            for (int i = 0; i < a.Length; i++)
                if (!comparer.Equals(a[i], b[i])) return false;
            return true;
        }

        /// <summary>A hash of the elements of <paramref name="array"/>.</summary>
        public static int ArrayHashCode<T>(T[]? array)
        {
            if (array == null) return 0;
            var hash = new HashCode();
            hash.Add(array.Length);
            foreach (var item in array) hash.Add(item);
            return hash.ToHashCode();
        }
    }
}
