// Port of swift-ros2-rosidl Sources/BuiltinInterfaces/Time+Now.swift (Apache-2.0).

using System;

namespace BuiltinInterfaces.Msg
{
    public sealed partial class Time
    {
        /// <summary>The current wall-clock time since the Unix epoch, clamped to the ranges of <c>sec</c> and <c>nanosec</c>.</summary>
        public static Time Now()
        {
            double ti = (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
            int s = ClampToInt32((long)ti);
            uint ns = ClampToUInt32((long)((ti - s) * 1_000_000_000));
            return new Time { Sec = s, Nanosec = ns };
        }

        private static int ClampToInt32(long value) =>
            value > int.MaxValue ? int.MaxValue : value < int.MinValue ? int.MinValue : (int)value;

        private static uint ClampToUInt32(long value) =>
            value > uint.MaxValue ? uint.MaxValue : value < 0 ? 0u : (uint)value;
    }
}
