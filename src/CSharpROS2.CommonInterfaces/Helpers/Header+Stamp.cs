// Port of swift-ros2-common-interfaces Sources/StdMsgs/Header+Stamp.swift (Apache-2.0).

using BuiltinInterfaces.Msg;

namespace StdMsgs.Msg
{
    public sealed partial class Header
    {
        /// <summary>A header stamped <paramref name="sec"/> (bit pattern of <c>stamp.sec</c>) and <paramref name="nanosec"/>.</summary>
        public static Header Create(uint sec = 0, uint nanosec = 0, string frameId = "") =>
            new Header { Stamp = new Time { Sec = unchecked((int)sec), Nanosec = nanosec }, FrameId = frameId };

        /// <summary><c>stamp.sec</c> as its unsigned bit pattern.</summary>
        public uint Sec
        {
            get => unchecked((uint)Stamp.Sec);
            set => Stamp.Sec = unchecked((int)value);
        }

        /// <summary><c>stamp.nanosec</c>.</summary>
        public uint Nanosec
        {
            get => Stamp.Nanosec;
            set => Stamp.Nanosec = value;
        }

        /// <summary>A header stamped with the current wall-clock time.</summary>
        public static Header Now(string frameId) => new Header { Stamp = Time.Now(), FrameId = frameId };

        /// <summary>The stamp in nanoseconds since the epoch.</summary>
        public long TimestampNanoseconds => (long)Stamp.Sec * 1_000_000_000 + Stamp.Nanosec;
    }
}
