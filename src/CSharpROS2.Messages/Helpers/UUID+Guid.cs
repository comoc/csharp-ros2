// Port of swift-ros2-rosidl Sources/UniqueIdentifierMsgs/UniqueIdentifierUUID+Foundation.swift (Apache-2.0).
// Foundation.UUID keeps its 16 bytes in RFC 4122 (big-endian) order; System.Guid stores its first three
// groups little-endian, so they are swapped to give the same bytes for the same textual UUID.

using System;

namespace UniqueIdentifierMsgs.Msg
{
    public sealed partial class UUID
    {
        /// <summary>A UUID holding the RFC 4122 bytes of <paramref name="guid"/> (the order of its textual form).</summary>
        public static UUID FromGuid(Guid guid)
        {
            byte[] bytes = guid.ToByteArray();
            SwapToRfc4122(bytes);
            return new UUID { Uuid = bytes };
        }

        /// <summary>The <see cref="Guid"/> whose textual form these RFC 4122 bytes spell.</summary>
        public Guid ToGuid()
        {
            if (Uuid.Length != 16) throw new InvalidOperationException($"uuid has {Uuid.Length} bytes, expected 16");
            byte[] bytes = (byte[])Uuid.Clone();
            SwapToRfc4122(bytes);
            return new Guid(bytes);
        }

        private static void SwapToRfc4122(byte[] b)
        {
            Array.Reverse(b, 0, 4);
            Array.Reverse(b, 4, 2);
            Array.Reverse(b, 6, 2);
        }
    }
}
