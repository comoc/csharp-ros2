// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/SampleIdentityPrefix.swift
// Encode / decode the DDS service sample-identity prefix:
// `[CDR header (4) | RMWRequestId (16) | user struct body]`.

using System;
using System.Buffers.Binary;

namespace CSharpROS2.Transport.Internal
{
    internal static class SampleIdentityPrefix
    {
        internal static readonly byte[] CdrHeader = { 0x00, 0x01, 0x00, 0x00 };
        internal const int PrefixedHeaderCount = 4 + RMWRequestId.CdrByteCount; // 20

        internal enum DecodeErrorKind { PayloadTooShort, MissingEncapsulationHeader }

        internal sealed class DecodeException : Exception
        {
            public DecodeErrorKind Kind { get; }
            public int Count { get; }

            public DecodeException(DecodeErrorKind kind, int count = 0) : base($"{kind}({count})")
            {
                Kind = kind;
                Count = count;
            }
        }

        /// <summary><paramref name="userCDR"/> includes its 4-byte encapsulation header, which is replaced.</summary>
        internal static byte[] Encode(RMWRequestId requestId, byte[] userCDR)
        {
            if (userCDR.Length < 4)
                throw new ArgumentException("userCDR must include 4-byte CDR encapsulation header", nameof(userCDR));
            var output = new byte[PrefixedHeaderCount + userCDR.Length - 4];
            Buffer.BlockCopy(CdrHeader, 0, output, 0, 4);
            Buffer.BlockCopy(requestId.WriterGuid, 0, output, 4, RMWRequestId.GuidByteCount);
            BinaryPrimitives.WriteInt64LittleEndian(output.AsSpan(12), requestId.SequenceNumber);
            Buffer.BlockCopy(userCDR, 4, output, PrefixedHeaderCount, userCDR.Length - 4);
            return output;
        }

        internal static (RMWRequestId RequestId, byte[] UserCDR) Decode(byte[] wirePayload)
        {
            if (wirePayload.Length < PrefixedHeaderCount)
                throw new DecodeException(DecodeErrorKind.PayloadTooShort, wirePayload.Length);
            if (!wirePayload.AsSpan(0, 4).SequenceEqual(CdrHeader))
                throw new DecodeException(DecodeErrorKind.MissingEncapsulationHeader);
            var guid = wirePayload.AsSpan(4, RMWRequestId.GuidByteCount).ToArray();
            var seq = BinaryPrimitives.ReadInt64LittleEndian(wirePayload.AsSpan(12));
            var user = new byte[4 + wirePayload.Length - PrefixedHeaderCount];
            Buffer.BlockCopy(CdrHeader, 0, user, 0, 4);
            Buffer.BlockCopy(wirePayload, PrefixedHeaderCount, user, 4, wirePayload.Length - PrefixedHeaderCount);
            return (new RMWRequestId(guid, seq), user);
        }
    }
}
