// Port of swift-ros2 Sources/SwiftROS2Transport/RMWRequestId.swift
// DDS service request-id primitive (rmw_cyclonedds_cpp interop)

using System;
using System.Linq;
using CSharpROS2.Cdr;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// 16-byte request header carried by every DDS service request and reply payload
    /// (<c>rmw_cyclonedds_cpp</c>'s <c>cdds_request_header_t { uint64_t guid; int64_t seq; }</c>).
    /// </summary>
    internal sealed class RMWRequestId : IEquatable<RMWRequestId>
    {
        public const int GuidByteCount = 8;
        public const int CdrByteCount = 16;

        public byte[] WriterGuid { get; }
        public long SequenceNumber { get; }

        public RMWRequestId(byte[] writerGuid, long sequenceNumber)
        {
            if (writerGuid.Length != GuidByteCount)
                throw new ArgumentException("writerGuid must be exactly 8 bytes", nameof(writerGuid));
            WriterGuid = writerGuid;
            SequenceNumber = sequenceNumber;
        }

        /// <summary>Encode the 16-byte header right after the encapsulation header.</summary>
        public void Encode(CdrEncoder encoder)
        {
            foreach (var b in WriterGuid) encoder.WriteUInt8(b);
            encoder.WriteInt64(SequenceNumber);
        }

        /// <summary>Decode the 16-byte header from a decoder positioned after the encapsulation header.</summary>
        public static RMWRequestId Decode(CdrDecoder decoder)
        {
            var guid = new byte[GuidByteCount];
            for (int i = 0; i < GuidByteCount; i++) guid[i] = decoder.ReadUInt8();
            return new RMWRequestId(guid, decoder.ReadInt64());
        }

        public bool Equals(RMWRequestId? other) =>
            other != null && SequenceNumber == other.SequenceNumber && WriterGuid.SequenceEqual(other.WriterGuid);

        public override bool Equals(object? obj) => Equals(obj as RMWRequestId);

        public override int GetHashCode() => SequenceNumber.GetHashCode();
    }
}
