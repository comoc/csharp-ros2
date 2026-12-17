// Port of swift-ros2 Sources/SwiftROS2Wire/Internal/AttachmentBuilder.swift
// Builds the 33-byte rmw_zenoh attachment blob.

using System;
using System.Buffers.Binary;
using System.Linq;

namespace CSharpROS2.Wire
{
    /// <summary>
    /// Builds the 33-byte rmw_zenoh attachment payload.
    /// Layout: seq (Int64 LE), timestamp_ns (Int64 LE), 0x10, GID (16 bytes).
    /// </summary>
    internal static class AttachmentBuilder
    {
        internal static byte[] Build(long seq, long tsNsec, byte[] gid)
        {
            if (gid.Length != 16)
                throw new ArgumentException($"Publisher GID must be exactly 16 bytes, got {gid.Length}", nameof(gid));
            var data = new byte[33];
            BinaryPrimitives.WriteInt64LittleEndian(data.AsSpan(0), seq);
            BinaryPrimitives.WriteInt64LittleEndian(data.AsSpan(8), tsNsec);
            data[16] = 0x10;
            Buffer.BlockCopy(gid, 0, data, 17, 16);
            return data;
        }
    }

    /// <summary>The fields of an rmw_zenoh attachment.</summary>
    internal sealed class ZenohAttachmentFields : IEquatable<ZenohAttachmentFields>
    {
        public long Seq { get; }
        public long TsNsec { get; }
        public byte[] Gid { get; }

        private ZenohAttachmentFields(long seq, long tsNsec, byte[] gid)
        {
            Seq = seq;
            TsNsec = tsNsec;
            Gid = gid;
        }

        /// <summary>Parse the 33-byte layout; null for any other shape.</summary>
        public static ZenohAttachmentFields? Parse(ReadOnlySpan<byte> bytes)
        {
            if (bytes.Length != 33 || bytes[16] != 0x10) return null;
            return new ZenohAttachmentFields(
                BinaryPrimitives.ReadInt64LittleEndian(bytes.Slice(0)),
                BinaryPrimitives.ReadInt64LittleEndian(bytes.Slice(8)),
                bytes.Slice(17, 16).ToArray());
        }

        public bool Equals(ZenohAttachmentFields? other) =>
            other != null && Seq == other.Seq && TsNsec == other.TsNsec && Gid.SequenceEqual(other.Gid);

        public override bool Equals(object? obj) => Equals(obj as ZenohAttachmentFields);

        public override int GetHashCode() => Seq.GetHashCode() ^ TsNsec.GetHashCode();
    }
}
