// Port of swift-ros2 Sources/SwiftROS2Transport/ParticipantEntitiesInfo.swift
// The `ros_discovery_info` record rmw_cyclonedds_cpp hosts read node names from.

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// <c>rmw_dds_common/msg/ParticipantEntitiesInfo</c>: the participant gid and, per node, its
    /// namespace, name and reader / writer gids. A <c>Gid</c> is <c>char[24]</c> on Humble and
    /// <c>char[16]</c> from Iron on.
    /// </summary>
    internal sealed class ParticipantEntitiesInfo : IEquatable<ParticipantEntitiesInfo>
    {
        /// <summary>One node of the participant and the gids of its endpoints.</summary>
        internal sealed class NodeEntities : IEquatable<NodeEntities>
        {
            public string Namespace { get; set; }
            public string Name { get; set; }
            public List<byte[]> ReaderGids { get; set; }
            public List<byte[]> WriterGids { get; set; }

            public NodeEntities(string @namespace, string name, IEnumerable<byte[]>? readerGids = null,
                IEnumerable<byte[]>? writerGids = null)
            {
                Namespace = @namespace;
                Name = name;
                ReaderGids = readerGids?.ToList() ?? new List<byte[]>();
                WriterGids = writerGids?.ToList() ?? new List<byte[]>();
            }

            public bool Equals(NodeEntities? o) => o != null && Namespace == o.Namespace && Name == o.Name
                && ReaderGids.SequenceEqual(o.ReaderGids, ByteArrayComparer.Instance)
                && WriterGids.SequenceEqual(o.WriterGids, ByteArrayComparer.Instance);

            public override bool Equals(object? obj) => Equals(obj as NodeEntities);
            public override int GetHashCode() => Namespace.GetHashCode() ^ Name.GetHashCode();
        }

        /// <summary>The DDS topic the record is published on. It has no <c>rt/</c> prefix.</summary>
        public const string TopicName = "ros_discovery_info";

        /// <summary>The DDS type name of the record.</summary>
        public const string DdsTypeName = "rmw_dds_common::msg::dds_::ParticipantEntitiesInfo_";

        /// <summary>RIHS01 hash of <c>rmw_dds_common/msg/ParticipantEntitiesInfo</c> (Jazzy, Kilted, Lyrical).</summary>
        public const string TypeHash = "RIHS01_91a0593bacdcc50ea9bdcf849a938b128412cc1ea821245c663bcd26f83c295e";

        /// <summary>Byte length of a <c>rmw_dds_common/msg/Gid</c> on <paramref name="distro"/>.</summary>
        public static int GidSize(Ros2Distro distro) => distro.IsLegacySchema() ? 24 : 16;

        /// <summary>The writer USER_DATA rmw_cyclonedds_cpp sets on its <c>ros_discovery_info</c> writer.</summary>
        public static string? UserData(Ros2Distro distro) =>
            new DDSWireCodec().UserDataString(distro.SupportsTypeHash() ? TypeHash : null);

        public byte[] ParticipantGid { get; set; }
        public List<NodeEntities> Nodes { get; set; }

        public ParticipantEntitiesInfo(byte[] participantGid, IEnumerable<NodeEntities>? nodes = null)
        {
            ParticipantGid = participantGid;
            Nodes = nodes?.ToList() ?? new List<NodeEntities>();
        }

        /// <summary>The XCDR v1 sample, header included, with every gid zero-padded (or cut) to <paramref name="gidSize"/>.</summary>
        public byte[] Encode(int gidSize)
        {
            var encoder = new CdrEncoder(64 + Nodes.Count * 128);
            encoder.WriteEncapsulationHeader();
            void WriteGid(byte[] gid)
            {
                int n = Math.Min(gid.Length, gidSize);
                encoder.WriteRawBytes(new ReadOnlySpan<byte>(gid, 0, n));
                encoder.WritePadding(gidSize - n);
            }
            WriteGid(ParticipantGid);
            encoder.WriteUInt32((uint)Nodes.Count);
            foreach (var node in Nodes)
            {
                encoder.WriteString(node.Namespace);
                encoder.WriteString(node.Name);
                encoder.WriteUInt32((uint)node.ReaderGids.Count);
                foreach (var g in node.ReaderGids) WriteGid(g);
                encoder.WriteUInt32((uint)node.WriterGids.Count);
                foreach (var g in node.WriterGids) WriteGid(g);
            }
            return encoder.ToArray();
        }

        /// <summary>Decodes a sample with <paramref name="gidSize"/>-byte gids.</summary>
        public static ParticipantEntitiesInfo Decode(byte[] data, int gidSize) =>
            Decode(new CdrDecoder(data), gidSize);

        /// <summary>
        /// Decodes a record received on <c>ros_discovery_info</c>: <paramref name="preferredGidSize"/> first,
        /// then the other size (16 or 24). A size is accepted only when the record ends exactly where the
        /// sample does, after dropping the padding its encapsulation options announce; null when neither fits.
        /// </summary>
        public static ParticipantEntitiesInfo? DecodeReceived(byte[] data, int preferredGidSize)
        {
            if (data.Length < 4) return null;
            int padding = data[3] & 0x3;
            if (data.Length < 4 + padding) return null;
            var sample = new byte[data.Length - padding];
            Buffer.BlockCopy(data, 0, sample, 0, sample.Length);
            sample[2] = 0;
            sample[3] = 0;
            foreach (var gidSize in new[] { preferredGidSize, preferredGidSize == 24 ? 16 : 24 })
            {
                try
                {
                    var decoder = new CdrDecoder(sample);
                    var info = Decode(decoder, gidSize);
                    if (decoder.RemainingBytes != 0) continue;
                    return info;
                }
                catch (CdrDecodingException)
                {
                }
            }
            return null;
        }

        private static ParticipantEntitiesInfo Decode(CdrDecoder decoder, int gidSize)
        {
            List<byte[]> ReadGids(int count)
            {
                var list = new List<byte[]>(Math.Min(count, 1024));
                for (int i = 0; i < count; i++)
                {
                    var gid = new byte[gidSize];
                    for (int j = 0; j < gidSize; j++) gid[j] = decoder.ReadUInt8();
                    list.Add(gid);
                }
                return list;
            }
            var participant = ReadGids(1)[0];
            int nodeCount = decoder.ReadSequenceCount();
            var nodes = new List<NodeEntities>();
            for (int i = 0; i < nodeCount; i++)
            {
                var ns = decoder.ReadString();
                var name = decoder.ReadString();
                var readers = ReadGids(decoder.ReadSequenceCount());
                var writers = ReadGids(decoder.ReadSequenceCount());
                nodes.Add(new NodeEntities(ns, name, readers, writers));
            }
            return new ParticipantEntitiesInfo(participant, nodes);
        }

        public bool Equals(ParticipantEntitiesInfo? o) => o != null && ParticipantGid.AsSpanEquals(o.ParticipantGid)
            && Nodes.SequenceEqual(o.Nodes);

        public override bool Equals(object? obj) => Equals(obj as ParticipantEntitiesInfo);
        public override int GetHashCode() => ByteArrayComparer.Instance.GetHashCode(ParticipantGid);
    }
}
