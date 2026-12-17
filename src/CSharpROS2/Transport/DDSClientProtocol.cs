// Port of swift-ros2 Sources/SwiftROS2Transport/DDSClientProtocol.swift
// Protocol abstraction for the DDS (CycloneDDS) C-FFI bridge. Interfaces only: the DDS
// session and client implementations are ported separately.

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    // MARK: - Handle Protocols

    /// <summary>Handle to a DDS writer; <see cref="IDDSClient.DestroyWriter"/> closes it.</summary>
    internal interface IDDSWriterHandle
    {
        bool IsActive { get; }
    }

    /// <summary>Handle to a DDS reader; <see cref="IDDSClient.DestroyReader"/> closes it.</summary>
    internal interface IDDSReaderHandle
    {
        bool IsActive { get; }
    }

    // MARK: - DDS Configuration Types

    internal enum DDSBridgeDiscoveryMode
    {
        Multicast = 0,
        Unicast = 1,
        Hybrid = 2,
    }

    internal sealed class DDSBridgeDiscoveryConfig
    {
        public DDSBridgeDiscoveryMode Mode { get; }
        public IReadOnlyList<string> UnicastPeers { get; }
        public string? NetworkInterface { get; }

        public DDSBridgeDiscoveryConfig(DDSBridgeDiscoveryMode mode, IReadOnlyList<string>? unicastPeers = null,
            string? networkInterface = null)
        {
            Mode = mode;
            UnicastPeers = unicastPeers ?? Array.Empty<string>();
            NetworkInterface = networkInterface;
        }
    }

    /// <summary>DDS QoS configuration for the bridge.</summary>
    internal readonly struct DDSBridgeQoSConfig : IEquatable<DDSBridgeQoSConfig>
    {
        internal enum ReliabilityKind { BestEffort = 0, Reliable = 1 }

        internal enum DurabilityKind { Volatile = 0, TransientLocal = 1 }

        internal enum HistoryKindValue { KeepLast = 0, KeepAll = 1 }

        public ReliabilityKind Reliability { get; }
        public DurabilityKind Durability { get; }
        public HistoryKindValue HistoryKind { get; }
        public int HistoryDepth { get; }

        public DDSBridgeQoSConfig(
            ReliabilityKind reliability = ReliabilityKind.BestEffort,
            DurabilityKind durability = DurabilityKind.Volatile,
            HistoryKindValue historyKind = HistoryKindValue.KeepLast,
            int historyDepth = 10)
        {
            Reliability = reliability;
            Durability = durability;
            HistoryKind = historyKind;
            HistoryDepth = historyDepth;
        }

        public bool Equals(DDSBridgeQoSConfig o) => Reliability == o.Reliability && Durability == o.Durability
            && HistoryKind == o.HistoryKind && HistoryDepth == o.HistoryDepth;
        public override bool Equals(object? obj) => obj is DDSBridgeQoSConfig o && Equals(o);
        public override int GetHashCode() => ((int)Reliability * 3 + (int)Durability) * 3 + (int)HistoryKind + HistoryDepth * 17;
    }

    // MARK: - Discovery snapshot

    /// <summary>One writer of the domain as CycloneDDS discovery lists it (<c>DCPSPublication</c>).</summary>
    internal sealed class DDSDiscoveredPublication : IEquatable<DDSDiscoveredPublication>
    {
        internal enum ReliabilityKind { Reliable, BestEffort, Unknown }

        internal enum DurabilityKind { Volatile, TransientLocal, Transient, Persistent, Unknown }

        /// <summary>The writer's 16-byte GUID.</summary>
        public byte[] EndpointGUID { get; }

        /// <summary>The 16-byte GUID of the writer's participant.</summary>
        public byte[] ParticipantGUID { get; }

        /// <summary>The DDS topic name, e.g. <c>rt/chatter</c>.</summary>
        public string TopicName { get; }

        /// <summary>The DDS type name, e.g. <c>std_msgs::msg::dds_::String_</c>.</summary>
        public string TypeName { get; }

        public ReliabilityKind Reliability { get; }
        public DurabilityKind Durability { get; }

        public DDSDiscoveredPublication(byte[] endpointGUID, byte[] participantGUID, string topicName, string typeName,
            ReliabilityKind reliability, DurabilityKind durability)
        {
            EndpointGUID = endpointGUID;
            ParticipantGUID = participantGUID;
            TopicName = topicName;
            TypeName = typeName;
            Reliability = reliability;
            Durability = durability;
        }

        public bool Equals(DDSDiscoveredPublication? o) => o != null && EndpointGUID.AsSpanEquals(o.EndpointGUID)
            && ParticipantGUID.AsSpanEquals(o.ParticipantGUID) && TopicName == o.TopicName && TypeName == o.TypeName
            && Reliability == o.Reliability && Durability == o.Durability;

        public override bool Equals(object? obj) => Equals(obj as DDSDiscoveredPublication);
        public override int GetHashCode() => TopicName.GetHashCode() ^ TypeName.GetHashCode();
    }

    /// <summary>What a session's participant has discovered in its domain at one moment.</summary>
    internal sealed class DDSDiscoverySnapshot : IEquatable<DDSDiscoverySnapshot>
    {
        /// <summary>Every alive writer, in no particular order.</summary>
        public IReadOnlyList<DDSDiscoveredPublication> Publications { get; }

        /// <summary>The 16-byte GUIDs of every alive participant.</summary>
        public IReadOnlyList<byte[]> ParticipantGUIDs { get; }

        public DDSDiscoverySnapshot(IReadOnlyList<DDSDiscoveredPublication>? publications = null,
            IReadOnlyList<byte[]>? participantGUIDs = null)
        {
            Publications = publications ?? Array.Empty<DDSDiscoveredPublication>();
            ParticipantGUIDs = participantGUIDs ?? Array.Empty<byte[]>();
        }

        public bool Equals(DDSDiscoverySnapshot? o) => o != null && Publications.SequenceEqual(o.Publications)
            && ParticipantGUIDs.SequenceEqual(o.ParticipantGUIDs, ByteArrayComparer.Instance);

        public override bool Equals(object? obj) => Equals(obj as DDSDiscoverySnapshot);
        public override int GetHashCode() => Publications.Count;
    }

    // MARK: - DDS Error

    internal enum DDSErrorKind
    {
        SessionCreationFailed,
        SessionDestructionFailed,
        WriterCreationFailed,
        ReaderCreationFailed,
        WriteFailed,
        DiscoveryFailed,
        NotConnected,
        NotAvailable,
    }

    /// <summary>Errors from DDS operations (Swift <c>DDSError</c>).</summary>
    internal sealed class DDSException : Exception
    {
        public DDSErrorKind Kind { get; }
        public string? Detail { get; }

        public DDSException(DDSErrorKind kind, string? detail = null) : base(Describe(kind, detail))
        {
            Kind = kind;
            Detail = detail;
        }

        private static string Describe(DDSErrorKind kind, string? msg)
        {
            switch (kind)
            {
                case DDSErrorKind.SessionCreationFailed: return $"DDS session creation failed: {msg}";
                case DDSErrorKind.SessionDestructionFailed: return $"DDS session destruction failed: {msg}";
                case DDSErrorKind.WriterCreationFailed: return $"DDS writer creation failed: {msg}";
                case DDSErrorKind.ReaderCreationFailed: return $"DDS reader creation failed: {msg}";
                case DDSErrorKind.WriteFailed: return $"DDS write failed: {msg}";
                case DDSErrorKind.DiscoveryFailed: return $"DDS discovery read failed: {msg}";
                case DDSErrorKind.NotConnected: return "DDS session not connected";
                default: return "DDS transport not available";
            }
        }
    }

    // MARK: - DDS Client Protocol

    /// <summary>
    /// DDS session management over the CycloneDDS C bridge (Swift <c>DDSClientProtocol</c>).
    /// Swift's protocol-extension defaults (implementers that cannot tell should return them):
    /// <c>IsPublicationMatched</c> / <c>IsSubscriptionMatched</c> → true;
    /// <c>PublicationMatchedCount</c>, <c>ParticipantGUID</c>, <c>WriterGUID</c>, <c>ReaderGUID</c> → null;
    /// <c>DiscoverySnapshot</c> → an empty snapshot.
    /// </summary>
    internal interface IDDSClient
    {
        /// <summary>Whether DDS transport is available.</summary>
        bool IsAvailable { get; }

        void CreateSession(int domainId, DDSBridgeDiscoveryConfig discoveryConfig);

        void DestroySession();

        bool IsConnected();

        string? GetSessionId();

        IDDSWriterHandle CreateRawWriter(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData);

        void WriteRawCDR(IDDSWriterHandle writer, byte[] data, ulong timestamp);

        void DestroyWriter(IDDSWriterHandle writer);

        /// <summary>Number of subscriptions currently matched to <paramref name="writer"/>, or null when unknown.</summary>
        int? PublicationMatchedCount(IDDSWriterHandle writer);

        /// <summary>
        /// Create a raw CDR reader. The handler receives the payload (with its 4-byte XCDR header) and the
        /// source timestamp (ns since the Unix epoch, 0 if none) on a CycloneDDS-owned thread.
        /// </summary>
        IDDSReaderHandle CreateRawReader(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData,
            Action<byte[], ulong> handler);

        /// <summary>Destroy a reader. Blocks until any in-flight handler invocation completes.</summary>
        void DestroyReader(IDDSReaderHandle reader);

        bool IsPublicationMatched(IDDSWriterHandle writer);

        bool IsSubscriptionMatched(IDDSReaderHandle reader);

        /// <summary>The session participant's 16-byte DDS GUID, or null when unknown.</summary>
        byte[]? ParticipantGUID();

        byte[]? WriterGUID(IDDSWriterHandle writer);

        byte[]? ReaderGUID(IDDSReaderHandle reader);

        /// <summary>Every writer and participant discovered in the domain. Throws <c>NotConnected</c> without a session.</summary>
        DDSDiscoverySnapshot DiscoverySnapshot();
    }
}
