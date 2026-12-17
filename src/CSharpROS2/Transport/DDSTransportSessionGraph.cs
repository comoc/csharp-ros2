// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Graph.swift
// The topic graph of a wire DDS session: the writers CycloneDDS discovery lists, attributed to
// nodes through `ros_discovery_info`.
//
// DDS discovery knows participants and endpoints, not nodes. Each ROS participant publishes its
// nodes and their writer gids on `ros_discovery_info`; the session reads those records
// (`DDSDiscoveryInfoCache`) and attributes a writer by its GUID. Writers of the wire DDS sessions in
// this process are attributed from their `DDSParticipantGraph` directly (`DDSInProcessNodeRegistry`),
// so they are never reported as unknown while their own record is still in flight.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    // MARK: - Topic graph

    internal sealed partial class DDSTransportSession
    {
        /// <summary>
        /// Every publisher of the domain, read from the builtin <c>DCPSPublication</c> topic. Reads are
        /// serialized and run on the thread pool, never on the caller's thread or a CycloneDDS listener
        /// thread. Only <c>rt/</c> topics are listed. A writer whose node is not known is listed with the
        /// unknown node strings. Throws <c>NotConnected</c> when the session is closed, <c>SessionUnhealthy</c>
        /// when the discovery readers cannot be read.
        /// </summary>
        public async Task<IReadOnlyList<GraphPublisherEndpoint>> PublisherEndpointsAsync(
            CancellationToken cancellationToken = default)
        {
            await _graphQueue.WaitAsync(cancellationToken).ConfigureAwait(false);
            try
            {
                return await Task.Run(ReadPublisherEndpoints, CancellationToken.None).ConfigureAwait(false);
            }
            finally
            {
                _graphQueue.Release();
            }
        }

        /// <summary>One graph read.</summary>
        private IReadOnlyList<GraphPublisherEndpoint> ReadPublisherEndpoints()
        {
            if (!IsOpen) throw TransportException.NotConnected();

            // Records received after this point may come from participants the snapshot below cannot list
            // yet; they are not pruned by this read.
            var receivedBeforeSnapshot = DiscoveryInfo.ReceiveCount;
            DDSDiscoverySnapshot snapshot;
            try
            {
                snapshot = Client.DiscoverySnapshot();
            }
            catch (DDSException e) when (e.Kind == DDSErrorKind.NotConnected)
            {
                throw TransportException.NotConnected();
            }
            catch (Exception e)
            {
                throw TransportException.SessionUnhealthy($"cannot read DDS discovery: {e.Message}");
            }

            var present = new HashSet<byte[]>(
                snapshot.ParticipantGUIDs.Select(DDSGUID.Prefix)
                    .Concat(snapshot.Publications.Select(p => DDSGUID.Prefix(p.ParticipantGUID))),
                ByteArrayComparer.Instance);
            // Records of this process's writers win: they are current even while the writer's own record is
            // still on its way.
            var nodes = DiscoveryInfo.WriterNodes(present, receivedBeforeSnapshot);
            foreach (var kv in DDSInProcessNodeRegistry.Shared.WriterNodes()) nodes[kv.Key] = kv.Value;
            return GraphEndpoints(snapshot.Publications, nodes);
        }

        /// <summary>
        /// The <c>rt/</c> writers of <paramref name="publications"/> as graph endpoints, attributed through
        /// <paramref name="writerNodes"/> (keyed by the writer's 16-byte GUID).
        /// </summary>
        internal static List<GraphPublisherEndpoint> GraphEndpoints(IEnumerable<DDSDiscoveredPublication> publications,
            IReadOnlyDictionary<byte[], DDSNodeName> writerNodes)
        {
            var result = new List<GraphPublisherEndpoint>();
            foreach (var publication in publications)
            {
                if (!publication.TopicName.StartsWith("rt/", StringComparison.Ordinal) || publication.TopicName.Length <= 3)
                    continue;
                writerNodes.TryGetValue(DDSGUID.Prefix(publication.EndpointGUID), out var node);
                result.Add(new GraphPublisherEndpoint(
                    "/" + publication.TopicName.Substring(3),
                    TypeNameConverter.ToROSTypeName(publication.TypeName),
                    publication.Reliability == DDSDiscoveredPublication.ReliabilityKind.Reliable
                        ? TransportReliability.Reliable : TransportReliability.BestEffort,
                    publication.Durability.IsTransientLocalOrStronger()
                        ? TransportDurability.TransientLocal : TransportDurability.Volatile,
                    node?.Name ?? GraphPublisherEndpoint.UnknownNodeName,
                    node?.Namespace ?? GraphPublisherEndpoint.UnknownNodeNamespace));
            }
            return result;
        }
    }

    internal static class DDSDiscoveredPublicationDurabilityExtensions
    {
        /// <summary>
        /// Whether a transient-local reader matches a writer of this durability. TRANSIENT and PERSISTENT
        /// are stronger than TRANSIENT_LOCAL, so it does.
        /// </summary>
        public static bool IsTransientLocalOrStronger(this DDSDiscoveredPublication.DurabilityKind d) =>
            d == DDSDiscoveredPublication.DurabilityKind.TransientLocal
            || d == DDSDiscoveredPublication.DurabilityKind.Transient
            || d == DDSDiscoveredPublication.DurabilityKind.Persistent;
    }

    // MARK: - Node names

    /// <summary>The node a DDS writer belongs to.</summary>
    internal sealed class DDSNodeName : IEquatable<DDSNodeName>
    {
        /// <summary>The absolute namespace, <c>/</c> for the root.</summary>
        public string Namespace { get; }
        public string Name { get; }

        public DDSNodeName(string @namespace, string name)
        {
            Namespace = @namespace;
            Name = name;
        }

        public bool Equals(DDSNodeName? o) => o != null && Namespace == o.Namespace && Name == o.Name;
        public override bool Equals(object? obj) => Equals(obj as DDSNodeName);
        public override int GetHashCode() => (Namespace, Name).GetHashCode();
        public override string ToString() => $"{Namespace} {Name}";
    }

    internal static class DDSGUID
    {
        /// <summary>The 16-byte DDS GUID inside a gid: Humble's 24-byte gid is the GUID zero-padded.</summary>
        public static byte[] Prefix(byte[] gid) => gid.Length <= 16 ? gid.ToArray() : gid.Take(16).ToArray();
    }

    // MARK: - ros_discovery_info records

    /// <summary>
    /// The <c>ros_discovery_info</c> records of the domain's participants, read by a reader the session
    /// opens next to its own <c>ros_discovery_info</c> writer. The reader is RELIABLE, TRANSIENT_LOCAL,
    /// KEEP_ALL and goes through the session's own client, not the tracking wrapper. The handler runs on
    /// a CycloneDDS listener thread, the reader-creating thread, or a local writing thread, so it takes
    /// only this cache's own lock and never calls into the client.
    /// </summary>
    internal sealed class DDSDiscoveryInfoCache
    {
        private sealed class Record
        {
            public readonly List<ParticipantEntitiesInfo.NodeEntities> Nodes;

            /// <summary><see cref="ReceiveCount"/> once this record was stored.</summary>
            public readonly ulong Stamp;

            public Record(List<ParticipantEntitiesInfo.NodeEntities> nodes, ulong stamp)
            {
                Nodes = nodes;
                Stamp = stamp;
            }
        }

        private readonly IDDSClient _client;
        private readonly object _lock = new object();

        /// <summary>The latest record of each participant, keyed by its 16-byte GUID.</summary>
        private Dictionary<byte[], Record> _records = new Dictionary<byte[], Record>(ByteArrayComparer.Instance);

        private ulong _storedRecords;
        private IDDSReaderHandle? _reader;
        private int _preferredGidSize = 16;

        internal DDSDiscoveryInfoCache(IDDSClient client) => _client = client;

        /// <summary>
        /// Opens the <c>ros_discovery_info</c> reader. A reader that cannot be created leaves every remote
        /// writer unattributed rather than failing the open.
        /// </summary>
        public void Start(Ros2Distro distro)
        {
            lock (_lock) _preferredGidSize = ParticipantEntitiesInfo.GidSize(distro);
            var qos = new DDSBridgeQoSConfig(DDSBridgeQoSConfig.ReliabilityKind.Reliable,
                DDSBridgeQoSConfig.DurabilityKind.TransientLocal, DDSBridgeQoSConfig.HistoryKindValue.KeepAll, 0);
            // Not under the lock: historical records can be delivered while the reader is being created,
            // and the handler takes the lock.
            var target = new StrongReference<DDSDiscoveryInfoCache>(this);
            IDDSReaderHandle reader;
            try
            {
                reader = _client.CreateRawReader(ParticipantEntitiesInfo.TopicName, ParticipantEntitiesInfo.DdsTypeName,
                    qos, ParticipantEntitiesInfo.UserData(distro),
                    (data, _) =>
                    {
                        if (target.TryGetTarget(out var self)) self.Receive(data);
                    });
            }
            catch
            {
                return;
            }
            lock (_lock) _reader = reader;
        }

        /// <summary>Destroys the reader and forgets every record.</summary>
        public void Stop()
        {
            IDDSReaderHandle? reader;
            lock (_lock)
            {
                reader = _reader;
                _reader = null;
                _records.Clear();
            }
            // Outside the lock: destroying the reader waits for a handler in progress.
            if (reader != null) _client.DestroyReader(reader);
        }

        /// <summary>
        /// Stores a received record, replacing the participant's previous one. A sample that does not
        /// decode with either gid size is dropped.
        /// </summary>
        public void Receive(byte[] data)
        {
            lock (_lock)
            {
                var info = ParticipantEntitiesInfo.DecodeReceived(data, _preferredGidSize);
                if (info == null) return;
                _storedRecords += 1;
                _records[DDSGUID.Prefix(info.ParticipantGid)] = new Record(info.Nodes, _storedRecords);
            }
        }

        /// <summary>The number of records stored so far.</summary>
        public ulong ReceiveCount
        {
            get
            {
                lock (_lock) return _storedRecords;
            }
        }

        /// <summary>
        /// Drops the records of participants not in <paramref name="participants"/> (16-byte GUIDs), then
        /// returns the node of every writer the remaining records list. Only records stored while
        /// <see cref="ReceiveCount"/> was at most <paramref name="stamp"/> are dropped.
        /// </summary>
        public Dictionary<byte[], DDSNodeName> WriterNodes(ISet<byte[]> participants, ulong stamp)
        {
            lock (_lock)
            {
                var kept = new Dictionary<byte[], Record>(ByteArrayComparer.Instance);
                foreach (var kv in _records)
                {
                    if (participants.Contains(kv.Key) || kv.Value.Stamp > stamp) kept[kv.Key] = kv.Value;
                }
                _records = kept;
                var result = new Dictionary<byte[], DDSNodeName>(ByteArrayComparer.Instance);
                foreach (var record in _records.Values)
                {
                    foreach (var node in record.Nodes)
                    {
                        var name = new DDSNodeName(node.Namespace, node.Name);
                        foreach (var gid in node.WriterGids) result[DDSGUID.Prefix(gid)] = name;
                    }
                }
                return result;
            }
        }

        /// <summary>The participants a record is kept for (tests).</summary>
        public HashSet<byte[]> ParticipantsWithRecords
        {
            get
            {
                lock (_lock) return new HashSet<byte[]>(_records.Keys, ByteArrayComparer.Instance);
            }
        }
    }

    // MARK: - In-process registry

    /// <summary>
    /// The participant graphs of every open wire DDS session in the process. The CycloneDDS domain is
    /// process-global, so <c>DCPSPublication</c> lists the writers of every session in the process; this
    /// registry attributes them at once, while their <c>ros_discovery_info</c> record may still be in flight.
    /// </summary>
    internal sealed class DDSInProcessNodeRegistry
    {
        public static readonly DDSInProcessNodeRegistry Shared = new DDSInProcessNodeRegistry();

        private readonly object _lock = new object();
        private readonly List<WeakReference<DDSParticipantGraph>> _graphs = new List<WeakReference<DDSParticipantGraph>>();

        public void Register(DDSParticipantGraph graph)
        {
            lock (_lock)
            {
                if (IndexOf(graph) < 0) _graphs.Add(new WeakReference<DDSParticipantGraph>(graph));
            }
        }

        public void Unregister(DDSParticipantGraph graph)
        {
            lock (_lock)
            {
                var index = IndexOf(graph);
                if (index >= 0) _graphs.RemoveAt(index);
            }
        }

        /// <summary>The node of every writer of the registered sessions, keyed by 16-byte GUID.</summary>
        public Dictionary<byte[], DDSNodeName> WriterNodes()
        {
            var live = new List<DDSParticipantGraph>();
            lock (_lock)
            {
                _graphs.RemoveAll(w => !w.TryGetTarget(out _));
                foreach (var w in _graphs)
                {
                    if (w.TryGetTarget(out var g)) live.Add(g);
                }
            }
            // Each graph's lock is taken without holding the registry's.
            var result = new Dictionary<byte[], DDSNodeName>(ByteArrayComparer.Instance);
            foreach (var graph in live)
            {
                foreach (var kv in graph.WriterNodes())
                {
                    if (!result.ContainsKey(kv.Key)) result[kv.Key] = kv.Value;
                }
            }
            return result;
        }

        /// <summary>Whether <paramref name="graph"/> is registered (tests).</summary>
        public bool Contains(DDSParticipantGraph graph)
        {
            lock (_lock) return IndexOf(graph) >= 0;
        }

        private int IndexOf(DDSParticipantGraph graph) =>
            _graphs.FindIndex(w => w.TryGetTarget(out var g) && ReferenceEquals(g, graph));
    }
}
