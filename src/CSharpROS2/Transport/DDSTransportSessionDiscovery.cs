// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Discovery.swift
// Announces the session's nodes on `ros_discovery_info`.
//
// rmw_cyclonedds_cpp hosts learn which node a reader or writer belongs to only from the
// `ros_discovery_info` record of its participant (see `ParticipantEntitiesInfo`). The wire DDS
// session keeps that record the way rmw_cyclonedds_cpp does: it publishes it when the session
// opens, and again whenever a node is registered or unregistered or one of a node's readers or
// writers is created or destroyed. The writer is RELIABLE, TRANSIENT_LOCAL, KEEP_LAST(1), so a
// host that starts later still receives the latest record.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    // MARK: - Node-scoped creation

    internal sealed partial class DDSTransportSession
    {
        // Each node-scoped create runs the plain create inside an endpoint scope: the readers and
        // writers it creates are recorded under the owning node.

        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace, () => CreatePublisher(topic, typeName, typeHash, qos));

        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            string? nodeName, string? nodeNamespace, Action<byte[], ulong> handler) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace,
                () => CreateSubscriber(topic, typeName, typeHash, qos, handler));

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace,
                () => CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, handler));

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace,
                () => CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, qos));

        /// <summary>Swift's protocol default: the service type hash is not used by the DDS wire.</summary>
        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName,
            string? nodeNamespace, Func<byte[], Task<byte[]>> handler) =>
            CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, nodeName, nodeNamespace,
                handler);

        /// <summary>Swift's protocol default: the service type hash is not used by the DDS wire.</summary>
        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName,
            string? nodeNamespace) =>
            CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, qos, nodeName, nodeNamespace);

        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace,
            TransportActionServerHandlers handlers) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace,
                () => CreateActionServer(name, actionTypeName, roleTypeHashes, qos, handlers));

        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace) =>
            Graph.RecordingEndpoints(nodeName, nodeNamespace,
                () => CreateActionClient(name, actionTypeName, roleTypeHashes, qos));

        // MARK: Nodes

        public void RegisterNode(string name, string @namespace) => Graph.AddNode(name, @namespace);

        public void UnregisterNode(string name, string @namespace) => Graph.RemoveNode(name, @namespace);
    }

    // MARK: - Participant graph

    /// <summary>
    /// The nodes of one DDS participant and the gids of each node's readers and writers, published as a
    /// <see cref="ParticipantEntitiesInfo"/> on <c>ros_discovery_info</c> every time they change.
    /// Endpoints reach the graph through <see cref="DDSGraphTrackingClient"/>: a reader or writer created
    /// inside <see cref="RecordingEndpoints{T}"/> joins that node once the create call returns, and any
    /// destroyed one leaves its node. Thread-safe.
    /// </summary>
    internal sealed class DDSParticipantGraph
    {
        /// <summary>The readers and writers created during one node-scoped create call.</summary>
        internal sealed class EndpointScope
        {
            private readonly object _lock = new object();
            private readonly List<IDDSWriterHandle> _writers = new List<IDDSWriterHandle>();
            private readonly List<IDDSReaderHandle> _readers = new List<IDDSReaderHandle>();

            public void Add(IDDSWriterHandle writer)
            {
                lock (_lock) _writers.Add(writer);
            }

            public void Add(IDDSReaderHandle reader)
            {
                lock (_lock) _readers.Add(reader);
            }

            public (List<IDDSWriterHandle> Writers, List<IDDSReaderHandle> Readers) Take()
            {
                lock (_lock)
                {
                    var result = (_writers.ToList(), _readers.ToList());
                    _writers.Clear();
                    _readers.Clear();
                    return result;
                }
            }
        }

        private static readonly AsyncLocal<EndpointScope?> CurrentScopeLocal = new AsyncLocal<EndpointScope?>();

        /// <summary>The scope of the node-scoped create call running on this flow (Swift <c>@TaskLocal</c>).</summary>
        internal static EndpointScope? CurrentScope => CurrentScopeLocal.Value;

        private readonly struct Endpoint
        {
            public readonly object Handle;
            public readonly byte[] Gid;

            public Endpoint(object handle, byte[] gid)
            {
                Handle = handle;
                Gid = gid;
            }
        }

        private sealed class Node
        {
            public readonly string Namespace;
            public readonly string Name;
            public readonly List<Endpoint> Readers = new List<Endpoint>();
            public readonly List<Endpoint> Writers = new List<Endpoint>();

            public Node(string @namespace, string name)
            {
                Namespace = @namespace;
                Name = name;
            }
        }

        private sealed class Announcer
        {
            public readonly IDDSWriterHandle Writer;
            public readonly byte[] ParticipantGid;
            public readonly int GidSize;

            public Announcer(IDDSWriterHandle writer, byte[] participantGid, int gidSize)
            {
                Writer = writer;
                ParticipantGid = participantGid;
                GidSize = gidSize;
            }
        }

        /// <summary>
        /// The session's own client, not the tracking wrapper: the <c>ros_discovery_info</c> writer is not
        /// an endpoint of any node.
        /// </summary>
        private readonly IDDSClient _client;

        /// <summary>Guards the state below. Held across each publish so the record written last matches the latest state.</summary>
        private readonly object _lock = new object();

        private readonly List<Node> _nodes = new List<Node>();
        private Announcer? _announcer;

        internal DDSParticipantGraph(IDDSClient client) => _client = client;

        /// <summary>
        /// Creates the <c>ros_discovery_info</c> writer of the session's participant and publishes the
        /// current record. Does nothing when the client cannot report the participant GUID; a writer that
        /// cannot be created leaves the session without announcements rather than failing the open.
        /// </summary>
        public void Start(Ros2Distro distro)
        {
            var participantGid = _client.ParticipantGUID();
            if (participantGid == null) return;
            var qos = new DDSBridgeQoSConfig(DDSBridgeQoSConfig.ReliabilityKind.Reliable,
                DDSBridgeQoSConfig.DurabilityKind.TransientLocal, DDSBridgeQoSConfig.HistoryKindValue.KeepLast, 1);
            IDDSWriterHandle writer;
            try
            {
                writer = _client.CreateRawWriter(ParticipantEntitiesInfo.TopicName, ParticipantEntitiesInfo.DdsTypeName,
                    qos, ParticipantEntitiesInfo.UserData(distro));
            }
            catch
            {
                return;
            }

            lock (_lock)
            {
                _announcer = new Announcer(writer, participantGid, ParticipantEntitiesInfo.GidSize(distro));
                PublishLocked();
            }
        }

        /// <summary>Destroys the <c>ros_discovery_info</c> writer and forgets every node.</summary>
        public void Stop()
        {
            IDDSWriterHandle? writer;
            lock (_lock)
            {
                writer = _announcer?.Writer;
                _announcer = null;
                _nodes.Clear();
            }
            if (writer != null) _client.DestroyWriter(writer);
        }

        public void AddNode(string name, string @namespace)
        {
            lock (_lock)
            {
                _nodes.Add(new Node(NormalizedNamespace(@namespace), name));
                PublishLocked();
            }
        }

        /// <summary>Removes the first node with this name and namespace, with its endpoints.</summary>
        public void RemoveNode(string name, string @namespace)
        {
            lock (_lock)
            {
                var index = NodeIndex(name, @namespace);
                if (index < 0) return;
                _nodes.RemoveAt(index);
                PublishLocked();
            }
        }

        /// <summary>
        /// Runs <paramref name="body"/>, then records every reader and writer it created under the named
        /// node and publishes the record once. Endpoints of a failed <paramref name="body"/> were rolled back
        /// by it and are not recorded. With no <paramref name="name"/>, or a node that is not registered,
        /// <paramref name="body"/> just runs.
        /// </summary>
        public T RecordingEndpoints<T>(string? name, string? @namespace, Func<T> body)
        {
            if (name == null) return body();
            var scope = new EndpointScope();
            var previous = CurrentScopeLocal.Value;
            CurrentScopeLocal.Value = scope;
            T result;
            try
            {
                result = body();
            }
            finally
            {
                CurrentScopeLocal.Value = previous;
            }
            var created = scope.Take();
            var writers = new List<Endpoint>();
            foreach (var w in created.Writers)
            {
                var gid = _client.WriterGUID(w);
                if (gid != null) writers.Add(new Endpoint(w, gid));
            }
            var readers = new List<Endpoint>();
            foreach (var r in created.Readers)
            {
                var gid = _client.ReaderGUID(r);
                if (gid != null) readers.Add(new Endpoint(r, gid));
            }

            lock (_lock)
            {
                var index = NodeIndex(name, @namespace ?? "/");
                if (index < 0) return result;
                _nodes[index].Writers.AddRange(writers);
                _nodes[index].Readers.AddRange(readers);
                if (writers.Count > 0 || readers.Count > 0) PublishLocked();
                return result;
            }
        }

        /// <summary>Drops a reader or writer that is being destroyed from its node.</summary>
        public void RemoveEndpoint(object handle)
        {
            lock (_lock)
            {
                foreach (var node in _nodes)
                {
                    var removed = node.Readers.RemoveAll(e => ReferenceEquals(e.Handle, handle))
                        + node.Writers.RemoveAll(e => ReferenceEquals(e.Handle, handle));
                    if (removed > 0)
                    {
                        PublishLocked();
                        return;
                    }
                }
            }
        }

        /// <summary>
        /// The node of every writer recorded under a node, keyed by the writer's 16-byte GUID. The topic
        /// graph attributes this process's writers through it (<see cref="DDSInProcessNodeRegistry"/>)
        /// without waiting for their record to come back.
        /// </summary>
        public Dictionary<byte[], DDSNodeName> WriterNodes()
        {
            lock (_lock)
            {
                var result = new Dictionary<byte[], DDSNodeName>(ByteArrayComparer.Instance);
                foreach (var node in _nodes)
                {
                    foreach (var writer in node.Writers)
                        result[DDSGUID.Prefix(writer.Gid)] = new DDSNodeName(node.Namespace, node.Name);
                }
                return result;
            }
        }

        // MARK: Private

        private int NodeIndex(string name, string @namespace)
        {
            var ns = NormalizedNamespace(@namespace);
            return _nodes.FindIndex(n => n.Name == name && n.Namespace == ns);
        }

        /// <summary><c>/</c>-prefixed, without empty or trailing segments: the form rcl gives rmw_cyclonedds_cpp.</summary>
        internal static string NormalizedNamespace(string @namespace) =>
            "/" + string.Join("/", @namespace.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries));

        /// <summary>The current record. Caller holds the lock.</summary>
        private ParticipantEntitiesInfo InfoLocked(byte[] participantGid) =>
            new ParticipantEntitiesInfo(participantGid, _nodes.Select(node =>
                new ParticipantEntitiesInfo.NodeEntities(node.Namespace, node.Name,
                    node.Readers.Select(e => e.Gid), node.Writers.Select(e => e.Gid))));

        /// <summary>
        /// Writes the current record. Caller holds the lock. A failed write is not retried: the next change
        /// writes the full record again.
        /// </summary>
        private void PublishLocked()
        {
            var announcer = _announcer;
            if (announcer == null) return;
            var data = InfoLocked(announcer.ParticipantGid).Encode(announcer.GidSize);
            var now = (ulong)Math.Max(0, (DateTime.UtcNow - DateTime.UnixEpoch).Ticks) * 100UL;
            try
            {
                _client.WriteRawCDR(announcer.Writer, data, now);
            }
            catch
            {
            }
        }
    }

    // MARK: - Tracking client

    /// <summary>
    /// The client a <see cref="DDSTransportSession"/> and its entities use: it forwards every call to the
    /// session's own client and keeps <see cref="DDSParticipantGraph"/> in step. A reader or writer created
    /// inside a node-scoped create call joins the call's endpoint scope; a destroyed one leaves its node.
    /// </summary>
    internal sealed class DDSGraphTrackingClient : IDDSClient
    {
        private readonly IDDSClient _base;
        private readonly DDSParticipantGraph _graph;

        internal DDSGraphTrackingClient(IDDSClient @base, DDSParticipantGraph graph)
        {
            _base = @base;
            _graph = graph;
        }

        /// <summary>The wrapped client.</summary>
        internal IDDSClient Base => _base;

        public bool IsAvailable => _base.IsAvailable;

        public void CreateSession(int domainId, DDSBridgeDiscoveryConfig discoveryConfig) =>
            _base.CreateSession(domainId, discoveryConfig);

        public void DestroySession() => _base.DestroySession();

        public bool IsConnected() => _base.IsConnected();

        public string? GetSessionId() => _base.GetSessionId();

        public IDDSWriterHandle CreateRawWriter(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData)
        {
            var writer = _base.CreateRawWriter(topicName, typeName, qos, userData);
            DDSParticipantGraph.CurrentScope?.Add(writer);
            return writer;
        }

        public void WriteRawCDR(IDDSWriterHandle writer, byte[] data, ulong timestamp) =>
            _base.WriteRawCDR(writer, data, timestamp);

        public void DestroyWriter(IDDSWriterHandle writer)
        {
            _graph.RemoveEndpoint(writer);
            _base.DestroyWriter(writer);
        }

        public int? PublicationMatchedCount(IDDSWriterHandle writer) => _base.PublicationMatchedCount(writer);

        public IDDSReaderHandle CreateRawReader(string topicName, string typeName, DDSBridgeQoSConfig qos,
            string? userData, Action<byte[], ulong> handler)
        {
            var reader = _base.CreateRawReader(topicName, typeName, qos, userData, handler);
            DDSParticipantGraph.CurrentScope?.Add(reader);
            return reader;
        }

        public void DestroyReader(IDDSReaderHandle reader)
        {
            _graph.RemoveEndpoint(reader);
            _base.DestroyReader(reader);
        }

        public bool IsPublicationMatched(IDDSWriterHandle writer) => _base.IsPublicationMatched(writer);

        public bool IsSubscriptionMatched(IDDSReaderHandle reader) => _base.IsSubscriptionMatched(reader);

        public byte[]? ParticipantGUID() => _base.ParticipantGUID();

        public byte[]? WriterGUID(IDDSWriterHandle writer) => _base.WriterGUID(writer);

        public byte[]? ReaderGUID(IDDSReaderHandle reader) => _base.ReaderGUID(reader);

        public DDSDiscoverySnapshot DiscoverySnapshot() => _base.DiscoverySnapshot();
    }
}
