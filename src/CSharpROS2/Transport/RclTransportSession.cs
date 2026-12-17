// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession.swift
// ITransportSession backed by the real rcl stack via IRclClient. The rmw is selected at runtime
// from the transport type (swift-ros2's Linux behaviour; Windows works the same way).

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// <see cref="ITransportSession"/> backed by the real <c>rcl</c> stack via <see cref="IRclClient"/>.
    /// The production client is <c>CSharpROS2.Native.Rcl.RclClient</c>; tests inject a mock. Thread-safe.
    /// </summary>
    internal sealed partial class RclTransportSession : ITransportSession, INodeScopedSession
    {
        internal readonly IRclClient Client;
        private readonly object _lock = new object();
        private bool _isOpen;
        private string _sessionId = "";
        private readonly Dictionary<string, IRclNodeHandle> _nodes = new Dictionary<string, IRclNodeHandle>();
        private IRclNodeHandle? _currentNode;
        internal readonly List<RclTransportPublisher> Publishers = new List<RclTransportPublisher>();
        internal readonly List<RclTransportSubscriber> Subscribers = new List<RclTransportSubscriber>();
        internal readonly List<RclTransportServiceServer> ServiceServers = new List<RclTransportServiceServer>();
        internal readonly List<RclTransportServiceClient> ServiceClients = new List<RclTransportServiceClient>();
        internal readonly List<RclTransportActionServer> ActionServers = new List<RclTransportActionServer>();
        internal readonly List<RclTransportActionClient> ActionClients = new List<RclTransportActionClient>();

        /// <summary>
        /// Held for a whole topic-graph snapshot, and by <see cref="Close"/> while it takes the graph
        /// node, so the node is never destroyed under a running snapshot (rcl's graph calls are not
        /// thread-safe for one node).
        /// </summary>
        internal readonly object GraphLock = new object();

        /// <summary>The internal node the graph is read through. Guarded by <see cref="GraphLock"/>.</summary>
        internal IRclNodeHandle? GraphNode;

        /// <summary>Always <c>Rcl</c>: the backing stack is rcl whatever rmw serves it.</summary>
        public TransportType TransportType => TransportType.Rcl;

        public bool IsConnected
        {
            get { lock (_lock) return _isOpen; }
        }

        public string SessionId
        {
            get { lock (_lock) return _sessionId; }
        }

        public RclTransportSession(IRclClient client)
        {
            Client = client;
        }

        public Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default)
        {
            // Every accepted config opens a real rcl context; the client selects the rmw from the type.
            if (config.Type != TransportType.Rcl && config.Type != TransportType.Zenoh && config.Type != TransportType.Dds)
                throw TransportException.InvalidConfiguration($"Expected RCL, Zenoh, or DDS configuration, got {config.Type.RawValue()}");
            config.Validate();
            if (!Client.IsAvailable)
                throw TransportException.UnsupportedFeature("RCL transport not available (CRos2 not built)");
            // DDS discovery (each peer as host:port and as the bare host) on the RCL path; the
            // router locator on the Zenoh path.
            Client.CreateContext(
                config.DomainId,
                config.Type,
                config.DdsUnicastPeers.SelectMany(p => p.DiscoveryAddresses).ToList(),
                config.DdsNetworkInterface,
                config.Type == TransportType.Zenoh ? config.ZenohLocator : null);
            lock (_lock)
            {
                _isOpen = true;
                _sessionId = $"rcl-{config.DomainId}";
            }
            return Task.CompletedTask;
        }

        public void RegisterNode(string name, string @namespace)
        {
            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
            }
            var node = Client.CreateNode(name, @namespace);
            lock (_lock)
            {
                _nodes[NodeKey(name, @namespace)] = node;
                _currentNode = node;
            }
        }

        public void UnregisterNode(string name, string @namespace)
        {
            IRclNodeHandle? removed;
            lock (_lock)
            {
                var key = NodeKey(name, @namespace);
                if (_nodes.TryGetValue(key, out removed))
                {
                    _nodes.Remove(key);
                    if (ReferenceEquals(_currentNode, removed)) _currentNode = _nodes.Values.FirstOrDefault();
                }
            }
            if (removed != null) Client.DestroyNode(removed);
        }

        /// <summary>
        /// The node a new entity attaches to: the exact registered (name, namespace) when a name is
        /// given (null when unknown, so the caller errors), else the last-registered node. Caller holds
        /// the lock.
        /// </summary>
        private IRclNodeHandle? ResolveNodeLocked(string? name, string? @namespace)
        {
            if (name == null) return _currentNode;
            return _nodes.TryGetValue(NodeKey(name, @namespace ?? "/"), out var node) ? node : null;
        }

        /// <summary>
        /// Validate the session is open and a node exists; returns the node a new publisher attaches
        /// to. No topic-uniqueness restriction: rcl allows multiple publishers on one topic.
        /// </summary>
        internal IRclNodeHandle PreflightPublisher(string topic, string? nodeName, string? nodeNamespace)
        {
            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
                return ResolveNodeLocked(nodeName, nodeNamespace)
                    ?? throw TransportException.PublisherCreationFailed("no node registered — create a node first");
            }
        }

        internal IRclNodeHandle PreflightSubscriber(string? nodeName, string? nodeNamespace)
        {
            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
                return ResolveNodeLocked(nodeName, nodeNamespace)
                    ?? throw TransportException.SubscriberCreationFailed("no node registered — create a node first");
            }
        }

        internal IRclNodeHandle PreflightServiceEntity(string? nodeName, string? nodeNamespace)
        {
            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
                return ResolveNodeLocked(nodeName, nodeNamespace)
                    ?? throw TransportException.SubscriberCreationFailed("no node registered — create a node first");
            }
        }

        public void Close()
        {
            bool wasOpen;
            List<RclTransportActionClient> actClients;
            List<RclTransportActionServer> actServers;
            List<RclTransportServiceClient> srvClients;
            List<RclTransportServiceServer> srvServers;
            List<RclTransportSubscriber> subs;
            List<RclTransportPublisher> pubs;
            List<IRclNodeHandle> ns;
            lock (_lock)
            {
                wasOpen = _isOpen;
                actClients = TakeAll(ActionClients);
                actServers = TakeAll(ActionServers);
                srvClients = TakeAll(ServiceClients);
                srvServers = TakeAll(ServiceServers);
                subs = TakeAll(Subscribers);
                pubs = TakeAll(Publishers);
                ns = _nodes.Values.ToList();
                _nodes.Clear();
                _currentNode = null;
                _isOpen = false;
                _sessionId = "";
            }
            // Waits for a snapshot in flight; later snapshots see the session closed.
            IRclNodeHandle? graph;
            lock (GraphLock)
            {
                graph = GraphNode;
                GraphNode = null;
            }
            // Wait-thread entities first (each close joins its wait thread); clients before their
            // server counterparts so pending calls resume with SessionClosed first.
            foreach (var c in actClients) TryIgnore(c.Close);
            foreach (var s in actServers) TryIgnore(s.Close);
            foreach (var c in srvClients) TryIgnore(c.Close);
            foreach (var s in srvServers) TryIgnore(s.Close);
            foreach (var s in subs) TryIgnore(s.Close);
            foreach (var p in pubs) TryIgnore(p.Close);
            if (graph != null) Client.DestroyNode(graph);
            foreach (var n in ns) Client.DestroyNode(n);
            if (wasOpen) Client.DestroyContext();
        }

        // MARK: - Helpers

        private static List<T> TakeAll<T>(List<T> list)
        {
            var output = list.ToList();
            list.Clear();
            return output;
        }

        internal static void TryIgnore(Action action)
        {
            try
            {
                action();
            }
            catch
            {
                // Swift `try?`
            }
        }

        private static string NodeKey(string name, string @namespace)
        {
            var ns = string.IsNullOrEmpty(@namespace) ? "/" : @namespace;
            return ns.EndsWith("/", StringComparison.Ordinal) ? $"{ns}{name}" : $"{ns}/{name}";
        }

        internal void AppendPublisher(RclTransportPublisher pub)
        {
            lock (_lock) Publishers.Add(pub);
        }

        /// <summary>
        /// Register a created entity, re-checking that the session is still open: if <see cref="Close"/>
        /// interleaved between the preflight and the client create call, the entity would escape
        /// teardown. Close it here (joins the wait thread) and throw <c>NotConnected</c> instead.
        /// </summary>
        private void AppendOrClose<T>(List<T> list, T entity, Action close)
        {
            lock (_lock)
            {
                if (_isOpen)
                {
                    list.Add(entity);
                    return;
                }
            }
            TryIgnore(close);
            throw TransportException.NotConnected();
        }

        internal void AppendSubscriber(RclTransportSubscriber sub) => AppendOrClose(Subscribers, sub, sub.Close);

        internal void AppendServiceServer(RclTransportServiceServer server) =>
            AppendOrClose(ServiceServers, server, server.Close);

        internal void AppendServiceClient(RclTransportServiceClient serviceClient) =>
            AppendOrClose(ServiceClients, serviceClient, serviceClient.Close);

        internal void AppendActionServer(RclTransportActionServer server) =>
            AppendOrClose(ActionServers, server, server.Close);

        internal void AppendActionClient(RclTransportActionClient actionClient) =>
            AppendOrClose(ActionClients, actionClient, actionClient.Close);
    }
}
