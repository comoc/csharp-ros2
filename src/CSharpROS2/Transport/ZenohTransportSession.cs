// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession.swift
// TransportSession implementation using IZenohClient (injected so tests can substitute it).

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// <see cref="ITransportSession"/> over Zenoh via <see cref="IZenohClient"/>. The production client
    /// is <c>CSharpROS2.Native.Zenoh.ZenohClient</c>; tests inject a mock. Thread-safe.
    /// </summary>
    internal sealed partial class ZenohTransportSession : ITransportSession, INodeScopedSession, ITopicGraphSession
    {
        internal readonly IZenohClient Client;
        private TransportConfig? _config;
        private readonly Dictionary<string, ZenohTransportPublisher> _publishers = new Dictionary<string, ZenohTransportPublisher>();
        private readonly List<ZenohTransportServiceServerImpl> _serviceServers = new List<ZenohTransportServiceServerImpl>();
        private readonly List<ZenohTransportServiceClientImpl> _serviceClients = new List<ZenohTransportServiceClientImpl>();
        private readonly List<ZenohTransportActionServerImpl> _actionServers = new List<ZenohTransportActionServerImpl>();
        private readonly List<ZenohTransportActionClientImpl> _actionClients = new List<ZenohTransportActionClientImpl>();

        /// <summary>The nodes whose entities this session announces, keyed by <c>&lt;namespace&gt;|&lt;name&gt;</c>.</summary>
        private readonly Dictionary<string, ZenohNodeEntry> _nodes = new Dictionary<string, ZenohNodeEntry>();

        private readonly object _publishersLock = new object();
        internal readonly EntityManager EntityManager;

        /// <summary>
        /// The source of every publisher's GID when one is passed in; without it, each publisher and client
        /// gets the GID rmw_zenoh_cpp derives from its token.
        /// </summary>
        internal readonly GIDManager? GidManager;

        /// <summary>The topic graph's liveliness queries: single flight, deadline, stalled budget.</summary>
        internal readonly ZenohGraphQueries GraphQueries = new ZenohGraphQueries();

        /// <summary>The <c>MP</c> tokens this session has declared and not yet undeclared.</summary>
        internal readonly ZenohOwnPublisherTokens OwnPublisherTokens = new ZenohOwnPublisherTokens();

        private Ros2Distro? _resolvedWireMode;

        /// <summary>The wire mode of the open session: the configured one, Jazzy when none is configured.</summary>
        internal Ros2Distro? ResolvedWireMode => _resolvedWireMode;

        public TransportType TransportType => TransportType.Zenoh;

        /// <summary>
        /// Whether the session can still talk to the network: the client is healthy and the topic graph's
        /// queries have not stalled.
        /// </summary>
        public bool IsConnected => Client.IsSessionHealthy() && !GraphQueries.IsStalled;

        /// <summary>The deadline and the stalled-query budget of <see cref="PublisherEndpointsAsync"/>.</summary>
        internal ZenohGraphLimits GraphLimits
        {
            get => GraphQueries.Limits;
            set => GraphQueries.Limits = value;
        }

        public string SessionId
        {
            get
            {
                try
                {
                    return Client.GetSessionId();
                }
                catch
                {
                    return "unknown";
                }
            }
        }

        public ZenohTransportSession(IZenohClient client, EntityManager? entityManager = null, GIDManager? gidManager = null)
        {
            Client = client;
            EntityManager = entityManager ?? new EntityManager();
            GidManager = gidManager;
        }

        public async Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default)
        {
            if (config.Type != TransportType.Zenoh)
                throw TransportException.InvalidConfiguration($"Expected Zenoh configuration, got {config.Type.RawValue()}");
            var locator = config.ZenohLocator;
            if (string.IsNullOrEmpty(locator))
                throw TransportException.InvalidConfiguration("Zenoh locator is required");

            try
            {
                config.Validate();
                var timeout = config.ConnectionTimeout > TimeSpan.Zero ? config.ConnectionTimeout : TimeSpan.FromSeconds(10);
                await ConnectWithTimeoutAsync(locator!, timeout, cancellationToken).ConfigureAwait(false);

                // A publisher created or a graph call made while the previous open closed can add to these
                // after Close() cleared them; start this open without that state.
                OwnPublisherTokens.RemoveAll();
                GraphQueries.Reset();
                lock (_publishersLock)
                {
                    _config = config;
                    _resolvedWireMode = config.WireMode ?? Ros2Distro.Jazzy;
                }
            }
            catch (ZenohException e)
            {
                throw TransportException.ConnectionFailed(e.Message);
            }
        }

        public void Close()
        {
            foreach (var pub in TakeAllPublishers()) TryIgnore(pub.Close);
            foreach (var server in TakeAllServiceServers()) TryIgnore(server.Close);
            foreach (var serviceClient in TakeAllServiceClients()) TryIgnore(serviceClient.Close);
            foreach (var s in TakeAllActionServers()) TryIgnore(s.Close);
            foreach (var c in TakeAllActionClients()) TryIgnore(c.Close);
            foreach (var token in TakeAllNodeTokens()) TryIgnore(token.Close);

            OwnPublisherTokens.RemoveAll();
            GraphQueries.Reset();

            // A session that never opened, or whose open failed, has nothing to close.
            lock (_publishersLock)
            {
                if (_config == null) return;
            }

            try
            {
                Client.Close();
            }
            catch
            {
                throw TransportException.SessionClosed();
            }

            lock (_publishersLock)
            {
                _resolvedWireMode = null;
                _config = null;
            }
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

        public bool CheckHealth() => Client.IsSessionHealthy();

        /// <summary>
        /// The configuration and wire codec of the open session. Reads the client's health, not
        /// <see cref="IsConnected"/>, so a graph-stalled session keeps creating entities.
        /// </summary>
        internal (TransportConfig Config, ZenohWireCodec Codec) OpenState()
        {
            TransportConfig? config;
            Ros2Distro? distro;
            lock (_publishersLock)
            {
                config = _config;
                distro = _resolvedWireMode;
            }
            if (!Client.IsSessionHealthy() || config == null || distro == null)
                throw TransportException.NotConnected();
            return (config, new ZenohWireCodec(distro.Value));
        }

        // MARK: - Node Identity

        /// <summary>
        /// The node an entity is announced under. Without a node name, the entity belongs to a
        /// <c>swift_ros2_node</c> in the root namespace (kept from Swift for wire compatibility).
        /// </summary>
        internal ZenohNodeIdentity NodeIdentity(string? name, string? @namespace)
        {
            var resolvedName = string.IsNullOrEmpty(name) ? "swift_ros2_node" : name!;
            var resolvedNamespace = ZenohNodeIdentity.NormalizedNamespace(@namespace);
            var key = $"{resolvedNamespace}|{resolvedName}";
            lock (_publishersLock)
            {
                if (_nodes.TryGetValue(key, out var entry)) return entry.Identity;
                var identity = new ZenohNodeIdentity(resolvedNamespace, resolvedName,
                    EntityManager.GetNextEntityId().ToString(System.Globalization.CultureInfo.InvariantCulture));
                _nodes[key] = new ZenohNodeEntry(identity);
                return identity;
            }
        }

        /// <summary>
        /// Announce a node with the <c>NN</c> token rmw_zenoh_cpp declares for it. Best effort. Two nodes
        /// with the same name and namespace share one identity and one token.
        /// </summary>
        public void RegisterNode(string name, string @namespace)
        {
            TransportConfig config;
            ZenohWireCodec codec;
            try
            {
                (config, codec) = OpenState();
            }
            catch
            {
                return;
            }
            var identity = NodeIdentity(name, @namespace);
            var key = $"{identity.Namespace}|{identity.Name}";
            bool needsToken;
            lock (_publishersLock)
            {
                if (_nodes.TryGetValue(key, out var e)) e.Registrations += 1;
                needsToken = _nodes.TryGetValue(key, out var e2) && e2.Registrations == 1;
            }
            if (!needsToken) return;

            IZenohLivelinessTokenHandle? token = null;
            try
            {
                token = Client.DeclareLivelinessToken(codec.MakeNodeLivelinessToken(
                    config.DomainId, SessionId, identity.Id, identity.Namespace, identity.Name));
            }
            catch
            {
            }
            bool keep;
            lock (_publishersLock)
            {
                keep = _nodes.TryGetValue(key, out var e) && e.Identity.Equals(identity) && e.Registrations > 0;
                if (keep) e!.Token = token;
            }
            if (!keep && token != null) TryIgnore(token.Close);
        }

        /// <summary>
        /// Withdraw a node once its last registration goes: its <c>NN</c> token is undeclared and a node
        /// created later under the same name gets a new node id.
        /// </summary>
        public void UnregisterNode(string name, string @namespace)
        {
            var key = $"{ZenohNodeIdentity.NormalizedNamespace(@namespace)}|{name}";
            IZenohLivelinessTokenHandle? token;
            lock (_publishersLock)
            {
                if (!_nodes.TryGetValue(key, out var entry) || entry.Registrations <= 0) return;
                entry.Registrations -= 1;
                token = entry.Registrations == 0 ? entry.Token : null;
                if (entry.Registrations == 0) _nodes.Remove(key);
            }
            if (token != null) TryIgnore(token.Close);
        }

        private List<IZenohLivelinessTokenHandle> TakeAllNodeTokens()
        {
            lock (_publishersLock)
            {
                var tokens = _nodes.Values.Where(n => n.Token != null).Select(n => n.Token!).ToList();
                _nodes.Clear();
                return tokens;
            }
        }
    }
}
