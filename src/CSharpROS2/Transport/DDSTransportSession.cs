// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession.swift
// TransportSession implementation using IDDSClient (injected so tests can substitute it).

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;

namespace CSharpROS2.Transport
{
    /// <summary>
    /// <see cref="ITransportSession"/> over DDS via <see cref="IDDSClient"/>. The production client is
    /// <c>CSharpROS2.Native.Dds.DDSClient</c>; tests inject a mock. The session announces its nodes and
    /// their endpoints on <c>ros_discovery_info</c> (see <c>DDSTransportSessionDiscovery.cs</c>). Thread-safe.
    /// </summary>
    internal sealed partial class DDSTransportSession : ITransportSession, INodeScopedSession, ITopicGraphSession
    {
        /// <summary>
        /// The injected client wrapped in a <see cref="DDSGraphTrackingClient"/>, so that every reader and
        /// writer the session creates or destroys updates <see cref="Graph"/>.
        /// </summary>
        internal readonly IDDSClient Client;

        /// <summary>The nodes of the session's participant, published on <c>ros_discovery_info</c>.</summary>
        internal readonly DDSParticipantGraph Graph;

        /// <summary>The <c>ros_discovery_info</c> records of the domain, read for the topic graph.</summary>
        internal readonly DDSDiscoveryInfoCache DiscoveryInfo;

        /// <summary>Serializes the topic graph reads, which run off the caller's thread (Swift's graph queue).</summary>
        private readonly SemaphoreSlim _graphQueue = new SemaphoreSlim(1, 1);

        private readonly Dictionary<string, DDSTransportPublisherImpl> _publishers = new Dictionary<string, DDSTransportPublisherImpl>();
        private readonly List<DDSTransportSubscriberImpl> _subscribers = new List<DDSTransportSubscriberImpl>();
        private readonly List<DDSTransportServiceServerImpl> _serviceServers = new List<DDSTransportServiceServerImpl>();
        private readonly List<DDSTransportServiceClientImpl> _serviceClients = new List<DDSTransportServiceClientImpl>();
        private readonly List<DDSTransportActionServerImpl> _actionServers = new List<DDSTransportActionServerImpl>();
        private readonly List<DDSTransportActionClientImpl> _actionClients = new List<DDSTransportActionClientImpl>();
        private readonly object _lock = new object();
        private string _sessionId = "";
        private bool _isOpen;

        public TransportType TransportType => TransportType.Dds;

        public bool IsConnected
        {
            get
            {
                lock (_lock) return _isOpen && Client.IsConnected();
            }
        }

        public string SessionId
        {
            get
            {
                lock (_lock) return _sessionId;
            }
        }

        /// <summary>Whether the session is open (Swift <c>isOpen</c>).</summary>
        internal bool IsOpen
        {
            get
            {
                lock (_lock) return _isOpen;
            }
        }

        public DDSTransportSession(IDDSClient client)
        {
            Graph = new DDSParticipantGraph(client);
            DiscoveryInfo = new DDSDiscoveryInfoCache(client);
            Client = new DDSGraphTrackingClient(client, Graph);
        }

        public Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default)
        {
            if (config.Type != TransportType.Dds)
                throw TransportException.InvalidConfiguration($"Expected DDS configuration, got {config.Type.RawValue()}");

            config.Validate();

            if (!Client.IsAvailable)
                throw TransportException.UnsupportedFeature("DDS transport not available (CycloneDDS not compiled)");

            DDSBridgeDiscoveryMode discoveryMode;
            switch (config.DdsDiscoveryMode)
            {
                case DDSDiscoveryMode.Unicast:
                    discoveryMode = DDSBridgeDiscoveryMode.Unicast;
                    break;
                case DDSDiscoveryMode.Hybrid:
                    discoveryMode = DDSBridgeDiscoveryMode.Hybrid;
                    break;
                default:
                    discoveryMode = DDSBridgeDiscoveryMode.Multicast;
                    break;
            }

            var discoveryConfig = new DDSBridgeDiscoveryConfig(
                discoveryMode,
                config.DdsUnicastPeers.SelectMany(p => p.DiscoveryAddresses).ToArray(),
                config.DdsNetworkInterface);

            Client.CreateSession(config.DomainId, discoveryConfig);

            lock (_lock)
            {
                _isOpen = true;
                _sessionId = Client.GetSessionId() ?? GenerateFallbackSessionId();
            }

            // A context passes its distribution as the wire mode; it picks the gid size and type hash of
            // the `ros_discovery_info` record.
            var distro = config.WireMode ?? Ros2Distro.Jazzy;
            Graph.Start(distro);
            DiscoveryInfo.Start(distro);
            DDSInProcessNodeRegistry.Shared.Register(Graph);
            return Task.CompletedTask;
        }

        public void Close()
        {
            // Stop announcing first: the participant leaves the network below, and hosts drop its record
            // with it.
            DDSInProcessNodeRegistry.Shared.Unregister(Graph);
            Graph.Stop();
            DiscoveryInfo.Stop();

            foreach (var pub in TakeAll(_publishers.Values, _publishers.Clear)) TryIgnore(pub.Close);
            foreach (var sub in TakeAll(_subscribers, _subscribers.Clear)) TryIgnore(sub.Close);
            foreach (var server in TakeAll(_serviceServers, _serviceServers.Clear)) TryIgnore(server.Close);
            foreach (var serviceClient in TakeAll(_serviceClients, _serviceClients.Clear)) TryIgnore(serviceClient.Close);
            foreach (var srv in TakeAll(_actionServers, _actionServers.Clear)) TryIgnore(srv.Close);
            foreach (var cli in TakeAll(_actionClients, _actionClients.Clear)) TryIgnore(cli.Close);

            lock (_lock)
            {
                _isOpen = false;
                _sessionId = "";
            }

            Client.DestroySession();
        }

        // MARK: - Helpers

        private List<T> TakeAll<T>(IEnumerable<T> source, Action clear)
        {
            lock (_lock)
            {
                var list = source.ToList();
                clear();
                return list;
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

        /// <summary>Throws <c>NotConnected</c> when the session is not open.</summary>
        private void EnsureOpen()
        {
            lock (_lock)
            {
                if (!_isOpen) throw TransportException.NotConnected();
            }
        }

        internal static DDSBridgeQoSConfig BridgeQoS(TransportQoS qos) => TransportQoSMapper.ToDDSBridgeQoSConfig(qos);

        /// <summary>Wraps a client error as <c>SubscriberCreationFailed</c>, as Swift does for <c>DDSError</c>.</summary>
        internal static Exception SubscriberCreationError(Exception e) =>
            e is DDSException d ? TransportException.SubscriberCreationFailed(d.Message) : e;

        private static string GenerateFallbackSessionId() => Guid.NewGuid().ToString("N").ToLowerInvariant();
    }
}
