// Port of swift-ros2 Sources/SwiftROS2/Context.swift (+ the topicGraph() extension of TopicGraph.swift)
// ROS 2 Context: entry point for the csharp-ros2 library

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Native.Dds;
#if !CSROS2_STATIC_NATIVE
using CSharpROS2.Native.Rcl;
#endif
using CSharpROS2.Native.Zenoh;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// ROS 2 context: the entry point for creating nodes. A context owns a single transport session that
    /// all its nodes share. Multiple contexts can coexist. Thread-safe.
    /// </summary>
    /// <example><code>
    /// await using var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/192.168.1.1:7447"));
    /// var node = await ctx.CreateNodeAsync("my_node", "/ios");
    /// </code></example>
    public sealed class Ros2Context : IDisposable, IAsyncDisposable
    {
        /// <summary>
        /// The transport configuration the session was opened with: the one passed to
        /// <see cref="CreateAsync(TransportConfig, Ros2Distro, int?, CancellationToken)"/>, moved to the
        /// <c>domainId</c> argument when one was given.
        /// </summary>
        public TransportConfig Config { get; }

        /// <summary>The host's ROS 2 distribution.</summary>
        public Ros2Distro Distro { get; }

        /// <summary>The ROS 2 domain the session runs on. Always equal to <c>Config.DomainId</c>.</summary>
        public int DomainId { get; }

        internal ITransportSession Session { get; }

        private readonly List<Ros2Node> _nodes = new List<Ros2Node>();
        private readonly object _lock = new object();

        /// <summary>
        /// Runs this context's blocking teardown calls (entity, node and session closes) in order, off the
        /// thread pool. Its label is unique per context (<c>csharp-ros2.context.&lt;transport&gt;.teardown.&lt;n&gt;</c>).
        /// </summary>
        internal TeardownQueue TeardownQueue { get; }

        private Ros2Context(TransportConfig config, Ros2Distro distro, ITransportSession session)
        {
            Config = config;
            Distro = distro;
            DomainId = config.DomainId;
            Session = session;
            TeardownQueue = new TeardownQueue($"csharp-ros2.context.{config.Type.RawValue()}.teardown");
        }

        /// <summary>
        /// Create a context and open its transport session.
        /// </summary>
        /// <param name="transport">Transport configuration (Zenoh, DDS, or RCL).</param>
        /// <param name="distro">
        /// The host's ROS 2 distribution (default Jazzy). It is the default of <see cref="TransportConfig.WireMode"/>;
        /// an explicit wire mode wins for the wire format, and the context logs one warning when it differs.
        /// <paramref name="distro"/> alone decides the type-hash and schema handling of the entities.
        /// </param>
        /// <param name="domainId">
        /// ROS 2 domain ID that overrides <c>transport.DomainId</c> (null: use the transport's). Must be 0–232;
        /// opening the session throws <see cref="TransportErrorKind.InvalidConfiguration"/> otherwise. Unicast
        /// DDS peers on the discovery port of the transport's domain move to the discovery port of this one.
        /// </param>
        /// <param name="cancellationToken">Cancels the open.</param>
        public static Task<Ros2Context> CreateAsync(TransportConfig transport, Ros2Distro distro = Ros2Distro.Jazzy,
            int? domainId = null, CancellationToken cancellationToken = default) =>
            CreateAsync(transport, null, distro, domainId, WireModeMismatch.LogToSystem, cancellationToken);

        /// <summary>
        /// Internal factory for tests / custom transport sessions. <paramref name="log"/> receives the warning
        /// for a wire mode that differs from <paramref name="distro"/>.
        /// </summary>
        internal static async Task<Ros2Context> CreateAsync(TransportConfig transport, ITransportSession? session,
            Ros2Distro distro = Ros2Distro.Jazzy, int? domainId = null, Action<string>? log = null,
            CancellationToken cancellationToken = default)
        {
            // An explicit domainId wins over the transport's: the session is made and opened on the
            // overridden configuration.
            var config = domainId.HasValue ? transport.WithDomainId(domainId.Value) : transport;
            var ctx = new Ros2Context(config, distro, session ?? MakeDefaultSession(config));

            // An explicit wireMode wins over distro for the wire format; a different one is legal but
            // rarely intended, so say so once.
            var line = WireModeMismatch.Warning(config.WireMode, distro);
            if (line != null) (log ?? WireModeMismatch.LogToSystem)(line);

            if (!ctx.Session.IsConnected)
            {
                try
                {
                    await ctx.Session.OpenAsync(config.WithDefaultWireMode(distro), cancellationToken).ConfigureAwait(false);
                }
                catch
                {
                    // This context is never returned, so no caller can shut it down: release what the
                    // failed open left behind. The close is best effort; the open error is the one to report.
                    var failed = ctx.Session;
                    await ctx.TeardownQueue.RunAsync(() =>
                    {
                        try
                        {
                            failed.Close();
                        }
                        catch
                        {
                            // best effort
                        }
                    }).ConfigureAwait(false);
                    throw;
                }
            }
            return ctx;
        }

        /// <summary>
        /// Create a node in this context. <paramref name="options"/> defaults to
        /// <see cref="Ros2NodeOptions.Default"/>, which registers the node's parameter services.
        /// </summary>
        public async Task<Ros2Node> CreateNodeAsync(string name, string @namespace = "/", Ros2NodeOptions? options = null)
        {
            options ??= Ros2NodeOptions.Default;
            var node = new Ros2Node(name, @namespace, this, Session);
            // Let the transport create a real node where it models one (rcl). Wire-level transports
            // announce it. On a later failure the catch below destroys the node, which unregisters it.
            Session.RegisterNode(name, @namespace);
            if (options.StartParameterServices)
            {
                try
                {
                    await node.StartParameterServicesAsync().ConfigureAwait(false);
                }
                catch
                {
                    await node.DestroyAsync().ConfigureAwait(false);
                    throw;
                }
            }
            lock (_lock) _nodes.Add(node);
            return node;
        }

        /// <summary>
        /// Shut down the context and all nodes: destroys every node in creation order (closing its entities,
        /// then unregistering it), then closes the session, and completes once all of that is done.
        /// </summary>
        /// <remarks>
        /// The closes can block for as long as the transport stalls. They run on a serial thread that belongs
        /// to this context, after any teardown of this context that started earlier, never on the thread pool.
        /// Do not block a csharp-ros2 callback until a teardown of the same context finishes.
        /// </remarks>
        public Task ShutdownAsync() => TeardownQueue.RunAsync(ShutdownOnQueue);

        private void ShutdownOnQueue()
        {
            foreach (var node in TakeAllNodes()) node.CloseEntitiesAndUnregister();
            try
            {
                Session.Close();
            }
            catch
            {
                // Swift `try?`.
            }
        }

        /// <summary>Blocking <see cref="ShutdownAsync"/>.</summary>
        public void Dispose() => TeardownQueue.Run(ShutdownOnQueue);

        /// <summary>Same as <see cref="ShutdownAsync"/>.</summary>
        public ValueTask DisposeAsync() => new ValueTask(ShutdownAsync());

        private List<Ros2Node> TakeAllNodes()
        {
            lock (_lock)
            {
                var result = new List<Ros2Node>(_nodes);
                _nodes.Clear();
                return result;
            }
        }

        /// <summary>The session ID for debugging.</summary>
        public string SessionId => Session.SessionId;

        /// <summary>Whether the session is connected.</summary>
        public bool IsConnected => Session.IsConnected;

        // MARK: - Topic graph

        /// <summary>
        /// Returns a snapshot of every published topic in this context's ROS domain: one entry per topic name
        /// and type, sorted by name and then type, including hidden topics and this context's own publishers.
        /// </summary>
        /// <remarks>
        /// Wire Zenoh asks the router on every call and waits at most 1.5 s for the answer. Wire DDS and RCL
        /// read a local discovery cache, which can miss remote publishers for the first seconds; poll.
        /// Throws <see cref="TransportErrorKind.NotConnected"/> when the context is shut down or the Zenoh
        /// session lost its router, <see cref="TransportErrorKind.SessionUnhealthy"/> when the router does not
        /// answer in time, and <see cref="TransportErrorKind.UnsupportedFeature"/> without graph support.
        /// </remarks>
        public async Task<IReadOnlyList<TopicInfo>> TopicGraphAsync(CancellationToken cancellationToken = default)
        {
            if (!(Session is ITopicGraphSession graph)) throw TransportException.UnsupportedFeature("topic graph");
            var endpoints = await graph.PublisherEndpointsAsync(cancellationToken).ConfigureAwait(false);
            return TopicInfo.FromEndpoints(endpoints);
        }

        // MARK: - Default Session Factory

        /// <summary>
        /// The session for <paramref name="config"/>'s transport type. Windows routing: zenoh → wire Zenoh
        /// (zenoh-pico), dds → wire DDS (CycloneDDS), rcl → rcl.
        /// </summary>
        internal static ITransportSession MakeDefaultSession(TransportConfig config)
        {
            switch (config.Type)
            {
                case TransportType.Zenoh:
                    return new ZenohTransportSession(new ZenohClient());
                case TransportType.Dds:
                    return new DDSTransportSession(new DDSClient());
#if !CSROS2_STATIC_NATIVE
                case TransportType.Rcl:
                    return new RclTransportSession(new RclClient());
#endif
                default:
                    throw TransportException.UnsupportedFeature($"the {config.Type.DisplayName()} transport");
            }
        }
    }
}
