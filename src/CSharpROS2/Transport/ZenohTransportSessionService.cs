// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Service.swift
// Service Server / Client for the Zenoh transport. rmw_zenoh_cpp models a service as a
// queryable on `<domain>/<service>/<pkg>::srv::dds_::<Type>_/<service hash>`; the client
// issues a get with the request CDR as payload and the 33-byte attachment, the server's
// reply echoes the attachment's sequence number and GID.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        // MARK: Service

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler) =>
            CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, null, qos, nodeName,
                nodeNamespace, handler);

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace) =>
            CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, null, qos, nodeName, nodeNamespace);

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace,
            Func<byte[], Task<byte[]>> handler)
        {
            var endpoint = MakeServiceEndpoint(name, serviceTypeName, requestTypeHash, serviceTypeHash);
            var server = new ZenohTransportServiceServerImpl(name, endpoint.KeyExpr, endpoint.Codec, handler);
            var serverRef = new StrongReference<ZenohTransportServiceServerImpl>(server);

            IZenohQueryableHandle queryable;
            try
            {
                queryable = Client.DeclareQueryable(endpoint.KeyExpr, query =>
                {
                    if (serverRef.TryGetTarget(out var s)) s.HandleQuery(query);
                });
            }
            catch (ZenohException e)
            {
                throw TransportException.SubscriberCreationFailed(e.Message);
            }

            IZenohLivelinessTokenHandle token;
            try
            {
                token = DeclareServiceToken(ServiceEntityKind.ServiceServer, endpoint, name, qos,
                    NodeIdentity(nodeName, nodeNamespace));
            }
            catch
            {
                TryIgnore(queryable.Close);
                throw;
            }
            server.Attach(queryable, token);

            lock (_publishersLock) _serviceServers.Add(server);
            return server;
        }

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, string? serviceTypeHash, TransportQoS qos, string? nodeName, string? nodeNamespace)
        {
            var endpoint = MakeServiceEndpoint(name, serviceTypeName, requestTypeHash, serviceTypeHash);
            var tokenKeyExpr = MakeEntityToken(ServiceEntityKind.ServiceClient.RawValue(), endpoint.Codec, endpoint.DomainId,
                name, endpoint.Naming.DdsTypeName, endpoint.Naming.TypeHash, qos, NodeIdentity(nodeName, nodeNamespace));
            var token = DeclareToken(tokenKeyExpr);

            // Its requests carry the GID rmw_zenoh_cpp derives from its token.
            var serviceClient = new ZenohTransportServiceClientImpl(
                Client,
                endpoint.Codec,
                ZenohWireCodec.EntityGid(tokenKeyExpr),
                endpoint.KeyExpr,
                endpoint.Codec.MakeServiceServerLivelinessQuery(endpoint.DomainId, name, endpoint.Naming.DdsTypeName),
                name,
                token);
            lock (_publishersLock) _serviceClients.Add(serviceClient);
            return serviceClient;
        }

        // MARK: - Plain TransportSession entry points

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, Func<byte[], Task<byte[]>> handler) =>
            CreateServiceServer(name, serviceTypeName, requestTypeHash, responseTypeHash, null, qos, null, null, handler);

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos) =>
            CreateServiceClient(name, serviceTypeName, requestTypeHash, responseTypeHash, null, qos, null, null);

        // MARK: - Naming helpers

        internal sealed class ServiceEndpoint
        {
            public ZenohWireCodec Codec { get; }
            public int DomainId { get; }
            public ZenohServiceNaming Naming { get; }
            public string KeyExpr { get; }

            public ServiceEndpoint(ZenohWireCodec codec, int domainId, ZenohServiceNaming naming, string keyExpr)
            {
                Codec = codec;
                DomainId = domainId;
                Naming = naming;
                KeyExpr = keyExpr;
            }
        }

        internal ServiceEndpoint MakeServiceEndpoint(string name, string serviceTypeName, string? requestTypeHash,
            string? serviceTypeHash)
        {
            if (string.IsNullOrEmpty(name))
                throw TransportException.InvalidConfiguration("Service name cannot be empty");
            if (string.IsNullOrEmpty(serviceTypeName))
                throw TransportException.InvalidConfiguration("Service type name cannot be empty");
            var (cfg, codec) = OpenState();
            var naming = ZenohServiceNaming.Resolve(
                codec.Distro,
                TypeNameConverter.ToDDSServiceTypeName(serviceTypeName),
                serviceTypeHash,
                TypeNameConverter.ToDDSServiceRequestTypeName(serviceTypeName),
                requestTypeHash);
            if (naming.IsLegacy) ZenohServiceHashFallbackLog.Shared.ReportOnce(serviceTypeName);
            var keyExpr = codec.MakeEntityKeyExpr(cfg.DomainId, name, naming.DdsTypeName, naming.TypeHash);
            return new ServiceEndpoint(codec, cfg.DomainId, naming, keyExpr);
        }

        /// <summary>Declare the <c>SS</c> / <c>SC</c> liveliness token of a service endpoint of <paramref name="node"/>.</summary>
        internal IZenohLivelinessTokenHandle DeclareServiceToken(ServiceEntityKind kind, ServiceEndpoint endpoint,
            string name, TransportQoS qos, ZenohNodeIdentity node) =>
            DeclareEntityToken(kind.RawValue(), endpoint.Codec, endpoint.DomainId, name, endpoint.Naming.DdsTypeName,
                endpoint.Naming.TypeHash, qos, node);

        /// <summary>Declare the liveliness token of one entity (<c>SS</c>, <c>SC</c>, <c>MP</c> or <c>MS</c>).</summary>
        internal IZenohLivelinessTokenHandle DeclareEntityToken(string kind, ZenohWireCodec codec, int domainId, string name,
            string ddsTypeName, string? typeHash, TransportQoS qos, ZenohNodeIdentity node) =>
            DeclareToken(MakeEntityToken(kind, codec, domainId, name, ddsTypeName, typeHash, qos, node));

        /// <summary>The liveliness token of one entity of <paramref name="node"/>, with a new entity id.</summary>
        internal string MakeEntityToken(string kind, ZenohWireCodec codec, int domainId, string name, string ddsTypeName,
            string? typeHash, TransportQoS qos, ZenohNodeIdentity node) =>
            codec.MakeEntityLivelinessToken(
                kind, domainId, SessionId, node.Id,
                EntityManager.GetNextEntityId().ToString(System.Globalization.CultureInfo.InvariantCulture),
                node.Namespace, node.Name, name, ddsTypeName, typeHash, qos.ToQoSPolicy());

        /// <summary>
        /// Declare a liveliness token. A publisher (<c>MP</c>) token joins the session's own-token set once
        /// declared, and leaves it when the returned handle is closed.
        /// </summary>
        internal IZenohLivelinessTokenHandle DeclareToken(string tokenKeyExpr)
        {
            IZenohLivelinessTokenHandle handle;
            try
            {
                handle = Client.DeclareLivelinessToken(tokenKeyExpr);
            }
            catch (ZenohException e)
            {
                throw TransportException.SubscriberCreationFailed(e.Message);
            }
            if (!ZenohOwnPublisherTokens.IsPublisherToken(tokenKeyExpr)) return handle;
            OwnPublisherTokens.Insert(tokenKeyExpr);
            return new ZenohTrackedLivelinessToken(handle, tokenKeyExpr, OwnPublisherTokens);
        }

        // MARK: - Internal lock helpers

        private List<ZenohTransportServiceServerImpl> TakeAllServiceServers()
        {
            lock (_publishersLock)
            {
                var output = _serviceServers.ToList();
                _serviceServers.Clear();
                return output;
            }
        }

        private List<ZenohTransportServiceClientImpl> TakeAllServiceClients()
        {
            lock (_publishersLock)
            {
                var output = _serviceClients.ToList();
                _serviceClients.Clear();
                return output;
            }
        }
    }

    // MARK: - Zenoh Transport Service Server

    internal sealed class ZenohTransportServiceServerImpl : ITransportService
    {
        public string Name { get; }
        private readonly string _keyExpr;
        private readonly ZenohWireCodec _codec;
        private readonly Func<byte[], Task<byte[]>> _handler;
        private IZenohQueryableHandle? _queryable;
        private IZenohLivelinessTokenHandle? _livelinessToken;
        private readonly object _lock = new object();
        private bool _closed;

        public bool IsActive
        {
            get { lock (_lock) return !_closed && _queryable != null; }
        }

        internal ZenohTransportServiceServerImpl(string name, string keyExpr, ZenohWireCodec codec,
            Func<byte[], Task<byte[]>> handler)
        {
            Name = name;
            _keyExpr = keyExpr;
            _codec = codec;
            _handler = handler;
        }

        internal void Attach(IZenohQueryableHandle queryable, IZenohLivelinessTokenHandle token)
        {
            lock (_lock)
            {
                _queryable = queryable;
                _livelinessToken = token;
            }
        }

        /// <summary>Called from a zenoh-pico-owned thread: run the handler on the thread pool, then reply.</summary>
        internal void HandleQuery(IZenohQueryHandle query)
        {
            var userRequestCDR = query.Payload;
            var replyAttachment = ZenohServiceAttachment.Reply(query.Attachment, _codec);
            var captured = _handler;
            Task.Run(async () =>
            {
                try
                {
                    var userReplyCDR = await captured(userRequestCDR).ConfigureAwait(false);
                    ZenohTransportSession.TryIgnore(() => query.Reply(userReplyCDR, replyAttachment));
                }
                catch (Exception e)
                {
                    ZenohTransportSession.TryIgnore(() => query.ReplyError(e.Message));
                }
            });
        }

        public void Close()
        {
            IZenohQueryableHandle? q;
            IZenohLivelinessTokenHandle? token;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                q = _queryable;
                token = _livelinessToken;
                _queryable = null;
                _livelinessToken = null;
            }
            if (token != null) ZenohTransportSession.TryIgnore(token.Close);
            if (q != null) ZenohTransportSession.TryIgnore(q.Close);
        }
    }

    // MARK: - Zenoh Transport Service Client

    internal sealed class ZenohTransportServiceClientImpl : ITransportClient
    {
        private readonly IZenohClient _client;
        private readonly ZenohWireCodec _codec;
        private readonly byte[] _gid;
        private readonly string _keyExpr;

        /// <summary>Liveliness query matching the <c>SS</c> tokens of this service's servers.</summary>
        private readonly string _serverQueryKeyExpr;

        public string Name { get; }

        private long _nextSeq;
        private readonly object _lock = new object();
        private bool _closed;
        private IZenohLivelinessTokenHandle? _livelinessToken;

        public bool IsActive
        {
            get { lock (_lock) return !_closed; }
        }

        internal ZenohTransportServiceClientImpl(IZenohClient client, ZenohWireCodec codec, byte[] gid, string keyExpr,
            string serverQueryKeyExpr, string name, IZenohLivelinessTokenHandle? livelinessToken)
        {
            _client = client;
            _codec = codec;
            _gid = gid;
            _keyExpr = keyExpr;
            _serverQueryKeyExpr = serverQueryKeyExpr;
            Name = name;
            _livelinessToken = livelinessToken;
        }

        /// <summary>
        /// Wait until a server of this service is announced (its <c>SS</c> token). Throws
        /// <c>ConnectionTimeout</c> if no server appears before <paramref name="timeout"/>.
        /// </summary>
        public async Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_closed) throw TransportException.SessionClosed();
            }
            if (await ZenohServiceDiscovery.WaitForServersAsync(_client, new[] { _serverQueryKeyExpr }, timeout,
                    cancellationToken: cancellationToken).ConfigureAwait(false))
                return;
            throw TransportException.ConnectionTimeout(timeout);
        }

        public Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_closed) throw TransportException.SessionClosed();
            }

            var seq = Interlocked.Increment(ref _nextSeq);
            var attachment = _codec.BuildAttachment(seq, ZenohServiceAttachment.NowNsec(), _gid);
            var timeoutMs = timeout.ZenohQueryTimeoutMs();
            var state = new CallState(timeout);
            if (cancellationToken.IsCancellationRequested)
            {
                state.Cancel();
                return state.Task;
            }
            var registration = cancellationToken.Register(state.Cancel);
            try
            {
                _client.Get(_keyExpr, requestCDR, attachment, timeoutMs,
                    reply =>
                    {
                        if (reply.IsSuccess)
                        {
                            state.DeliverReply(reply.Sample!.Payload, false);
                        }
                        else
                        {
                            var err = reply.Error!;
                            var msg = err.Kind == ZenohErrorKind.QueryReplyError ? err.Detail : err.Message;
                            state.DeliverReply(Encoding.UTF8.GetBytes(msg), true);
                        }
                    },
                    state.Finish);
            }
            catch (Exception e)
            {
                state.Fail(e);
            }
            return WithRegistration(state.Task, registration);
        }

        private static async Task<byte[]> WithRegistration(Task<byte[]> task, CancellationTokenRegistration registration)
        {
            try
            {
                return await task.ConfigureAwait(false);
            }
            finally
            {
                registration.Dispose();
            }
        }

        public void Close()
        {
            IZenohLivelinessTokenHandle? token;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                token = _livelinessToken;
                _livelinessToken = null;
            }
            if (token != null) ZenohTransportSession.TryIgnore(token.Close);
        }

        /// <summary>
        /// State of a single in-flight call: the first reply is stored and the call resolves when
        /// <c>onFinish</c> fires (with <c>RequestTimeout</c> when no reply came). Resolves once.
        /// </summary>
        private sealed class CallState
        {
            private readonly object _lock = new object();
            private readonly TaskCompletionSource<byte[]> _tcs =
                new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
            private readonly TimeSpan _timeout;
            private bool _resolved;
            private (byte[] Payload, bool IsError)? _receivedReply;

            public CallState(TimeSpan timeout) => _timeout = timeout;

            public Task<byte[]> Task => _tcs.Task;

            public void DeliverReply(byte[] payload, bool isError)
            {
                lock (_lock)
                {
                    if (_receivedReply == null) _receivedReply = (payload, isError);
                }
            }

            public void Finish()
            {
                (byte[] Payload, bool IsError)? reply;
                lock (_lock)
                {
                    if (_resolved) return;
                    _resolved = true;
                    reply = _receivedReply;
                }
                if (reply is { } r)
                {
                    if (r.IsError)
                        _tcs.TrySetException(TransportException.ServiceHandlerFailed(Encoding.UTF8.GetString(r.Payload)));
                    else
                        _tcs.TrySetResult(r.Payload);
                }
                else
                {
                    _tcs.TrySetException(TransportException.RequestTimeout(_timeout));
                }
            }

            public void Fail(Exception error)
            {
                lock (_lock)
                {
                    if (_resolved) return;
                    _resolved = true;
                }
                _tcs.TrySetException(error);
            }

            public void Cancel()
            {
                lock (_lock)
                {
                    if (_resolved) return;
                    _resolved = true;
                }
                _tcs.TrySetException(TransportException.RequestCancelled());
            }
        }
    }
}
