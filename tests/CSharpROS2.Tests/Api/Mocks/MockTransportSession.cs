// Port of swift-ros2 Tests/SwiftROS2Tests/Mocks/MockTransportSession.swift
// In-memory ITransportSession used by the umbrella unit tests. Records publisher/subscriber creations
// and forwards published payloads through the matching subscriber's handler.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Api.Mocks
{
    internal class MockTransportSession : ITransportSession
    {
        private readonly object _lock = new object();

        public virtual TransportType TransportType => TransportType.Zenoh;

        private bool _isConnected = true;
        private string _sessionId = "mock-umbrella-session";
        private TransportException? _openShouldThrow;
        private TransportException? _closeShouldThrow;
        private TransportException? _registerNodeShouldThrow;
        private TransportException? _createPublisherShouldThrow;
        private readonly List<TransportConfig> _openedConfigs = new List<TransportConfig>();
        private readonly List<MockTransportPublisher> _publishers = new List<MockTransportPublisher>();
        private readonly List<MockTransportSubscriber> _subscribers = new List<MockTransportSubscriber>();
        private int _closedCount;
        private readonly List<(string Name, string Namespace)> _registeredNodes = new List<(string, string)>();
        private readonly List<(string Name, string Namespace)> _unregisteredNodes = new List<(string, string)>();
        private Action<Action<byte[], ulong>>? _onCreateSubscriber;

        public enum ServiceMode { Unsupported, Echo, NeverResponds }

        private ServiceMode _serviceMode = ServiceMode.Unsupported;
        private readonly List<MockTransportServiceServer> _services = new List<MockTransportServiceServer>();
        private readonly List<MockTransportServiceClient> _clients = new List<MockTransportServiceClient>();
        private readonly List<MockServiceEndpoint> _serviceEndpoints = new List<MockServiceEndpoint>();

        public bool IsConnected
        {
            get { lock (_lock) return _isConnected; }
            set { lock (_lock) _isConnected = value; }
        }

        public string SessionId
        {
            get { lock (_lock) return _sessionId; }
            set { lock (_lock) _sessionId = value; }
        }

        public TransportException? OpenShouldThrow { get { lock (_lock) return _openShouldThrow; } set { lock (_lock) _openShouldThrow = value; } }
        public TransportException? CloseShouldThrow { get { lock (_lock) return _closeShouldThrow; } set { lock (_lock) _closeShouldThrow = value; } }
        public TransportException? RegisterNodeShouldThrow { get { lock (_lock) return _registerNodeShouldThrow; } set { lock (_lock) _registerNodeShouldThrow = value; } }
        public TransportException? CreatePublisherShouldThrow { get { lock (_lock) return _createPublisherShouldThrow; } set { lock (_lock) _createPublisherShouldThrow = value; } }

        /// <summary>Called inside CreateSubscriber with the handler, before it returns.</summary>
        public Action<Action<byte[], ulong>>? OnCreateSubscriber { get { lock (_lock) return _onCreateSubscriber; } set { lock (_lock) _onCreateSubscriber = value; } }

        public List<TransportConfig> OpenedConfigs { get { lock (_lock) return _openedConfigs.ToList(); } }
        public List<MockTransportPublisher> Publishers { get { lock (_lock) return _publishers.ToList(); } }
        public List<MockTransportSubscriber> Subscribers { get { lock (_lock) return _subscribers.ToList(); } }
        public int ClosedCount { get { lock (_lock) return _closedCount; } }
        public List<(string Name, string Namespace)> RegisteredNodes { get { lock (_lock) return _registeredNodes.ToList(); } }
        public List<(string Name, string Namespace)> UnregisteredNodes { get { lock (_lock) return _unregisteredNodes.ToList(); } }
        public List<MockServiceEndpoint> ServiceEndpoints { get { lock (_lock) return _serviceEndpoints.ToList(); } }
        public List<MockTransportServiceServer> Services { get { lock (_lock) return _services.ToList(); } }
        public List<MockTransportServiceClient> Clients { get { lock (_lock) return _clients.ToList(); } }

        public Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default)
        {
            var e = OpenShouldThrow;
            if (e != null) throw e;
            if (config.Type != TransportType)
                throw TransportException.InvalidConfiguration($"Expected {TransportType} configuration, got {config.Type}");
            config.Validate();
            lock (_lock)
            {
                _openedConfigs.Add(config);
                _isConnected = true;
            }
            return Task.CompletedTask;
        }

        public void Close()
        {
            List<MockTransportPublisher> pubs;
            List<MockTransportSubscriber> subs;
            lock (_lock)
            {
                _closedCount++;
                _isConnected = false;
                pubs = _publishers.ToList();
                subs = _subscribers.ToList();
            }
            foreach (var p in pubs) p.Close();
            foreach (var s in subs) s.Close();
            var e = CloseShouldThrow;
            if (e != null) throw e;
        }

        public void RegisterNode(string name, string @namespace)
        {
            var e = RegisterNodeShouldThrow;
            if (e != null) throw e;
            lock (_lock) _registeredNodes.Add((name, @namespace));
        }

        public void UnregisterNode(string name, string @namespace)
        {
            lock (_lock) _unregisteredNodes.Add((name, @namespace));
        }

        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos)
        {
            bool connected;
            lock (_lock)
            {
                if (_createPublisherShouldThrow != null) throw _createPublisherShouldThrow;
                connected = _isConnected;
            }
            if (!connected) throw TransportException.NotConnected();
            if (topic.Length == 0) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (typeName.Length == 0) throw TransportException.InvalidConfiguration("Type name cannot be empty");
            var pub = new MockTransportPublisher(topic, typeName, typeHash, qos);
            lock (_lock) _publishers.Add(pub);
            var weak = new WeakReference<MockTransportSession>(this);
            pub.DeliveryFanout = (data, ts) =>
            {
                if (!weak.TryGetTarget(out var self)) return;
                List<MockTransportSubscriber> matches;
                lock (self._lock)
                {
                    matches = self._subscribers.Where(s => s.IsActive && s.Topic == topic && s.TypeName == typeName
                        && s.TypeHash == typeHash).ToList();
                }
                foreach (var s in matches) s.Handler(data, ts);
            };
            return pub;
        }

        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler)
        {
            if (!IsConnected) throw TransportException.NotConnected();
            if (topic.Length == 0) throw TransportException.InvalidConfiguration("Topic name cannot be empty");
            if (typeName.Length == 0) throw TransportException.InvalidConfiguration("Type name cannot be empty");
            var sub = new MockTransportSubscriber(topic, typeName, typeHash, qos, handler);
            Action<Action<byte[], ulong>>? onCreate;
            lock (_lock)
            {
                _subscribers.Add(sub);
                onCreate = _onCreateSubscriber;
            }
            onCreate?.Invoke(handler);
            return sub;
        }

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, Func<byte[], Task<byte[]>> handler)
        {
            ServiceMode mode;
            lock (_lock)
            {
                _serviceEndpoints.Add(new MockServiceEndpoint(true, serviceTypeName, requestTypeHash, responseTypeHash));
                mode = _serviceMode;
            }
            if (mode == ServiceMode.Unsupported)
                throw TransportException.UnsupportedFeature("MockTransportSession service server (override per test)");
            var svc = new MockTransportServiceServer(name, handler);
            lock (_lock) _services.Add(svc);
            return svc;
        }

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos)
        {
            ServiceMode mode;
            lock (_lock)
            {
                _serviceEndpoints.Add(new MockServiceEndpoint(false, serviceTypeName, requestTypeHash, responseTypeHash));
                mode = _serviceMode;
            }
            switch (mode)
            {
                case ServiceMode.Unsupported:
                    throw TransportException.UnsupportedFeature("MockTransportSession service client (override per test)");
                case ServiceMode.Echo:
                {
                    var cli = new MockTransportServiceClient(name, MockTransportServiceClient.Mode.Echo, async req =>
                    {
                        MockTransportServiceServer? target;
                        lock (_lock) target = _services.FirstOrDefault(s => s.Name == name);
                        if (target != null) return await target.Handler(req).ConfigureAwait(false);
                        throw TransportException.NotConnected();
                    });
                    lock (_lock) _clients.Add(cli);
                    return cli;
                }
                default:
                {
                    var cli = new MockTransportServiceClient(name, MockTransportServiceClient.Mode.NeverResponds,
                        _ => Task.FromResult(Array.Empty<byte>()));
                    lock (_lock) _clients.Add(cli);
                    return cli;
                }
            }
        }

        public Func<string, string, ActionRoleTypeHashes, TransportQoS, TransportActionServerHandlers, ITransportActionServer>? ActionServerFactory { get; set; }
        public Func<string, string, ActionRoleTypeHashes, TransportQoS, ITransportActionClient>? ActionClientFactory { get; set; }

        public ITransportActionServer CreateActionServer(string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes,
            TransportQoS qos, TransportActionServerHandlers handlers)
        {
            var f = ActionServerFactory;
            if (f != null) return f(name, actionTypeName, roleTypeHashes, qos, handlers);
            throw TransportException.UnsupportedFeature("MockTransportSession action server");
        }

        public ITransportActionClient CreateActionClient(string name, string actionTypeName, ActionRoleTypeHashes roleTypeHashes,
            TransportQoS qos)
        {
            var f = ActionClientFactory;
            if (f != null) return f(name, actionTypeName, roleTypeHashes, qos);
            throw TransportException.UnsupportedFeature("MockTransportSession action client");
        }

        public void InstallEchoServiceTransport()
        {
            lock (_lock) _serviceMode = ServiceMode.Echo;
        }

        public void InstallNeverRespondingServiceTransport()
        {
            lock (_lock) _serviceMode = ServiceMode.NeverResponds;
        }
    }

    internal sealed class MockServiceEndpoint : IEquatable<MockServiceEndpoint>
    {
        public bool IsServer { get; }
        public string ServiceTypeName { get; }
        public string? RequestTypeHash { get; }
        public string? ResponseTypeHash { get; }

        public MockServiceEndpoint(bool isServer, string serviceTypeName, string? requestTypeHash, string? responseTypeHash)
        {
            IsServer = isServer;
            ServiceTypeName = serviceTypeName;
            RequestTypeHash = requestTypeHash;
            ResponseTypeHash = responseTypeHash;
        }

        public bool Equals(MockServiceEndpoint? o) => o != null && IsServer == o.IsServer && ServiceTypeName == o.ServiceTypeName
            && RequestTypeHash == o.RequestTypeHash && ResponseTypeHash == o.ResponseTypeHash;

        public override bool Equals(object? obj) => Equals(obj as MockServiceEndpoint);
        public override int GetHashCode() => ServiceTypeName.GetHashCode();
        public override string ToString() => $"{(IsServer ? "server" : "client")} {ServiceTypeName} {RequestTypeHash} {ResponseTypeHash}";
    }

    internal sealed class MockTransportPublisher : ITransportPublisher
    {
        public string Topic { get; }
        public string TypeName { get; }
        public string? TypeHash { get; }
        public TransportQoS Qos { get; }

        private readonly object _lock = new object();
        private bool _closed;
        private readonly List<(byte[] Data, ulong Timestamp, long SequenceNumber)> _published = new List<(byte[], ulong, long)>();
        public Action<byte[], ulong>? DeliveryFanout { get; set; }

        public MockTransportPublisher(string topic, string typeName, string? typeHash, TransportQoS qos)
        {
            Topic = topic;
            TypeName = typeName;
            TypeHash = typeHash;
            Qos = qos;
        }

        public List<(byte[] Data, ulong Timestamp, long SequenceNumber)> PublishedPayloads
        {
            get { lock (_lock) return _published.ToList(); }
        }

        public bool IsActive { get { lock (_lock) return !_closed; } }

        private bool? _matched;
        public bool? Matched { get { lock (_lock) return _matched; } set { lock (_lock) _matched = value; } }
        public bool? MatchedSubscriptions => Matched;

        public void Publish(byte[] data, ulong timestamp, long sequenceNumber)
        {
            Action<byte[], ulong>? fanout;
            lock (_lock)
            {
                if (_closed) throw TransportException.PublisherClosed();
                _published.Add((data, timestamp, sequenceNumber));
                fanout = DeliveryFanout;
            }
            fanout?.Invoke(data, timestamp);
        }

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }

    internal sealed class MockTransportServiceServer : ITransportService
    {
        public string Name { get; }
        public Func<byte[], Task<byte[]>> Handler { get; }
        private readonly object _lock = new object();
        private bool _closed;

        public MockTransportServiceServer(string name, Func<byte[], Task<byte[]>> handler)
        {
            Name = name;
            Handler = handler;
        }

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }

    internal sealed class MockTransportServiceClient : ITransportClient
    {
        public enum Mode { Echo, NeverResponds }

        public string Name { get; }
        private readonly Mode _mode;
        private readonly Func<byte[], Task<byte[]>> _dispatch;
        private readonly object _lock = new object();
        private bool _closed;

        public MockTransportServiceClient(string name, Mode mode, Func<byte[], Task<byte[]>> dispatch)
        {
            Name = name;
            _mode = mode;
            _dispatch = dispatch;
        }

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_closed) throw TransportException.SessionClosed();
            }
            return Task.CompletedTask;
        }

        public async Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_closed) throw TransportException.SessionClosed();
            }
            if (_mode == Mode.Echo) return await _dispatch(requestCDR).ConfigureAwait(false);
            try
            {
                await Task.Delay(timeout, cancellationToken).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                throw TransportException.RequestCancelled();
            }
            throw TransportException.RequestTimeout(timeout);
        }

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }

    internal sealed class MockTransportSubscriber : ITransportSubscriber
    {
        public string Topic { get; }
        public string TypeName { get; }
        public string? TypeHash { get; }
        public TransportQoS Qos { get; }
        public Action<byte[], ulong> Handler { get; }
        private readonly object _lock = new object();
        private bool _closed;

        public MockTransportSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler)
        {
            Topic = topic;
            TypeName = typeName;
            TypeHash = typeHash;
            Qos = qos;
            Handler = handler;
        }

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }
}
