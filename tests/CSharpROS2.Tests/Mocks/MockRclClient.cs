// Port of swift-ros2 Tests/SwiftROS2TransportTests/Mocks/MockRclClient.swift

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Mocks
{
    internal sealed class MockRclNode : IRclNodeHandle
    {
        public string Name { get; }
        public string Namespace { get; }

        public MockRclNode(string name, string @namespace)
        {
            Name = name;
            Namespace = @namespace;
        }
    }

    internal sealed class MockRclPublisher : IRclPublisherHandle
    {
        public IRclNodeHandle Node { get; }
        public string Topic { get; }
        public string TypeName { get; }
        private readonly object _lock = new object();
        private bool _closed;

        public MockRclPublisher(IRclNodeHandle node, string topic, string typeName)
        {
            Node = node;
            Topic = topic;
            TypeName = typeName;
        }

        public bool IsActive
        {
            get { lock (_lock) return !_closed; }
        }

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }

    internal sealed class MockRclSubscription : IRclSubscriptionHandle
    {
        public IRclNodeHandle Node { get; }
        public string Topic { get; }
        public string TypeName { get; }
        public string? TypeHash { get; }
        public TransportQoS Qos { get; }
        private readonly Action<byte[], ulong> _handler;
        private readonly object _lock = new object();
        private bool _destroyed;

        public MockRclSubscription(IRclNodeHandle node, string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler)
        {
            Node = node;
            Topic = topic;
            TypeName = typeName;
            TypeHash = typeHash;
            Qos = qos;
            _handler = handler;
        }

        public bool IsActive
        {
            get { lock (_lock) return !_destroyed; }
        }

        public void MarkDestroyed()
        {
            lock (_lock) _destroyed = true;
        }

        /// <summary>Test hook: simulate the wait thread delivering one taken message.</summary>
        public void Fire(byte[] data, ulong timestamp) => _handler(data, timestamp);
    }

    internal sealed class MockRclService : IRclServiceHandle
    {
        public IRclNodeHandle Node { get; }
        public string ServiceName { get; }
        public string SrvTypeName { get; }
        public TransportQoS Qos { get; }
        private readonly Action<byte[], byte[]> _onRequest;
        private readonly object _lock = new object();
        private bool _destroyed;
        private readonly List<(byte[] RequestId, byte[] Data)> _responsesSent = new List<(byte[], byte[])>();

        public MockRclService(IRclNodeHandle node, string serviceName, string srvTypeName, TransportQoS qos,
            Action<byte[], byte[]> onRequest)
        {
            Node = node;
            ServiceName = serviceName;
            SrvTypeName = srvTypeName;
            Qos = qos;
            _onRequest = onRequest;
        }

        /// <summary>Responses recorded by MockRclClient.SendResponse, in send order.</summary>
        public List<(byte[] RequestId, byte[] Data)> ResponsesSent
        {
            get { lock (_lock) return _responsesSent.ToList(); }
        }

        public bool IsActive
        {
            get { lock (_lock) return !_destroyed; }
        }

        public void MarkDestroyed()
        {
            lock (_lock) _destroyed = true;
        }

        public void RecordResponse(byte[] requestId, byte[] data)
        {
            lock (_lock) _responsesSent.Add((requestId, data));
        }

        /// <summary>Test hook: simulate the wait thread delivering one taken request.</summary>
        public void Fire(byte[] data, byte[] requestId) => _onRequest(data, requestId);
    }

    internal sealed class MockRclServiceClient : IRclClientHandle
    {
        public IRclNodeHandle Node { get; }
        public string ServiceName { get; }
        public string SrvTypeName { get; }
        public TransportQoS Qos { get; }
        private readonly Action<long, byte[]> _onResponse;
        private readonly object _lock = new object();
        private bool _destroyed;
        private long _nextSeq;
        private readonly List<byte[]> _sentRequests = new List<byte[]>();

        public MockRclServiceClient(IRclNodeHandle node, string serviceName, string srvTypeName, TransportQoS qos,
            Action<long, byte[]> onResponse)
        {
            Node = node;
            ServiceName = serviceName;
            SrvTypeName = srvTypeName;
            Qos = qos;
            _onResponse = onResponse;
        }

        /// <summary>Requests recorded by SendRequest, in send order; index + 1 is the returned sequence number.</summary>
        public List<byte[]> SentRequests
        {
            get { lock (_lock) return _sentRequests.ToList(); }
        }

        public bool IsActive
        {
            get { lock (_lock) return !_destroyed; }
        }

        public void MarkDestroyed()
        {
            lock (_lock) _destroyed = true;
        }

        public long RecordRequest(byte[] data)
        {
            lock (_lock)
            {
                _nextSeq += 1;
                _sentRequests.Add(data);
                return _nextSeq;
            }
        }

        /// <summary>Test hook: simulate the wait thread delivering one taken response.</summary>
        public void Fire(long sequenceNumber, byte[] data) => _onResponse(sequenceNumber, data);
    }

    internal sealed class MockRclActionServer : IRclActionServerHandle
    {
        public IRclNodeHandle Node { get; }
        public string ActionName { get; }
        public string ActionTypeName { get; }
        public TransportQoS Qos { get; }
        private readonly RclActionServerCallbacks _callbacks;
        private readonly object _lock = new object();
        private bool _destroyed;
        private readonly List<(byte[] RequestId, byte[] Data)> _goalResponsesSent = new List<(byte[], byte[])>();
        private readonly List<(byte[] RequestId, byte[] Data)> _cancelResponsesSent = new List<(byte[], byte[])>();
        private readonly List<(byte[] RequestId, byte[] Data)> _resultResponsesSent = new List<(byte[], byte[])>();
        private readonly List<byte[]> _feedbackPublished = new List<byte[]>();
        private int _statusPublishCount;
        private readonly List<(byte[] GoalId, int StampSec, uint StampNanosec)> _acceptedGoals =
            new List<(byte[], int, uint)>();
        private readonly List<(byte[] GoalId, RclGoalEvent Event)> _goalStateUpdates = new List<(byte[], RclGoalEvent)>();
        private int _notifyGoalDoneCount;

        public MockRclActionServer(IRclNodeHandle node, string actionName, string actionTypeName, TransportQoS qos,
            RclActionServerCallbacks callbacks)
        {
            Node = node;
            ActionName = actionName;
            ActionTypeName = actionTypeName;
            Qos = qos;
            _callbacks = callbacks;
        }

        public List<(byte[] RequestId, byte[] Data)> GoalResponsesSent { get { lock (_lock) return _goalResponsesSent.ToList(); } }
        public List<(byte[] RequestId, byte[] Data)> CancelResponsesSent { get { lock (_lock) return _cancelResponsesSent.ToList(); } }
        public List<(byte[] RequestId, byte[] Data)> ResultResponsesSent { get { lock (_lock) return _resultResponsesSent.ToList(); } }
        public List<byte[]> FeedbackPublished { get { lock (_lock) return _feedbackPublished.ToList(); } }
        public int StatusPublishCount { get { lock (_lock) return _statusPublishCount; } }
        public List<(byte[] GoalId, int StampSec, uint StampNanosec)> AcceptedGoals { get { lock (_lock) return _acceptedGoals.ToList(); } }
        public List<(byte[] GoalId, RclGoalEvent Event)> GoalStateUpdates { get { lock (_lock) return _goalStateUpdates.ToList(); } }
        public int NotifyGoalDoneCount { get { lock (_lock) return _notifyGoalDoneCount; } }

        public bool IsActive
        {
            get { lock (_lock) return !_destroyed; }
        }

        public void MarkDestroyed()
        {
            lock (_lock) _destroyed = true;
        }

        public void RecordGoalResponse(byte[] requestId, byte[] data) { lock (_lock) _goalResponsesSent.Add((requestId, data)); }
        public void RecordCancelResponse(byte[] requestId, byte[] data) { lock (_lock) _cancelResponsesSent.Add((requestId, data)); }
        public void RecordResultResponse(byte[] requestId, byte[] data) { lock (_lock) _resultResponsesSent.Add((requestId, data)); }
        public void RecordFeedback(byte[] data) { lock (_lock) _feedbackPublished.Add(data); }
        public void RecordStatusPublish() { lock (_lock) _statusPublishCount += 1; }
        public void RecordAccept(byte[] goalId, int stampSec, uint stampNanosec) { lock (_lock) _acceptedGoals.Add((goalId, stampSec, stampNanosec)); }
        public void RecordGoalStateUpdate(byte[] goalId, RclGoalEvent ev) { lock (_lock) _goalStateUpdates.Add((goalId, ev)); }
        public void RecordNotifyGoalDone() { lock (_lock) _notifyGoalDoneCount += 1; }

        /// <summary>Test hooks: simulate the wait thread delivering one taken request.</summary>
        public void FireGoalRequest(byte[] data, byte[] requestId) => _callbacks.OnGoalRequest(data, requestId);
        public void FireCancelRequest(byte[] data, byte[] requestId) => _callbacks.OnCancelRequest(data, requestId);
        public void FireResultRequest(byte[] data, byte[] requestId) => _callbacks.OnResultRequest(data, requestId);
    }

    internal sealed class MockRclActionClient : IRclActionClientHandle
    {
        public IRclNodeHandle Node { get; }
        public string ActionName { get; }
        public string ActionTypeName { get; }
        public TransportQoS Qos { get; }
        private readonly RclActionClientCallbacks _callbacks;
        private readonly object _lock = new object();
        private bool _destroyed;
        private long _nextSeq;
        private readonly List<(long Seq, byte[] Data)> _goalRequestsSent = new List<(long, byte[])>();
        private readonly List<(long Seq, byte[] Data)> _cancelRequestsSent = new List<(long, byte[])>();
        private readonly List<(long Seq, byte[] Data)> _resultRequestsSent = new List<(long, byte[])>();

        public MockRclActionClient(IRclNodeHandle node, string actionName, string actionTypeName, TransportQoS qos,
            RclActionClientCallbacks callbacks)
        {
            Node = node;
            ActionName = actionName;
            ActionTypeName = actionTypeName;
            Qos = qos;
            _callbacks = callbacks;
        }

        public List<(long Seq, byte[] Data)> GoalRequestsSent { get { lock (_lock) return _goalRequestsSent.ToList(); } }
        public List<(long Seq, byte[] Data)> CancelRequestsSent { get { lock (_lock) return _cancelRequestsSent.ToList(); } }
        public List<(long Seq, byte[] Data)> ResultRequestsSent { get { lock (_lock) return _resultRequestsSent.ToList(); } }

        public bool IsActive
        {
            get { lock (_lock) return !_destroyed; }
        }

        public void MarkDestroyed()
        {
            lock (_lock) _destroyed = true;
        }

        private long Record(List<(long, byte[])> list, byte[] data)
        {
            lock (_lock)
            {
                _nextSeq += 1;
                list.Add((_nextSeq, data));
                return _nextSeq;
            }
        }

        public long RecordGoalRequest(byte[] data) => Record(_goalRequestsSent, data);
        public long RecordCancelRequest(byte[] data) => Record(_cancelRequestsSent, data);
        public long RecordResultRequest(byte[] data) => Record(_resultRequestsSent, data);

        /// <summary>Test hooks: simulate the wait thread delivering one taken message.</summary>
        public void FireGoalResponse(long sequenceNumber, byte[] data) => _callbacks.OnGoalResponse(sequenceNumber, data);
        public void FireCancelResponse(long sequenceNumber, byte[] data) => _callbacks.OnCancelResponse(sequenceNumber, data);
        public void FireResultResponse(long sequenceNumber, byte[] data) => _callbacks.OnResultResponse(sequenceNumber, data);
        public void FireFeedback(byte[] data) => _callbacks.OnFeedback(data);
        public void FireStatus(IReadOnlyList<RclGoalStatusRecord> records) => _callbacks.OnStatus(records);
    }

    internal sealed class MockRclClient : IRclClient
    {
        private readonly object _lock = new object();

        private T Sync<T>(Func<T> b)
        {
            lock (_lock) return b();
        }

        private void Sync(Action b)
        {
            lock (_lock) b();
        }

        public bool IsAvailable { get; set; } = true;

        private bool _contextCreated;
        private bool _contextDestroyed;
        private int _lastDomainId = -1;
        private TransportType? _lastTransportType;
        private IReadOnlyList<string> _lastUnicastPeerAddresses = Array.Empty<string>();
        private string? _lastNetworkInterface;
        private bool _zenohLocatorRecorded;
        private string? _recordedZenohLocator;
        private readonly List<(string Name, string Namespace)> _nodesCreated = new List<(string, string)>();
        private readonly List<MockRclNode> _nodeHandles = new List<MockRclNode>();
        private readonly List<(string Name, string Namespace)> _nodesDestroyed = new List<(string, string)>();
        private readonly List<(string Topic, string TypeName)> _publishersCreated = new List<(string, string)>();
        private readonly List<MockRclPublisher> _publisherHandles = new List<MockRclPublisher>();
        private readonly List<byte[]> _publishedPayloads = new List<byte[]>();
        private readonly List<MockRclSubscription> _subscriptionsCreated = new List<MockRclSubscription>();
        private readonly List<(string Topic, string TypeName)> _subscriptionsDestroyed = new List<(string, string)>();
        private readonly List<MockRclService> _servicesCreated = new List<MockRclService>();
        private readonly List<(string ServiceName, string SrvTypeName)> _servicesDestroyed = new List<(string, string)>();
        private readonly List<MockRclServiceClient> _serviceClientsCreated = new List<MockRclServiceClient>();
        private readonly List<(string ServiceName, string SrvTypeName)> _serviceClientsDestroyed = new List<(string, string)>();
        private readonly List<MockRclActionServer> _actionServersCreated = new List<MockRclActionServer>();
        private readonly List<(string ActionName, string ActionTypeName)> _actionServersDestroyed = new List<(string, string)>();
        private readonly List<MockRclActionClient> _actionClientsCreated = new List<MockRclActionClient>();
        private readonly List<(string ActionName, string ActionTypeName)> _actionClientsDestroyed = new List<(string, string)>();
        private readonly List<string> _teardownEvents = new List<string>();
        private readonly List<MockRclNode> _graphQueryNodes = new List<MockRclNode>();
        private readonly Dictionary<string, int?> _matchedCountsByTopic = new Dictionary<string, int?>();

        public bool ContextCreated => Sync(() => _contextCreated);
        public bool ContextDestroyed => Sync(() => _contextDestroyed);
        public int LastDomainId => Sync(() => _lastDomainId);
        public TransportType? LastTransportType => Sync(() => _lastTransportType);
        public IReadOnlyList<string> LastUnicastPeerAddresses => Sync(() => _lastUnicastPeerAddresses);
        public string? LastNetworkInterface => Sync(() => _lastNetworkInterface);

        /// <summary>
        /// The zenoh router locator passed to CreateContext. Swift's <c>String??</c> is split into
        /// <see cref="ZenohLocatorRecorded"/> (called at all) and this value.
        /// </summary>
        public string? RecordedZenohLocator => Sync(() => _recordedZenohLocator);
        public bool ZenohLocatorRecorded => Sync(() => _zenohLocatorRecorded);

        public List<(string Name, string Namespace)> NodesCreated => Sync(() => _nodesCreated.ToList());
        /// <summary>Handles returned by CreateNode, in creation order.</summary>
        public List<MockRclNode> NodeHandles => Sync(() => _nodeHandles.ToList());
        public List<(string Name, string Namespace)> NodesDestroyed => Sync(() => _nodesDestroyed.ToList());
        public List<(string Topic, string TypeName)> PublishersCreated => Sync(() => _publishersCreated.ToList());
        public List<MockRclPublisher> PublisherHandles => Sync(() => _publisherHandles.ToList());
        public List<byte[]> PublishedPayloads => Sync(() => _publishedPayloads.ToList());
        public List<MockRclSubscription> SubscriptionsCreated => Sync(() => _subscriptionsCreated.ToList());
        public List<(string Topic, string TypeName)> SubscriptionsDestroyed => Sync(() => _subscriptionsDestroyed.ToList());
        public List<MockRclService> ServicesCreated => Sync(() => _servicesCreated.ToList());
        public List<(string ServiceName, string SrvTypeName)> ServicesDestroyed => Sync(() => _servicesDestroyed.ToList());
        public List<MockRclServiceClient> ServiceClientsCreated => Sync(() => _serviceClientsCreated.ToList());
        public List<(string ServiceName, string SrvTypeName)> ServiceClientsDestroyed => Sync(() => _serviceClientsDestroyed.ToList());
        public List<MockRclActionServer> ActionServersCreated => Sync(() => _actionServersCreated.ToList());
        public List<(string ActionName, string ActionTypeName)> ActionServersDestroyed => Sync(() => _actionServersDestroyed.ToList());
        public List<MockRclActionClient> ActionClientsCreated => Sync(() => _actionClientsCreated.ToList());
        public List<(string ActionName, string ActionTypeName)> ActionClientsDestroyed => Sync(() => _actionClientsDestroyed.ToList());
        /// <summary>Teardown order log: "subscription:&lt;topic&gt;" / "service:&lt;name&gt;" / "client:&lt;name&gt;" / "node:&lt;name&gt;" / "context".</summary>
        public List<string> TeardownEvents => Sync(() => _teardownEvents.ToList());
        /// <summary>The node of each GraphPublishers call, in call order.</summary>
        public List<MockRclNode> GraphQueryNodes => Sync(() => _graphQueryNodes.ToList());

        public TransportException? CreatePublisherShouldThrow { get; set; }
        public TransportException? CreateSubscriptionShouldThrow { get; set; }
        public TransportException? CreateServiceServerShouldThrow { get; set; }
        public TransportException? CreateActionServerShouldThrow { get; set; }
        public TransportException? SendRequestShouldThrow { get; set; }
        public TransportException? SendGoalRequestShouldThrow { get; set; }
        public TransportException? AcceptGoalShouldThrow { get; set; }
        /// <summary>Events for which UpdateGoalState throws.</summary>
        public HashSet<RclGoalEvent> UpdateGoalStateShouldThrowOn { get; set; } = new HashSet<RclGoalEvent>();
        public bool ServerAvailableValue { get; set; } = true;
        public bool ActionServerAvailableValue { get; set; } = true;
        /// <summary>Runs inside CreateSubscription before the handle is returned.</summary>
        public Action? OnCreateSubscription { get; set; }
        public Action? OnCreateServiceServer { get; set; }
        public Action? OnCreateServiceClient { get; set; }
        public Action? OnCreateActionServer { get; set; }
        public Action? OnCreateActionClient { get; set; }
        /// <summary>Fires after a goal request is recorded, with its sequence number.</summary>
        public Action<long, byte[]>? OnSendGoalRequest { get; set; }
        /// <summary>Runs inside AcceptGoal before the accept is recorded.</summary>
        public Action? OnAcceptGoal { get; set; }
        public TransportException? CreateNodeShouldThrow { get; set; }
        /// <summary>What GraphPublishers returns.</summary>
        public List<RclGraphPublisherRecord> GraphRecords { get; set; } = new List<RclGraphPublisherRecord>();
        /// <summary>Thrown by GraphPublishers instead of returning GraphRecords.</summary>
        public Exception? GraphPublishersShouldThrow { get; set; }
        /// <summary>Runs inside GraphPublishers before it returns.</summary>
        public Action? OnGraphPublishers { get; set; }

        public void CreateContext(int domainId, TransportType transportType, IReadOnlyList<string> unicastPeerAddresses,
            string? networkInterface, string? zenohRouterLocator)
        {
            Sync(() =>
            {
                _contextCreated = true;
                _lastDomainId = domainId;
                _lastTransportType = transportType;
                _lastUnicastPeerAddresses = unicastPeerAddresses;
                _lastNetworkInterface = networkInterface;
                _zenohLocatorRecorded = true;
                _recordedZenohLocator = zenohRouterLocator;
            });
        }

        public void DestroyContext()
        {
            Sync(() =>
            {
                _contextDestroyed = true;
                _teardownEvents.Add("context");
            });
        }

        public IRclNodeHandle CreateNode(string name, string @namespace)
        {
            var e = Sync(() => CreateNodeShouldThrow);
            if (e != null) throw e;
            var node = new MockRclNode(name, @namespace);
            Sync(() =>
            {
                _nodesCreated.Add((name, @namespace));
                _nodeHandles.Add(node);
            });
            return node;
        }

        public void DestroyNode(IRclNodeHandle node)
        {
            if (!(node is MockRclNode n)) return;
            Sync(() =>
            {
                _nodesDestroyed.Add((n.Name, n.Namespace));
                _teardownEvents.Add($"node:{n.Name}");
            });
        }

        public IRclPublisherHandle CreatePublisher(IRclNodeHandle node, string typeName, string? typeHash, string topic,
            TransportQoS qos)
        {
            if (CreatePublisherShouldThrow != null) throw CreatePublisherShouldThrow;
            var pub = new MockRclPublisher(node, topic, typeName);
            Sync(() =>
            {
                _publishersCreated.Add((topic, typeName));
                _publisherHandles.Add(pub);
            });
            return pub;
        }

        public void PublishSerialized(IRclPublisherHandle publisher, byte[] data) => Sync(() => _publishedPayloads.Add(data));

        /// <summary>Sets what PublisherMatchedCount returns for publishers on <paramref name="topic"/>; null means unknown.</summary>
        public void SetPublisherMatchedCount(string topic, int? count) => Sync(() => _matchedCountsByTopic[topic] = count);

        public int? PublisherMatchedCount(IRclPublisherHandle publisher)
        {
            if (!(publisher is MockRclPublisher p)) return null;
            return Sync(() => _matchedCountsByTopic.TryGetValue(p.Topic, out var c) ? c : null);
        }

        public IRclSubscriptionHandle CreateSubscription(IRclNodeHandle node, string typeName, string? typeHash, string topic,
            TransportQoS qos, Action<byte[], ulong> handler)
        {
            if (CreateSubscriptionShouldThrow != null) throw CreateSubscriptionShouldThrow;
            OnCreateSubscription?.Invoke();
            var sub = new MockRclSubscription(node, topic, typeName, typeHash, qos, handler);
            Sync(() => _subscriptionsCreated.Add(sub));
            return sub;
        }

        public void DestroySubscription(IRclSubscriptionHandle subscription)
        {
            if (!(subscription is MockRclSubscription s)) return;
            s.MarkDestroyed();
            Sync(() =>
            {
                _subscriptionsDestroyed.Add((s.Topic, s.TypeName));
                _teardownEvents.Add($"subscription:{s.Topic}");
            });
        }

        public IRclServiceHandle CreateServiceServer(IRclNodeHandle node, string srvTypeName, string serviceName,
            TransportQoS qos, Action<byte[], byte[]> onRequest)
        {
            if (CreateServiceServerShouldThrow != null) throw CreateServiceServerShouldThrow;
            OnCreateServiceServer?.Invoke();
            var service = new MockRclService(node, serviceName, srvTypeName, qos, onRequest);
            Sync(() => _servicesCreated.Add(service));
            return service;
        }

        public void SendResponse(IRclServiceHandle service, byte[] requestId, byte[] data)
        {
            if (!(service is MockRclService s)) return;
            if (!s.IsActive) throw TransportException.SessionClosed();
            s.RecordResponse(requestId, data);
        }

        public void DestroyServiceServer(IRclServiceHandle service)
        {
            if (!(service is MockRclService s)) return;
            s.MarkDestroyed();
            Sync(() =>
            {
                _servicesDestroyed.Add((s.ServiceName, s.SrvTypeName));
                _teardownEvents.Add($"service:{s.ServiceName}");
            });
        }

        public IRclClientHandle CreateServiceClient(IRclNodeHandle node, string srvTypeName, string serviceName,
            TransportQoS qos, Action<long, byte[]> onResponse)
        {
            OnCreateServiceClient?.Invoke();
            var serviceClient = new MockRclServiceClient(node, serviceName, srvTypeName, qos, onResponse);
            Sync(() => _serviceClientsCreated.Add(serviceClient));
            return serviceClient;
        }

        public long SendRequest(IRclClientHandle client, byte[] data)
        {
            if (SendRequestShouldThrow != null) throw SendRequestShouldThrow;
            if (!(client is MockRclServiceClient c)) throw TransportException.PublishFailed("invalid service client handle");
            if (!c.IsActive) throw TransportException.SessionClosed();
            return c.RecordRequest(data);
        }

        public bool ServerAvailable(IRclClientHandle client)
        {
            if (!(client is MockRclServiceClient c) || !c.IsActive) return false;
            return ServerAvailableValue;
        }

        public void DestroyServiceClient(IRclClientHandle client)
        {
            if (!(client is MockRclServiceClient c)) return;
            c.MarkDestroyed();
            Sync(() =>
            {
                _serviceClientsDestroyed.Add((c.ServiceName, c.SrvTypeName));
                _teardownEvents.Add($"client:{c.ServiceName}");
            });
        }

        // MARK: Actions

        public IRclActionServerHandle CreateActionServer(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionServerCallbacks callbacks)
        {
            if (CreateActionServerShouldThrow != null) throw CreateActionServerShouldThrow;
            OnCreateActionServer?.Invoke();
            var server = new MockRclActionServer(node, actionName, actionTypeName, qos, callbacks);
            Sync(() => _actionServersCreated.Add(server));
            return server;
        }

        private static MockRclActionServer ActiveServer(IRclActionServerHandle server, Func<TransportException> error)
        {
            if (server is MockRclActionServer s && s.IsActive) return s;
            throw error();
        }

        public void SendGoalResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            ActiveServer(server, TransportException.SessionClosed).RecordGoalResponse(requestId, data);

        public void SendCancelResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            ActiveServer(server, TransportException.SessionClosed).RecordCancelResponse(requestId, data);

        public void SendResultResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            ActiveServer(server, TransportException.SessionClosed).RecordResultResponse(requestId, data);

        public void PublishActionFeedback(IRclActionServerHandle server, byte[] data) =>
            ActiveServer(server, TransportException.PublisherClosed).RecordFeedback(data);

        public void PublishActionStatus(IRclActionServerHandle server) =>
            ActiveServer(server, TransportException.PublisherClosed).RecordStatusPublish();

        public void AcceptGoal(IRclActionServerHandle server, byte[] goalId, int stampSec, uint stampNanosec)
        {
            if (AcceptGoalShouldThrow != null) throw AcceptGoalShouldThrow;
            var s = ActiveServer(server, TransportException.SessionClosed);
            OnAcceptGoal?.Invoke();
            s.RecordAccept(goalId, stampSec, stampNanosec);
        }

        public void UpdateGoalState(IRclActionServerHandle server, byte[] goalId, RclGoalEvent @event)
        {
            if (UpdateGoalStateShouldThrowOn.Contains(@event))
                throw TransportException.PublishFailed($"updateGoalState({@event}) refused by test");
            ActiveServer(server, TransportException.SessionClosed).RecordGoalStateUpdate(goalId, @event);
        }

        public void NotifyGoalDone(IRclActionServerHandle server) =>
            ActiveServer(server, TransportException.SessionClosed).RecordNotifyGoalDone();

        public void DestroyActionServer(IRclActionServerHandle server)
        {
            if (!(server is MockRclActionServer s)) return;
            s.MarkDestroyed();
            Sync(() =>
            {
                _actionServersDestroyed.Add((s.ActionName, s.ActionTypeName));
                _teardownEvents.Add($"actionServer:{s.ActionName}");
            });
        }

        public IRclActionClientHandle CreateActionClient(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionClientCallbacks callbacks)
        {
            OnCreateActionClient?.Invoke();
            var actionClient = new MockRclActionClient(node, actionName, actionTypeName, qos, callbacks);
            Sync(() => _actionClientsCreated.Add(actionClient));
            return actionClient;
        }

        private static MockRclActionClient ActiveClient(IRclActionClientHandle client)
        {
            if (client is MockRclActionClient c && c.IsActive) return c;
            throw TransportException.SessionClosed();
        }

        public long SendGoalRequest(IRclActionClientHandle client, byte[] data)
        {
            if (SendGoalRequestShouldThrow != null) throw SendGoalRequestShouldThrow;
            var seq = ActiveClient(client).RecordGoalRequest(data);
            OnSendGoalRequest?.Invoke(seq, data);
            return seq;
        }

        public long SendCancelRequest(IRclActionClientHandle client, byte[] data) => ActiveClient(client).RecordCancelRequest(data);

        public long SendResultRequest(IRclActionClientHandle client, byte[] data) => ActiveClient(client).RecordResultRequest(data);

        public bool ActionServerAvailable(IRclActionClientHandle client)
        {
            if (!(client is MockRclActionClient c) || !c.IsActive) return false;
            return ActionServerAvailableValue;
        }

        public void DestroyActionClient(IRclActionClientHandle client)
        {
            if (!(client is MockRclActionClient c)) return;
            c.MarkDestroyed();
            Sync(() =>
            {
                _actionClientsDestroyed.Add((c.ActionName, c.ActionTypeName));
                _teardownEvents.Add($"actionClient:{c.ActionName}");
            });
        }

        public IReadOnlyList<RclGraphPublisherRecord> GraphPublishers(IRclNodeHandle node)
        {
            var hook = Sync(() =>
            {
                if (node is MockRclNode n) _graphQueryNodes.Add(n);
                return OnGraphPublishers;
            });
            hook?.Invoke();
            var (error, records) = Sync(() => (GraphPublishersShouldThrow, GraphRecords.ToList()));
            if (error != null) throw error;
            return records;
        }
    }
}

namespace CSharpROS2.Tests.Mocks
{
    /// <summary>Swift SwiftROS2TestSupport <c>eventually</c>: poll every 10 ms until the condition holds or the timeout passes.</summary>
    internal static class RclPolling
    {
        public static async System.Threading.Tasks.Task<bool> Eventually(Func<bool> condition, double timeoutSeconds = 10)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            while (true)
            {
                if (condition()) return true;
                if (sw.Elapsed >= TimeSpan.FromSeconds(timeoutSeconds)) return false;
                await System.Threading.Tasks.Task.Delay(10);
            }
        }
    }
}
