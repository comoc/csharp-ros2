// Port of swift-ros2 Sources/SwiftROS2/Node.swift
// ROS 2 Node: creates publishers, subscriptions, services, and actions

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using RclInterfaces.Msg;

// The Create*Async methods do their work synchronously (as Swift's `async throws` ones do); they are
// `async` so a failure surfaces through the returned task.
#pragma warning disable CS1998

namespace CSharpROS2
{
    /// <summary>
    /// ROS 2 node: owns publishers, subscriptions, services, actions and parameters. Thread-safe.
    /// </summary>
    /// <example><code>
    /// var node = await ctx.CreateNodeAsync("sensor_node", "/ios");
    /// var pub = await node.CreatePublisherAsync&lt;Imu&gt;("imu");
    /// var sub = await node.CreateSubscriptionAsync&lt;Imu&gt;("imu", handler: msg => ...);
    /// </code></example>
    public sealed partial class Ros2Node : IDisposable, IAsyncDisposable
    {
        public string Name { get; }
        public string Namespace { get; }
        public string FullyQualifiedName { get; }

        internal Ros2Context Context { get; }
        private readonly ITransportSession _session;

        private readonly List<INodeEntity> _entities = new List<INodeEntity>();
        private readonly object _lock = new object();

        internal ParameterStore ParameterStore { get; } = new ParameterStore();
        private Ros2Publisher<ParameterEvent>? _parameterEventPublisher;
        private Task<Ros2Publisher<ParameterEvent>>? _parameterEventPublisherTask;

        internal Ros2Node(string name, string @namespace, Ros2Context context, ITransportSession session)
        {
            Name = name;
            Namespace = @namespace;
            FullyQualifiedName = @namespace.EndsWith("/", StringComparison.Ordinal) ? $"{@namespace}{name}" : $"{@namespace}/{name}";
            Context = context;
            _session = session;
        }

        // MARK: - Publisher

        /// <summary>Create a publisher for a message type. <paramref name="qos"/> null: <see cref="QosProfile.SensorData"/>.</summary>
        public async Task<Ros2Publisher<M>> CreatePublisherAsync<M>(string topic, QosProfile? qos = null)
            where M : IRos2Message, new()
        {
            qos ??= QosProfile.SensorData;
            var fullTopic = BuildFullTopic(topic);
            var typeInfo = Ros2Type<M>.GetTypeInfo(Context.Distro);
            var transportQoS = qos.ToTransportQoS();
            var effectiveTypeHash = Context.Distro.SupportsTypeHash() ? typeInfo.TypeHash : null;

            ITransportPublisher transportPub = _session is INodeScopedSession scoped
                ? scoped.CreatePublisher(fullTopic, typeInfo.TypeName, effectiveTypeHash, transportQoS, Name, Namespace)
                : _session.CreatePublisher(fullTopic, typeInfo.TypeName, effectiveTypeHash, transportQoS);

            var publisher = new Ros2Publisher<M>(transportPub, Context.Distro);
            Append(publisher);
            return publisher;
        }

        // MARK: - Subscription

        /// <summary>
        /// Create a subscription for a message type.
        /// </summary>
        /// <param name="topic">Relative or absolute topic name.</param>
        /// <param name="qos">Null: <see cref="QosProfile.SensorData"/>.</param>
        /// <param name="delivery">
        /// <see cref="SubscriptionDelivery.Stream"/> (every message, also into <see cref="Ros2Subscription{M}.Messages"/>)
        /// or <see cref="SubscriptionDelivery.LatestOnly"/> (newest message only, handler on the subscription's worker).
        /// </param>
        /// <param name="handler">
        /// Optional handler, attached before the transport subscriber exists, so no message is missed between
        /// creation and attachment (including a transient-local sample replayed during creation).
        /// <see cref="Ros2Subscription{M}.OnMessage"/> replaces it.
        /// </param>
        /// <param name="callbackContext">
        /// Optional <see cref="SynchronizationContext"/> the handler calls are posted to (e.g. the WPF UI
        /// thread's <c>SynchronizationContext.Current</c>). Null: transport thread / delivery worker.
        /// </param>
        public async Task<Ros2Subscription<M>> CreateSubscriptionAsync<M>(string topic, QosProfile? qos = null,
            SubscriptionDelivery delivery = SubscriptionDelivery.Stream, Action<M>? handler = null,
            SynchronizationContext? callbackContext = null)
            where M : IRos2Message, new()
        {
            qos ??= QosProfile.SensorData;
            var fullTopic = BuildFullTopic(topic);
            var typeInfo = Ros2Type<M>.GetTypeInfo(Context.Distro);
            var transportQoS = qos.ToTransportQoS();
            if (delivery == SubscriptionDelivery.LatestOnly)
            {
                // The mailbox keeps one message, so the reader needs only one. History depth is not a
                // matching policy; reliability and durability pass through.
                transportQoS = new TransportQoS(transportQoS.Reliability, transportQoS.Durability, TransportHistory.KeepLast(1));
            }
            var effectiveTypeHash = Context.Distro.SupportsTypeHash() ? typeInfo.TypeHash : null;

            var subscription = new Ros2Subscription<M>(fullTopic, delivery, handler, Context.Distro,
                callbackContext: callbackContext);

            var target = new StrongReference<Ros2Subscription<M>>(subscription);
            Action<byte[], ulong> transportHandler = (data, _) =>
            {
                if (target.TryGetTarget(out var s)) s.ReceivePayload(data);
            };

            ITransportSubscriber transportSub = _session is INodeScopedSession scoped
                ? scoped.CreateSubscriber(fullTopic, typeInfo.TypeName, effectiveTypeHash, transportQoS, Name, Namespace,
                    transportHandler)
                : _session.CreateSubscriber(fullTopic, typeInfo.TypeName, effectiveTypeHash, transportQoS, transportHandler);

            subscription.SetTransportSubscriber(transportSub);
            Append(subscription);
            return subscription;
        }

        // MARK: - Service

        /// <summary>
        /// Create a service server. The handler receives a typed request and returns a typed response.
        /// Throwing from the handler surfaces to the caller as <see cref="ServiceErrorKind.HandlerFailed"/>
        /// (Zenoh) or as a dropped reply (DDS).
        /// </summary>
        /// <example><code>
        /// await node.CreateServiceAsync(AddTwoInts.Descriptor, "add_two_ints",
        ///     async req => new AddTwoInts_Response { Sum = req.A + req.B });
        /// </code></example>
        public async Task<Ros2Service<TRequest, TResponse>> CreateServiceAsync<TRequest, TResponse>(
            IRos2ServiceType<TRequest, TResponse> serviceType, string name, Func<TRequest, Task<TResponse>> handler,
            QosProfile? qos = null)
            where TRequest : ICdrSerializable, new()
            where TResponse : ICdrSerializable, new()
        {
            qos ??= QosProfile.ServicesDefault;
            var fullName = BuildFullTopic(name);
            var distro = Context.Distro;
            var typeInfo = serviceType.GetTypeInfo(distro);
            var transportQoS = qos.ToTransportQoS();
            bool supportsHash = distro.SupportsTypeHash();
            var requestHash = supportsHash ? typeInfo.RequestTypeHash : null;
            var responseHash = supportsHash ? typeInfo.ResponseTypeHash : null;
            var serviceHash = supportsHash ? typeInfo.ServiceTypeHash : null;

            // Wrap the typed user handler in a CDR-bytes handler the transport can call.
            Func<byte[], Task<byte[]>> cdrHandler = async reqData =>
            {
                CdrDecoder decoder;
                try
                {
                    decoder = new CdrDecoder(reqData, distro);
                }
                catch (Exception e)
                {
                    throw ServiceException.RequestDecodingFailed(e.Message);
                }
                var typedRequest = new TRequest();
                try
                {
                    typedRequest.Decode(decoder);
                }
                catch (Exception e)
                {
                    throw ServiceException.RequestDecodingFailed(e.Message);
                }
                var typedResponse = await handler(typedRequest).ConfigureAwait(false);
                var encoder = new CdrEncoder(distro);
                encoder.WriteEncapsulationHeader();
                try
                {
                    typedResponse.Encode(encoder);
                }
                catch (Exception e)
                {
                    throw ServiceException.ResponseEncodingFailed(e.Message);
                }
                return encoder.ToArray();
            };

            ITransportService transportSvc = _session is INodeScopedSession scoped
                ? scoped.CreateServiceServer(fullName, typeInfo.ServiceName, requestHash, responseHash, serviceHash,
                    transportQoS, Name, Namespace, cdrHandler)
                : _session.CreateServiceServer(fullName, typeInfo.ServiceName, requestHash, responseHash, transportQoS,
                    cdrHandler);

            var service = new Ros2Service<TRequest, TResponse>(transportSvc);
            Append(service);
            return service;
        }

        /// <summary>Create a service server with a synchronous handler.</summary>
        public Task<Ros2Service<TRequest, TResponse>> CreateServiceAsync<TRequest, TResponse>(
            IRos2ServiceType<TRequest, TResponse> serviceType, string name, Func<TRequest, TResponse> handler,
            QosProfile? qos = null)
            where TRequest : ICdrSerializable, new()
            where TResponse : ICdrSerializable, new() =>
            CreateServiceAsync(serviceType, name, req => Task.FromResult(handler(req)), qos);

        /// <summary>Create a service client. <paramref name="qos"/> null: <see cref="QosProfile.ServicesDefault"/>.</summary>
        public async Task<Ros2Client<TRequest, TResponse>> CreateClientAsync<TRequest, TResponse>(
            IRos2ServiceType<TRequest, TResponse> serviceType, string name, QosProfile? qos = null)
            where TRequest : ICdrSerializable, new()
            where TResponse : ICdrSerializable, new()
        {
            qos ??= QosProfile.ServicesDefault;
            var fullName = BuildFullTopic(name);
            var typeInfo = serviceType.GetTypeInfo(Context.Distro);
            var transportQoS = qos.ToTransportQoS();
            bool supportsHash = Context.Distro.SupportsTypeHash();
            var requestHash = supportsHash ? typeInfo.RequestTypeHash : null;
            var responseHash = supportsHash ? typeInfo.ResponseTypeHash : null;
            var serviceHash = supportsHash ? typeInfo.ServiceTypeHash : null;

            ITransportClient transportClient = _session is INodeScopedSession scoped
                ? scoped.CreateServiceClient(fullName, typeInfo.ServiceName, requestHash, responseHash, serviceHash,
                    transportQoS, Name, Namespace)
                : _session.CreateServiceClient(fullName, typeInfo.ServiceName, requestHash, responseHash, transportQoS);

            var client = new Ros2Client<TRequest, TResponse>(transportClient, Context.Distro);
            Append(client);
            return client;
        }

        // MARK: - Action

        /// <summary>Create an action server. <paramref name="qos"/> null: <see cref="QosProfile.ActionDefault"/>.</summary>
        public async Task<Ros2ActionServer<TGoal, TResult, TFeedback>> CreateActionServerAsync<TGoal, TResult, TFeedback>(
            IRos2ActionType<TGoal, TResult, TFeedback> actionType, string name,
            IActionServerHandler<TGoal, TResult, TFeedback> handler, QosProfile? qos = null)
            where TGoal : ICdrSerializable, new()
            where TResult : ICdrSerializable, new()
            where TFeedback : ICdrSerializable, new()
        {
            qos ??= QosProfile.ActionDefault;
            var fullName = BuildFullTopic(name);
            var typeInfo = actionType.GetTypeInfo(Context.Distro);
            var transportQoS = qos.ToTransportQoS();
            var hashes = RoleTypeHashes(typeInfo);

            // Set once the server exists; the handlers reach the server through it (strong: see StrongReference).
            var serverHolder = new StrongReference<Ros2ActionServer<TGoal, TResult, TFeedback>?>(null);
            var handlers = Ros2ActionServer<TGoal, TResult, TFeedback>.MakeHandlers(Context.Distro,
                () => serverHolder.TryGetTarget(out var s) ? s : null);

            ITransportActionServer transportServer = _session is INodeScopedSession scoped
                ? scoped.CreateActionServer(fullName, typeInfo.ActionName, hashes, transportQoS, Name, Namespace, handlers)
                : _session.CreateActionServer(fullName, typeInfo.ActionName, hashes, transportQoS, handlers);

            var server = new Ros2ActionServer<TGoal, TResult, TFeedback>(transportServer, handler, Context.Distro);
            serverHolder.SetTarget(server);
            Append(server);
            return server;
        }

        /// <summary>Create an action client. <paramref name="qos"/> null: <see cref="QosProfile.ActionDefault"/>.</summary>
        public async Task<Ros2ActionClient<TGoal, TResult, TFeedback>> CreateActionClientAsync<TGoal, TResult, TFeedback>(
            IRos2ActionType<TGoal, TResult, TFeedback> actionType, string name, QosProfile? qos = null)
            where TGoal : ICdrSerializable, new()
            where TResult : ICdrSerializable, new()
            where TFeedback : ICdrSerializable, new()
        {
            qos ??= QosProfile.ActionDefault;
            var fullName = BuildFullTopic(name);
            var typeInfo = actionType.GetTypeInfo(Context.Distro);
            var transportQoS = qos.ToTransportQoS();
            var hashes = RoleTypeHashes(typeInfo);

            ITransportActionClient transportClient = _session is INodeScopedSession scoped
                ? scoped.CreateActionClient(fullName, typeInfo.ActionName, hashes, transportQoS, Name, Namespace)
                : _session.CreateActionClient(fullName, typeInfo.ActionName, hashes, transportQoS);

            var client = new Ros2ActionClient<TGoal, TResult, TFeedback>(transportClient, Context.Distro);
            Append(client);
            return client;
        }

        // MARK: - Lifecycle

        /// <summary>
        /// Destroy this node: closes its publishers, subscriptions, services, clients, action servers and
        /// action clients, then unregisters the node, and completes once all of that is done. The closes run
        /// on the context's serial teardown thread (see <see cref="Ros2Context.ShutdownAsync"/>).
        /// </summary>
        public Task DestroyAsync() => Context.TeardownQueue.RunAsync(CloseEntitiesAndUnregister);

        /// <summary>Blocking <see cref="DestroyAsync"/>.</summary>
        public void Dispose() => Context.TeardownQueue.Run(CloseEntitiesAndUnregister);

        /// <summary>Same as <see cref="DestroyAsync"/>.</summary>
        public ValueTask DisposeAsync() => new ValueTask(DestroyAsync());

        /// <summary>
        /// Closes every entity of the node, then unregisters it. Blocking; only called on the context's
        /// teardown queue.
        /// </summary>
        internal void CloseEntitiesAndUnregister()
        {
            Context.TeardownQueue.AssertOnQueue();
            // Kind by kind (publishers, subscriptions, services, clients, action servers, action clients),
            // each kind in creation order.
            var taken = TakeAllEntities();
            foreach (NodeEntityKind kind in Enum.GetValues(typeof(NodeEntityKind)))
            {
                foreach (var entity in taken.Where(e => e.NodeEntityKind == kind))
                {
                    try
                    {
                        entity.CloseEntity();
                    }
                    catch
                    {
                        // Swift `try?`.
                    }
                }
            }
            _session.UnregisterNode(Name, Namespace);
        }

        private void Append(INodeEntity entity)
        {
            lock (_lock) _entities.Add(entity);
        }

        private List<INodeEntity> TakeAllEntities()
        {
            lock (_lock)
            {
                var taken = new List<INodeEntity>(_entities);
                _entities.Clear();
                return taken;
            }
        }

        // MARK: - Helpers

        /// <summary>
        /// The per-role type hashes of an action: the ones <paramref name="typeInfo"/> carries and the fixed
        /// <c>action_msgs</c> ones, or none on a distribution without type hashes.
        /// </summary>
        private ActionRoleTypeHashes RoleTypeHashes(Ros2ActionTypeInfo typeInfo)
        {
            bool h = Context.Distro.SupportsTypeHash();
            var cancel = ActionMsgs.Srv.CancelGoal.TypeInfo;
            return new ActionRoleTypeHashes(
                sendGoalRequest: h ? typeInfo.SendGoalRequestTypeHash : null,
                sendGoalResponse: h ? typeInfo.SendGoalResponseTypeHash : null,
                cancelGoalRequest: h ? cancel.RequestTypeHash : null,
                cancelGoalResponse: h ? cancel.ResponseTypeHash : null,
                getResultRequest: h ? typeInfo.GetResultRequestTypeHash : null,
                getResultResponse: h ? typeInfo.GetResultResponseTypeHash : null,
                feedbackMessage: h ? typeInfo.FeedbackMessageTypeHash : null,
                statusArray: h ? ActionMsgs.Msg.GoalStatusArray.TypeInfo.TypeHash : null,
                sendGoalService: h ? typeInfo.SendGoalServiceTypeHash : null,
                cancelGoalService: h ? cancel.ServiceTypeHash : null,
                getResultService: h ? typeInfo.GetResultServiceTypeHash : null);
        }

        private string BuildFullTopic(string topic)
        {
            if (topic.StartsWith("/", StringComparison.Ordinal)) return topic;
            var ns = Namespace.EndsWith("/", StringComparison.Ordinal) ? Namespace : Namespace + "/";
            return ns + topic;
        }

        // MARK: - Parameter events

        /// <summary>
        /// Installs the per-node emitter so the store's declare / set / undeclare operations route the
        /// resulting <c>ParameterEvent</c> out the <c>/parameter_events</c> topic. Called from
        /// <see cref="StartParameterServicesAsync"/> so both start paths leave the node in the same state.
        /// </summary>
        internal void InstallParameterEventEmitter()
        {
            var fqn = FullyQualifiedName;
            var target = new StrongReference<Ros2Node>(this);
            ParameterStore.SetEventEmitter(evt =>
            {
                if (!target.TryGetTarget(out var self)) return;
                evt.Node = fqn;
                _ = Task.Run(() => self.DispatchParameterEventAsync(evt));
            });
        }

        /// <summary>Lazily creates the <c>/parameter_events</c> publisher on first emission and forwards the event.</summary>
        private async Task DispatchParameterEventAsync(ParameterEvent evt)
        {
            try
            {
                var pub = await EnsureParameterEventPublisherAsync().ConfigureAwait(false);
                pub.Publish(evt);
            }
            catch
            {
                // Silent drop: emitting a parameter event must never throw out of a parameter mutation.
            }
        }

        /// <summary>Single-flight publisher creation: concurrent callers share the same in-flight task.</summary>
        private async Task<Ros2Publisher<ParameterEvent>> EnsureParameterEventPublisherAsync()
        {
            Task<Ros2Publisher<ParameterEvent>> task;
            lock (_lock)
            {
                if (_parameterEventPublisher != null) return _parameterEventPublisher;
                if (_parameterEventPublisherTask == null)
                {
                    _parameterEventPublisherTask = CreatePublisherAsync<ParameterEvent>("/parameter_events",
                        QosProfile.ParameterEvents);
                }
                task = _parameterEventPublisherTask;
            }

            try
            {
                var pub = await task.ConfigureAwait(false);
                lock (_lock)
                {
                    _parameterEventPublisher = pub;
                    _parameterEventPublisherTask = null;
                }
                return pub;
            }
            catch
            {
                lock (_lock) _parameterEventPublisherTask = null;
                throw;
            }
        }
    }
}
