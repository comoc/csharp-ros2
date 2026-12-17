// Port of swift-ros2 Tests/SwiftROS2Tests/NodeLifecycleTests.swift, NodeRegistrationTests.swift and
// NodeServiceTests.swift.

using System;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using StdSrvs.Srv;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;
using StringMsg = StdMsgs.Msg.String;

namespace CSharpROS2.Tests.Api
{
    public class NodeLifecycleTests
    {
        private static async Task<(Ros2Context, MockTransportSession)> MakeContextWithEcho(MockTransportSession? session = null)
        {
            session ??= new MockTransportSession();
            // createNode auto-registers parameter services; an echo dispatcher lets that registration succeed.
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/mock:7447"), session);
            return (ctx, session);
        }

        // MARK: - Node creation

        [Fact]
        public async Task ContextWithInjectedSessionSkipsFactory()
        {
            var (ctx, session) = await MakeContextWithEcho();
            Assert.True(ctx.IsConnected);
            // The mock starts as already-connected, so Open should not be called.
            Assert.Empty(session.OpenedConfigs);
        }

        [Fact]
        public async Task ContextOpensSessionWhenNotConnected()
        {
            var session = new MockTransportSession { IsConnected = false };
            await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);
            Assert.Single(session.OpenedConfigs);
        }

        [Fact]
        public async Task ContextPassesItsDistroAsTheZenohWireMode()
        {
            var session = new MockTransportSession { IsConnected = false };
            await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session, Ros2Distro.Lyrical);
            Assert.Equal(Ros2Distro.Lyrical, session.OpenedConfigs.First().WireMode);
        }

        [Fact]
        public async Task ExplicitZenohWireModeWinsOverTheContextDistro()
        {
            var session = new MockTransportSession { IsConnected = false };
            await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447", wireMode: Ros2Distro.Humble), session,
                Ros2Distro.Lyrical);
            Assert.Equal(Ros2Distro.Humble, session.OpenedConfigs.First().WireMode);
        }

        [Fact]
        public async Task CreateNodeReturnsNodeWithFullyQualifiedName()
        {
            var (ctx, _) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("imu_node", "/ios");
            Assert.Equal("imu_node", node.Name);
            Assert.Equal("/ios", node.Namespace);
            Assert.Equal("/ios/imu_node", node.FullyQualifiedName);
        }

        [Fact]
        public async Task CreateNodeWithRootNamespaceUsesSlashJoin()
        {
            var (ctx, _) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/");
            Assert.Equal("/n", node.FullyQualifiedName);
        }

        // MARK: - Publisher

        [Fact]
        public async Task CreatePublisherForwardsToSession()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            await node.CreatePublisherAsync<StringMsg>("chatter");
            // The node's /parameter_events publisher is created lazily, so the only publisher is ours.
            var recorded = Assert.Single(session.Publishers);
            Assert.Equal("/ns/chatter", recorded.Topic);
            Assert.Equal(Ros2Type<StringMsg>.GetTypeInfo(Ros2Distro.Jazzy).TypeName, recorded.TypeName);
        }

        [Fact]
        public async Task PublishMessageEncodesAndDelegates()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            pub.Publish(new StringMsg { Data = "hello" });
            var recorded = session.Publishers[0];
            var payload = Assert.Single(recorded.PublishedPayloads);
            Assert.True(payload.Data.Length >= 4, "CDR encapsulation header must be present");
            Assert.Equal(0, payload.SequenceNumber);
        }

        [Fact]
        public async Task PublishIncrementsSequenceNumber()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            pub.Publish(new StringMsg { Data = "a" });
            pub.Publish(new StringMsg { Data = "b" });
            pub.Publish(new StringMsg { Data = "c" });
            Assert.Equal(new long[] { 0, 1, 2 }, session.Publishers[0].PublishedPayloads.Select(p => p.SequenceNumber));
        }

        [Fact]
        public async Task PublishWithSourceTimestampForwardsTimestampAndSequence()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            const ulong sourceTimestamp = 1_700_000_000_123_456_789;
            pub.Publish(new StringMsg { Data = "hello" }, sourceTimestamp, 42);
            var payload = Assert.Single(session.Publishers[0].PublishedPayloads);
            Assert.Equal(sourceTimestamp, payload.Timestamp);
            Assert.Equal(42, payload.SequenceNumber);
            Assert.True(payload.Data.Length >= 4, "CDR encapsulation header must be present");
        }

        [Fact]
        public async Task PublishWithSourceTimestampNilSequenceUsesMonotonicCounter()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            // The timestamp overload (null sequence) and the plain overload share one counter: 0, 1, 2.
            pub.Publish(new StringMsg { Data = "a" }, 100);
            pub.Publish(new StringMsg { Data = "b" });
            pub.Publish(new StringMsg { Data = "c" }, 300);
            var payloads = session.Publishers[0].PublishedPayloads;
            Assert.Equal(new long[] { 0, 1, 2 }, payloads.Select(p => p.SequenceNumber));
            Assert.Equal(100ul, payloads[0].Timestamp);
            Assert.Equal(300ul, payloads[2].Timestamp);
        }

        [Fact]
        public async Task PublisherUsesAbsoluteTopicWhenLeadingSlash()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            await node.CreatePublisherAsync<StringMsg>("/abs/topic");
            Assert.Equal("/abs/topic", session.Publishers[0].Topic);
        }

        // MARK: - Subscription

        [Fact]
        public async Task SubscriptionForwardsToSession()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            await node.CreateSubscriptionAsync<StringMsg>("chatter");
            var sub = Assert.Single(session.Subscribers);
            Assert.Equal("/ns/chatter", sub.Topic);
        }

        [Fact]
        public async Task PublishedMessageIsDeliveredToMatchingSubscription()
        {
            var (ctx, _) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var sub = await node.CreateSubscriptionAsync<StringMsg>("chatter");
            var pub = await node.CreatePublisherAsync<StringMsg>("chatter");
            var consumer = sub.Messages.Take(1);
            pub.Publish(new StringMsg { Data = "hello world" });
            var received = await consumer.WithTimeout(TimeSpan.FromSeconds(20));
            sub.Cancel();
            Assert.Equal("hello world", Assert.Single(received).Data);
        }

        // MARK: - QoS propagation

        [Fact]
        public async Task QoSProfileFlowsThroughToTransport()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            await node.CreatePublisherAsync<StringMsg>("chatter",
                new QosProfile(QosReliability.Reliable, QosDurability.TransientLocal, QosHistory.KeepLast(7)));
            var qos = session.Publishers[0].Qos;
            Assert.Equal(TransportReliability.Reliable, qos.Reliability);
            Assert.Equal(TransportDurability.TransientLocal, qos.Durability);
            Assert.False(qos.History.IsKeepAll);
            Assert.Equal(7, qos.History.Depth);
        }

        // MARK: - Shutdown

        [Fact]
        public async Task ShutdownClosesSession()
        {
            var (ctx, session) = await MakeContextWithEcho();
            await ctx.ShutdownAsync().WithTimeout();
            Assert.Equal(1, session.ClosedCount);
        }

        [Fact]
        public async Task ShutdownClosesAllPublishers()
        {
            var (ctx, session) = await MakeContextWithEcho();
            var node = await ctx.CreateNodeAsync("n", "/ns");
            await node.CreatePublisherAsync<StringMsg>("a");
            await node.CreatePublisherAsync<StringMsg>("b");
            await ctx.ShutdownAsync().WithTimeout();
            Assert.All(session.Publishers, p => Assert.False(p.IsActive));
        }

        [Fact]
        public async Task ShutdownClosesAllServicesAndClients()
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var service = await node.CreateServiceAsync(Trigger.Descriptor, "trig",
                (Trigger_Request _) => new Trigger_Response { Success = true, Message = "ok" });
            var cli = await node.CreateClientAsync(Trigger.Descriptor, "trig");
            Assert.True(service.IsActive);
            await node.DestroyAsync().WithTimeout();
            Assert.False(service.IsActive, "service should be closed after node.DestroyAsync()");
            Assert.False(cli.IsActive, "client should be closed after node.DestroyAsync()");
        }

        [Fact]
        public async Task ContextShutdownClosesServicesViaNodeDestroy()
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);
            var node = await ctx.CreateNodeAsync("n", "/ns");
            var service = await node.CreateServiceAsync(Trigger.Descriptor, "trig",
                (Trigger_Request _) => new Trigger_Response { Success = true, Message = "ok" });
            var cli = await node.CreateClientAsync(Trigger.Descriptor, "trig");
            await ctx.ShutdownAsync().WithTimeout();
            Assert.False(service.IsActive, "service should be closed after ctx.ShutdownAsync()");
            Assert.False(cli.IsActive, "client should be closed after ctx.ShutdownAsync()");
        }
    }

    public class NodeRegistrationTests
    {
        private static Task<Ros2Context> MakeCtx(MockTransportSession session) =>
            Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);

        [Fact]
        public async Task CreateNodeRegistersNodeOnSession()
        {
            var session = new MockTransportSession();
            var ctx = await MakeCtx(session);
            await ctx.CreateNodeAsync("imu_node", "/ios", NoParams);
            var reg = Assert.Single(session.RegisteredNodes);
            Assert.Equal("imu_node", reg.Name);
            Assert.Equal("/ios", reg.Namespace);
        }

        [Fact]
        public async Task DestroyNodeUnregistersNodeOnSession()
        {
            var session = new MockTransportSession();
            var ctx = await MakeCtx(session);
            var node = await ctx.CreateNodeAsync("imu_node", "/ios", NoParams);
            await node.DestroyAsync().WithTimeout();
            var unreg = Assert.Single(session.UnregisteredNodes);
            Assert.Equal("imu_node", unreg.Name);
            Assert.Equal("/ios", unreg.Namespace);
        }

        [Fact]
        public async Task RegisterNodeFailureDoesNotTriggerUnregister()
        {
            var session = new MockTransportSession { RegisterNodeShouldThrow = TransportException.ConnectionFailed("simulated") };
            var ctx = await MakeCtx(session);
            await Assert.ThrowsAnyAsync<Exception>(() => ctx.CreateNodeAsync("imu_node", "/ios", NoParams));
            Assert.Empty(session.RegisteredNodes);
            Assert.Empty(session.UnregisteredNodes);
        }

        [Fact]
        public async Task ContextShutdownUnregistersAllNodes()
        {
            var session = new MockTransportSession();
            var ctx = await MakeCtx(session);
            await ctx.CreateNodeAsync("a", "/ns", NoParams);
            await ctx.CreateNodeAsync("b", "/ns", NoParams);
            await ctx.ShutdownAsync().WithTimeout();
            Assert.Equal(2, session.UnregisteredNodes.Count);
        }
    }

    public class NodeServiceTests
    {
        [Fact]
        public async Task CreateServiceAndCallThroughMockTransport()
        {
            var mock = new MockTransportSession();
            mock.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), mock);
            var node = await ctx.CreateNodeAsync("n");
            await node.CreateServiceAsync(Trigger.Descriptor, "/trigger",
                (Trigger_Request _) => new Trigger_Response { Success = true, Message = "ok" });
            var cli = await node.CreateClientAsync(Trigger.Descriptor, "/trigger");
            await cli.WaitForServiceAsync(TimeSpan.FromSeconds(10)).WithTimeout();
            var resp = await cli.CallAsync(new Trigger_Request(), TimeSpan.FromSeconds(1)).WithTimeout();
            Assert.True(resp.Success);
            Assert.Equal("ok", resp.Message);
            await node.DestroyAsync().WithTimeout();
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task CallTimeoutSurfaces()
        {
            var mock = new MockTransportSession();
            mock.InstallNeverRespondingServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), mock);
            var node = await ctx.CreateNodeAsync("n");
            var cli = await node.CreateClientAsync(Trigger.Descriptor, "/trigger");
            var e = await Assert.ThrowsAsync<ServiceException>(() =>
                cli.CallAsync(new Trigger_Request(), TimeSpan.FromMilliseconds(50)).WithTimeout());
            Assert.Equal(ServiceErrorKind.Timeout, e.Kind);
        }
    }
}
