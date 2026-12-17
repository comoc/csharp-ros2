// Port of swift-ros2 Tests/SwiftROS2Tests/Parameters/ParameterEventTests.swift and ParameterServicesTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using RclInterfaces.Msg;
using RclInterfaces.Srv;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;

namespace CSharpROS2.Tests.Api.Parameters
{
    public class ParameterEventTests
    {
        private static async Task<(Ros2Context, MockTransportSession, Ros2Node)> MakeContext(bool startParameterServices = true)
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), session, Ros2Distro.Jazzy);
            var node = await ctx.CreateNodeAsync("events_node", "/test", new Ros2NodeOptions(startParameterServices));
            return (ctx, session, node);
        }

        private static MockTransportPublisher? EventPublisher(MockTransportSession session) =>
            session.Publishers.FirstOrDefault(p => p.Topic.EndsWith("/parameter_events", StringComparison.Ordinal));

        private static List<ParameterEvent> DecodedEvents(MockTransportSession session)
        {
            var pub = EventPublisher(session);
            if (pub == null) return new List<ParameterEvent>();
            return pub.PublishedPayloads.Select(p => CSharpROS2.Messages.Cdr.Deserialize<ParameterEvent>(p.Data)).ToList();
        }

        private static async Task WaitForEvents(MockTransportSession session, int atLeast) =>
            Assert.True(await Eventually(() => DecodedEvents(session).Count >= atLeast, DefaultTimeout),
                $"fewer than {atLeast} parameter events were published");

        private static async Task Teardown(Ros2Context ctx, Ros2Node node)
        {
            await node.DestroyAsync().WithTimeout();
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task DeclareEmitsNewParameterEvent()
        {
            var (ctx, session, node) = await MakeContext();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await WaitForEvents(session, 1);
                var events = DecodedEvents(session);
                Assert.Single(events);
                Assert.Single(events[0].NewParameters);
                Assert.Equal("rate", events[0].NewParameters[0].Name);
                Assert.Equal("/test/events_node", events[0].Node);
            }
            finally { await Teardown(ctx, node); }
        }

        [Fact]
        public async Task SetEmitsChangedParameterEvent()
        {
            var (ctx, session, node) = await MakeContext();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(60)));
                await WaitForEvents(session, 2);
                var events = DecodedEvents(session);
                Assert.Equal(2, events.Count); // declare + set
                Assert.Equal(new[] { "rate" }, events.SelectMany(e => e.ChangedParameters).Select(p => p.Name));
            }
            finally { await Teardown(ctx, node); }
        }

        [Fact]
        public async Task UndeclareEmitsDeletedParameterEvent()
        {
            var (ctx, session, node) = await MakeContext();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await node.UndeclareParameterAsync("rate");
                await WaitForEvents(session, 2);
                var events = DecodedEvents(session);
                Assert.Equal(2, events.Count);
                Assert.Equal(new[] { "rate" }, events.SelectMany(e => e.DeletedParameters).Select(p => p.Name));
            }
            finally { await Teardown(ctx, node); }
        }

        /// <summary>A later declare follows the vetoed set; once its event lands, a stray event for the set would have too.</summary>
        [Fact]
        public async Task VetoedSetEmitsNoEvent()
        {
            var (ctx, session, node) = await MakeContext();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await node.SetOnSetParametersCallbackAsync(_ => Ros2SetParametersResult.Failure("no"));
                await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(60)));
                await node.DeclareParameterAsync("fps", 10L);
                await WaitForEvents(session, 2);
                var events = DecodedEvents(session);
                Assert.Equal(new[] { "fps", "rate" }, events.SelectMany(e => e.NewParameters).Select(p => p.Name).OrderBy(n => n));
                Assert.True(events.All(e => e.ChangedParameters.Length == 0), "the vetoed set emitted an event");
            }
            finally { await Teardown(ctx, node); }
        }

        [Fact]
        public async Task OptOutNodeNeverCreatesEventPublisher()
        {
            var (ctx, session, node) = await MakeContext(startParameterServices: false);
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                // Settle briefly so any phantom emit would surface.
                await Task.Delay(150);
                Assert.Null(EventPublisher(session));
            }
            finally { await Teardown(ctx, node); }
        }

        /// <summary>ROS 2 publishes /parameter_events on the root namespace (rclcpp and rclpy both do).</summary>
        [Fact]
        public async Task EventPublisherTopicAndQoS()
        {
            var (ctx, session, node) = await MakeContext();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await WaitForEvents(session, 1);
                var pub = EventPublisher(session);
                Assert.NotNull(pub);
                Assert.Equal("/parameter_events", pub!.Topic);
                Assert.Equal(TransportReliability.Reliable, pub.Qos.Reliability);
                Assert.Equal(TransportDurability.TransientLocal, pub.Qos.Durability);
            }
            finally { await Teardown(ctx, node); }
        }
    }

    public class ParameterServicesTests
    {
        private static readonly TimeSpan Wait = TimeSpan.FromSeconds(10);
        private static readonly TimeSpan CallTimeout = TimeSpan.FromSeconds(1);

        private static async Task<(Ros2Context, Ros2Node, MockTransportSession)> MakeContextAndNode(
            string nodeName = "talker", Ros2NodeOptions? options = null)
        {
            var mock = new MockTransportSession();
            mock.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/mock:7447"), mock);
            var node = await ctx.CreateNodeAsync(nodeName, "/", options ?? Ros2NodeOptions.Default);
            return (ctx, node, mock);
        }

        private static ParameterValue IntValue(long v) => new ParameterValue { Type = 2, IntegerValue = v };
        private static ParameterValue DoubleValue(double v) => new ParameterValue { Type = 3, DoubleValue = v };
        private static Parameter P(string name, ParameterValue v) => new Parameter { Name = name, Value = v };

        [Fact]
        public async Task StartParameterServicesRegistersAllSixRoutes()
        {
            var (_, node, _) = await MakeContextAndNode("talker", new Ros2NodeOptions(startParameterServices: false));
            await node.StartParameterServicesAsync().WithTimeout();

            // One client per service type, so each type's descriptor is exercised.
            await (await node.CreateClientAsync(GetParameters.Descriptor, "/talker/get_parameters")).WaitForServiceAsync(Wait);
            await (await node.CreateClientAsync(SetParameters.Descriptor, "/talker/set_parameters")).WaitForServiceAsync(Wait);
            await (await node.CreateClientAsync(SetParametersAtomically.Descriptor, "/talker/set_parameters_atomically"))
                .WaitForServiceAsync(Wait);
            await (await node.CreateClientAsync(ListParameters.Descriptor, "/talker/list_parameters")).WaitForServiceAsync(Wait);
            await (await node.CreateClientAsync(DescribeParameters.Descriptor, "/talker/describe_parameters")).WaitForServiceAsync(Wait);
            await (await node.CreateClientAsync(GetParameterTypes.Descriptor, "/talker/get_parameter_types")).WaitForServiceAsync(Wait);
        }

        [Fact]
        public async Task StartParameterServicesIsIdempotent()
        {
            var (_, node, _) = await MakeContextAndNode(options: new Ros2NodeOptions(startParameterServices: false));
            await node.StartParameterServicesAsync().WithTimeout();
            await node.StartParameterServicesAsync().WithTimeout(); // a no-op
            await (await node.CreateClientAsync(GetParameters.Descriptor, "/talker/get_parameters")).WaitForServiceAsync(Wait);
        }

        [Fact]
        public async Task GetParametersReturnsDeclaredValues()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L);
            await node.DeclareParameterAsync("alpha", 0.5);
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(GetParameters.Descriptor, "/talker/get_parameters");
            await cli.WaitForServiceAsync(Wait);
            var resp = await cli.CallAsync(new GetParameters_Request { Names = new[] { "rate", "alpha", "missing" } }, CallTimeout);

            Assert.Equal(3, resp.Values.Length);
            Assert.Equal(2, resp.Values[0].Type); // PARAMETER_INTEGER
            Assert.Equal(30, resp.Values[0].IntegerValue);
            Assert.Equal(3, resp.Values[1].Type); // PARAMETER_DOUBLE
            Assert.Equal(0.5, resp.Values[1].DoubleValue);
            Assert.Equal(0, resp.Values[2].Type); // PARAMETER_NOT_SET: missing name
        }

        [Fact]
        public async Task SetParametersAcceptsValidWritesAndReportsRangeFailure()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L,
                new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120)));
            await node.DeclareParameterAsync("alpha", 0.5);
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(SetParameters.Descriptor, "/talker/set_parameters");
            await cli.WaitForServiceAsync(Wait);
            var resp = await cli.CallAsync(new SetParameters_Request
            {
                Parameters = new[]
                {
                    P("rate", IntValue(60)), P("rate", IntValue(999)), P("alpha", DoubleValue(0.75)), P("missing", IntValue(60)),
                },
            }, CallTimeout);

            Assert.Equal(4, resp.Results.Length);
            Assert.True(resp.Results[0].Successful);
            Assert.False(resp.Results[1].Successful);
            Assert.True(resp.Results[2].Successful);
            Assert.False(resp.Results[3].Successful); // not declared
            Assert.Equal(Ros2ParameterValue.Integer(60), (await node.GetParameterAsync("rate")).Value);
            Assert.Equal(Ros2ParameterValue.Double(0.75), (await node.GetParameterAsync("alpha")).Value);
        }

        [Fact]
        public async Task SetParametersAtomicallyRollsBackOnFailure()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L,
                new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120)));
            await node.DeclareParameterAsync("alpha", 0.5);
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(SetParametersAtomically.Descriptor, "/talker/set_parameters_atomically");
            await cli.WaitForServiceAsync(Wait);

            // Every parameter valid: atomic success.
            var ok = await cli.CallAsync(new SetParametersAtomically_Request
            {
                Parameters = new[] { P("rate", IntValue(60)), P("alpha", DoubleValue(0.9)) },
            }, CallTimeout);
            Assert.True(ok.Result.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(60), (await node.GetParameterAsync("rate")).Value);
            Assert.Equal(Ros2ParameterValue.Double(0.9), (await node.GetParameterAsync("alpha")).Value);

            // The second parameter is out of range: both roll back.
            var fail = await cli.CallAsync(new SetParametersAtomically_Request
            {
                Parameters = new[] { P("alpha", DoubleValue(0.9)), P("rate", IntValue(999)) },
            }, CallTimeout);
            Assert.False(fail.Result.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(60), (await node.GetParameterAsync("rate")).Value);
            Assert.Equal(Ros2ParameterValue.Double(0.9), (await node.GetParameterAsync("alpha")).Value);
        }

        [Fact]
        public async Task ListParametersReturnsNamesAndPrefixes()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L);
            await node.DeclareParameterAsync("alpha", 0.5);
            await node.DeclareParameterAsync("group.beta", 1L);
            await node.DeclareParameterAsync("group.gamma", 2L);
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(ListParameters.Descriptor, "/talker/list_parameters");
            await cli.WaitForServiceAsync(Wait);

            // No prefix filter, depth 0 (recursive).
            var all = await cli.CallAsync(new ListParameters_Request { Prefixes = Array.Empty<string>(), Depth = 0 }, CallTimeout);
            Assert.Equal(new HashSet<string> { "rate", "alpha", "group.beta", "group.gamma" }, all.Result.Names.ToHashSet());
            Assert.Equal(new[] { "group" }, all.Result.Prefixes);

            var group = await cli.CallAsync(new ListParameters_Request { Prefixes = new[] { "group" }, Depth = 0 }, CallTimeout);
            Assert.Equal(new HashSet<string> { "group.beta", "group.gamma" }, group.Result.Names.ToHashSet());
        }

        [Fact]
        public async Task DescribeParametersReturnsDescriptorsAndMissingFallback()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L, new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer,
                "publish rate (Hz)", integerRange: new ClosedRange<long>(1, 120)));
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(DescribeParameters.Descriptor, "/talker/describe_parameters");
            await cli.WaitForServiceAsync(Wait);
            var resp = await cli.CallAsync(new DescribeParameters_Request { Names = new[] { "rate", "missing" } }, CallTimeout);

            Assert.Equal(2, resp.Descriptors.Length);
            Assert.Equal("rate", resp.Descriptors[0].Name);
            Assert.Equal(2, resp.Descriptors[0].Type); // PARAMETER_INTEGER
            Assert.Equal("publish rate (Hz)", resp.Descriptors[0].Description_);
            Assert.Single(resp.Descriptors[0].IntegerRange);
            Assert.Equal(1, resp.Descriptors[0].IntegerRange[0].FromValue);
            Assert.Equal(120, resp.Descriptors[0].IntegerRange[0].ToValue);
            Assert.Equal("missing", resp.Descriptors[1].Name);
            Assert.Equal(0, resp.Descriptors[1].Type); // PARAMETER_NOT_SET
        }

        [Fact]
        public async Task GetParameterTypesReturnsTypesPerName()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L);
            await node.DeclareParameterAsync("alpha", 0.5);
            await node.DeclareParameterAsync("flag", true);
            await node.StartParameterServicesAsync();

            var cli = await node.CreateClientAsync(GetParameterTypes.Descriptor, "/talker/get_parameter_types");
            await cli.WaitForServiceAsync(Wait);
            var resp = await cli.CallAsync(new GetParameterTypes_Request { Names = new[] { "rate", "alpha", "flag", "missing" } },
                CallTimeout);
            // Integer (2), Double (3), Bool (1), NOT_SET (0).
            Assert.Equal(new byte[] { 2, 3, 1, 0 }, resp.Types);
        }

        [Fact]
        public async Task AutoRegistersWhenOptionsDefault()
        {
            var (_, node, _) = await MakeContextAndNode();
            await node.DeclareParameterAsync("rate", 30L);
            var cli = await node.CreateClientAsync(GetParameters.Descriptor, "/talker/get_parameters");
            await cli.WaitForServiceAsync(Wait);
            var resp = await cli.CallAsync(new GetParameters_Request { Names = new[] { "rate" } }, CallTimeout);
            Assert.Equal(30, resp.Values.First().IntegerValue);
        }

        /// <summary>The wire set_parameters service goes through the store path that emits /parameter_events.</summary>
        [Fact]
        public async Task SetParametersServiceEmitsEvent()
        {
            var (ctx, node, mock) = await MakeContextAndNode();
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                var cli = await node.CreateClientAsync(SetParameters.Descriptor, "/talker/set_parameters");
                await cli.WaitForServiceAsync(Wait);
                await cli.CallAsync(new SetParameters_Request { Parameters = new[] { P("rate", IntValue(99)) } },
                    TimeSpan.FromSeconds(2));

                MockTransportPublisher? EventPublisher() =>
                    mock.Publishers.FirstOrDefault(p => p.Topic.EndsWith("/parameter_events", StringComparison.Ordinal));
                // Declare emits one event, set_parameters a second.
                Assert.True(await Eventually(() => (EventPublisher()?.PublishedPayloads.Count ?? 0) >= 2, DefaultTimeout));
            }
            finally
            {
                await node.DestroyAsync().WithTimeout();
                await ctx.ShutdownAsync().WithTimeout();
            }
        }

        [Fact]
        public async Task OptOutSkipsRegistration()
        {
            var (_, node, _) = await MakeContextAndNode(options: new Ros2NodeOptions(startParameterServices: false));
            await node.DeclareParameterAsync("rate", 30L);

            // With no server, the mock either reports the service unavailable or the call times out.
            var cli = await node.CreateClientAsync(GetParameters.Descriptor, "/talker/get_parameters");
            var e = await Assert.ThrowsAsync<ServiceException>(() =>
                cli.CallAsync(new GetParameters_Request { Names = new[] { "rate" } }, TimeSpan.FromMilliseconds(200)).WithTimeout());
            Assert.Contains(e.Kind, new[] { ServiceErrorKind.ServiceUnavailable, ServiceErrorKind.Timeout });
        }
    }
}
