// Port of swift-ros2 Tests/SwiftROS2Tests/Parameters/ROS2ParameterClientTests.swift

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Api.Parameters
{
    public class Ros2ParameterClientTests : IAsyncLifetime
    {
        private Ros2Context? _ctx;
        private Ros2Node? _server;
        private Ros2Node? _client;
        private Ros2ParameterClient? _pc;

        public Task InitializeAsync() => Task.CompletedTask;

        public async Task DisposeAsync()
        {
            if (_pc != null) await _pc.CloseAsync().WithTimeout();
            if (_client != null) await _client.DestroyAsync().WithTimeout();
            if (_server != null) await _server.DestroyAsync().WithTimeout();
            if (_ctx != null) await _ctx.ShutdownAsync().WithTimeout();
        }

        /// <summary>
        /// A node serving parameters and a second node hosting the client, on one MockTransportSession so the
        /// in-process echo transport sees both sides.
        /// </summary>
        private async Task<(Ros2Node Server, Ros2ParameterClient Pc)> MakeServerAndClient(
            params (string Name, Ros2ParameterValue Value)[] parameters)
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            _ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), session, Ros2Distro.Jazzy);
            _server = await _ctx.CreateNodeAsync("server", "/test");
            foreach (var (name, value) in parameters)
            {
                switch (value.Type)
                {
                    case Ros2ParameterType.Integer: await _server.DeclareParameterAsync(name, value.IntegerValue); break;
                    case Ros2ParameterType.Double: await _server.DeclareParameterAsync(name, value.DoubleValue); break;
                    case Ros2ParameterType.String: await _server.DeclareParameterAsync(name, value.StringValue); break;
                    case Ros2ParameterType.Bool: await _server.DeclareParameterAsync(name, value.BoolValue); break;
                    default: throw new InvalidOperationException($"test helper does not declare {value}");
                }
            }
            _client = await _ctx.CreateNodeAsync("client", "/test", new Ros2NodeOptions(startParameterServices: false));
            _pc = await _client.CreateParameterClientAsync(_server.FullyQualifiedName);
            return (_server, _pc);
        }

        /// <summary>The remote name is recorded and one service client per method reaches a handler.</summary>
        [Fact]
        public async Task InitWiresRemoteNameAndAllSixServiceClients()
        {
            var (_, pc) = await MakeServerAndClient(("rate", Ros2ParameterValue.Integer(30)));
            Assert.Equal("/test/server", pc.RemoteNodeName);
            Assert.Equal(TimeSpan.FromSeconds(5), pc.DefaultTimeout);

            await pc.GetParametersAsync(new[] { "rate" }).WithTimeout();
            await pc.SetParametersAsync(new[] { new Ros2Parameter("rate", Ros2ParameterValue.Integer(31)) }).WithTimeout();
            await pc.SetParametersAtomicallyAsync(new[] { new Ros2Parameter("rate", Ros2ParameterValue.Integer(32)) }).WithTimeout();
            await pc.ListParametersAsync().WithTimeout();
            await pc.DescribeParametersAsync(new[] { "rate" }).WithTimeout();
            await pc.GetParameterTypesAsync(new[] { "rate" }).WithTimeout();
        }

        [Fact]
        public async Task CloseIsIdempotent()
        {
            var (_, pc) = await MakeServerAndClient();
            await pc.CloseAsync().WithTimeout();
            await pc.CloseAsync().WithTimeout(); // must not throw
        }

        [Fact]
        public async Task GetParameters()
        {
            var (_, pc) = await MakeServerAndClient(
                ("rate", Ros2ParameterValue.Integer(30)), ("greeting", Ros2ParameterValue.String("hi")));
            var values = await pc.GetParametersAsync(new[] { "rate", "greeting", "missing" }).WithTimeout();
            Assert.Equal(3, values.Count);
            Assert.Equal(Ros2ParameterValue.Integer(30), values[0]);
            Assert.Equal(Ros2ParameterValue.String("hi"), values[1]);
            Assert.Equal(Ros2ParameterValue.NotSet, values[2]);
        }

        [Fact]
        public async Task SetParameters()
        {
            var (server, pc) = await MakeServerAndClient(("rate", Ros2ParameterValue.Integer(30)));
            var results = await pc.SetParametersAsync(new[]
            {
                new Ros2Parameter("rate", Ros2ParameterValue.Integer(99)),
                new Ros2Parameter("missing", Ros2ParameterValue.Integer(1)),
            }).WithTimeout();
            Assert.Equal(2, results.Count);
            Assert.True(results[0].Successful);
            Assert.False(results[1].Successful);
            Assert.Equal(Ros2ParameterValue.Integer(99), (await server.GetParameterAsync("rate")).Value);
        }

        [Fact]
        public async Task SetParametersAtomicallyBatchSuccess()
        {
            var (server, pc) = await MakeServerAndClient(("a", Ros2ParameterValue.Integer(1)), ("b", Ros2ParameterValue.Integer(2)));
            var r = await pc.SetParametersAtomicallyAsync(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(10)),
                new Ros2Parameter("b", Ros2ParameterValue.Integer(20)),
            }).WithTimeout();
            Assert.True(r.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(10), (await server.GetParameterAsync("a")).Value);
            Assert.Equal(Ros2ParameterValue.Integer(20), (await server.GetParameterAsync("b")).Value);
        }

        [Fact]
        public async Task SetParametersAtomicallyRollsBackOnFailure()
        {
            var (server, pc) = await MakeServerAndClient(("a", Ros2ParameterValue.Integer(1)));
            var r = await pc.SetParametersAtomicallyAsync(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(10)),
                new Ros2Parameter("missing", Ros2ParameterValue.Integer(0)),
            }).WithTimeout();
            Assert.False(r.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(1), (await server.GetParameterAsync("a")).Value);
        }

        [Fact]
        public async Task ListParameters()
        {
            var (_, pc) = await MakeServerAndClient(
                ("a.x", Ros2ParameterValue.Integer(1)), ("a.y", Ros2ParameterValue.Integer(2)), ("b", Ros2ParameterValue.Integer(3)));
            var r = await pc.ListParametersAsync().WithTimeout();
            Assert.Equal(new HashSet<string> { "a.x", "a.y", "b" }, r.Names.ToHashSet());
            Assert.Equal(new HashSet<string> { "a" }, r.Prefixes.ToHashSet());
        }

        [Fact]
        public async Task DescribeParameters()
        {
            var (server, pc) = await MakeServerAndClient();
            await server.DeclareParameterAsync("rate", 30L, new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer,
                "tick rate", integerRange: new ClosedRange<long>(1, 120)));
            var descs = await pc.DescribeParametersAsync(new[] { "rate" }).WithTimeout();
            Assert.Single(descs);
            Assert.Equal("rate", descs[0].Name);
            Assert.Equal(Ros2ParameterType.Integer, descs[0].Type);
            Assert.Equal("tick rate", descs[0].Description);
            Assert.Equal(new ClosedRange<long>(1, 120), descs[0].IntegerRange);
        }

        [Fact]
        public async Task GetParameterTypes()
        {
            var (_, pc) = await MakeServerAndClient(
                ("rate", Ros2ParameterValue.Integer(30)), ("greeting", Ros2ParameterValue.String("hi")));
            var types = await pc.GetParameterTypesAsync(new[] { "rate", "greeting", "missing" }).WithTimeout();
            Assert.Equal(new[] { Ros2ParameterType.Integer, Ros2ParameterType.String, Ros2ParameterType.NotSet }, types);
        }

        [Fact]
        public async Task WaitForServiceSucceedsWhenAllSixAreUp()
        {
            var (_, pc) = await MakeServerAndClient();
            await pc.WaitForServiceAsync(TimeSpan.FromSeconds(2)).WithTimeout();
        }
    }
}
