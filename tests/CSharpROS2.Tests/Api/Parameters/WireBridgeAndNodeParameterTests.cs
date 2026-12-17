// Port of swift-ros2 Tests/SwiftROS2Tests/Parameters/WireBridgeTests.swift, NodeParametersTests.swift and
// ParameterCallbacksTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using RclInterfaces.Msg;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;

namespace CSharpROS2.Tests.Api.Parameters
{
    public class WireBridgeTests
    {
        [Fact]
        public void NotSetRoundTrip()
        {
            var wire = Ros2ParameterValue.NotSet.ToWire();
            Assert.Equal(0, wire.Type);
            Assert.Equal(Ros2ParameterValue.NotSet, WireBridge.FromWire(wire));
        }

        [Fact]
        public void BoolRoundTrip()
        {
            var wire = Ros2ParameterValue.Bool(true).ToWire();
            Assert.Equal(1, wire.Type);
            Assert.True(wire.BoolValue);
            Assert.Equal(Ros2ParameterValue.Bool(true), WireBridge.FromWire(wire));
        }

        [Fact]
        public void IntegerRoundTrip()
        {
            var wire = Ros2ParameterValue.Integer(-42).ToWire();
            Assert.Equal(2, wire.Type);
            Assert.Equal(-42, wire.IntegerValue);
            Assert.Equal(Ros2ParameterValue.Integer(-42), WireBridge.FromWire(wire));
        }

        [Fact]
        public void DoubleRoundTrip()
        {
            var wire = Ros2ParameterValue.Double(3.14).ToWire();
            Assert.Equal(3, wire.Type);
            Assert.Equal(3.14, wire.DoubleValue);
            Assert.Equal(Ros2ParameterValue.Double(3.14), WireBridge.FromWire(wire));
        }

        [Fact]
        public void StringRoundTrip()
        {
            var wire = Ros2ParameterValue.String("hello").ToWire();
            Assert.Equal(4, wire.Type);
            Assert.Equal("hello", wire.StringValue);
            Assert.Equal(Ros2ParameterValue.String("hello"), WireBridge.FromWire(wire));
        }

        [Fact]
        public void ByteArrayRoundTrip()
        {
            var wire = Ros2ParameterValue.ByteArray(new byte[] { 1, 2, 3 }).ToWire();
            Assert.Equal(5, wire.Type);
            Assert.Equal(new byte[] { 1, 2, 3 }, wire.ByteArrayValue);
            Assert.Equal(Ros2ParameterValue.ByteArray(new byte[] { 1, 2, 3 }), WireBridge.FromWire(wire));
        }

        [Fact]
        public void BoolArrayRoundTrip()
        {
            var wire = Ros2ParameterValue.BoolArray(new[] { true, false }).ToWire();
            Assert.Equal(6, wire.Type);
            Assert.Equal(new[] { true, false }, wire.BoolArrayValue);
            Assert.Equal(Ros2ParameterValue.BoolArray(new[] { true, false }), WireBridge.FromWire(wire));
        }

        [Fact]
        public void IntegerArrayRoundTrip()
        {
            var wire = Ros2ParameterValue.IntegerArray(new long[] { 1, -2 }).ToWire();
            Assert.Equal(7, wire.Type);
            Assert.Equal(new long[] { 1, -2 }, wire.IntegerArrayValue);
            Assert.Equal(Ros2ParameterValue.IntegerArray(new long[] { 1, -2 }), WireBridge.FromWire(wire));
        }

        [Fact]
        public void DoubleArrayRoundTrip()
        {
            var wire = Ros2ParameterValue.DoubleArray(new[] { 1.5, -2.5 }).ToWire();
            Assert.Equal(8, wire.Type);
            Assert.Equal(new[] { 1.5, -2.5 }, wire.DoubleArrayValue);
            Assert.Equal(Ros2ParameterValue.DoubleArray(new[] { 1.5, -2.5 }), WireBridge.FromWire(wire));
        }

        [Fact]
        public void StringArrayRoundTrip()
        {
            var wire = Ros2ParameterValue.StringArray(new[] { "a", "b" }).ToWire();
            Assert.Equal(9, wire.Type);
            Assert.Equal(new[] { "a", "b" }, wire.StringArrayValue);
            Assert.Equal(Ros2ParameterValue.StringArray(new[] { "a", "b" }), WireBridge.FromWire(wire));
        }

        [Fact]
        public void WireDecodeUnknownTypeFallsBackToNotSet() =>
            Assert.Equal(Ros2ParameterValue.NotSet, WireBridge.FromWire(new ParameterValue { Type = 99 }));

        [Fact]
        public void DescriptorRoundTripWithIntegerRange()
        {
            var d = new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer, "publish rate", "Hz only",
                readOnly: false, dynamicTyping: false, integerRange: new ClosedRange<long>(1, 120), integerStep: 2);
            var wire = d.ToWire();
            Assert.Equal("rate", wire.Name);
            Assert.Equal(2, wire.Type);
            Assert.Equal("publish rate", wire.Description_);
            Assert.Equal("Hz only", wire.AdditionalConstraints);
            Assert.False(wire.ReadOnly);
            Assert.False(wire.DynamicTyping);
            Assert.Empty(wire.FloatingPointRange);
            Assert.Single(wire.IntegerRange);
            Assert.Equal(1, wire.IntegerRange[0].FromValue);
            Assert.Equal(120, wire.IntegerRange[0].ToValue);
            Assert.Equal(2UL, wire.IntegerRange[0].Step);
            Assert.Equal(d, WireBridge.FromWire(wire));
        }

        [Fact]
        public void DescriptorRoundTripWithFloatingPointRange()
        {
            var d = new Ros2ParameterDescriptor("gain", Ros2ParameterType.Double,
                floatingPointRange: new ClosedRange<double>(0.0, 1.0), floatingPointStep: 0.1);
            var wire = d.ToWire();
            Assert.Single(wire.FloatingPointRange);
            Assert.Equal(0.0, wire.FloatingPointRange[0].FromValue);
            Assert.Equal(1.0, wire.FloatingPointRange[0].ToValue);
            Assert.Equal(0.1, wire.FloatingPointRange[0].Step);
            Assert.Empty(wire.IntegerRange);
            Assert.Equal(d, WireBridge.FromWire(wire));
        }

        [Fact]
        public void DescriptorRoundTripEmpty()
        {
            var d = new Ros2ParameterDescriptor();
            var wire = d.ToWire();
            Assert.Equal("", wire.Name);
            Assert.Equal(0, wire.Type);
            Assert.Empty(wire.FloatingPointRange);
            Assert.Empty(wire.IntegerRange);
            Assert.Equal(d, WireBridge.FromWire(wire));
        }

        [Fact]
        public void ParameterRoundTrip()
        {
            var p = new Ros2Parameter("rate", Ros2ParameterValue.Integer(30));
            var wire = p.ToWire();
            Assert.Equal("rate", wire.Name);
            Assert.Equal(2, wire.Value.Type);
            Assert.Equal(30, wire.Value.IntegerValue);
            Assert.Equal(p, WireBridge.FromWire(wire));
        }
    }

    public class NodeParametersTests
    {
        /// <summary>Nodes register their parameter services on creation, so the mock gets an echo service transport.</summary>
        internal static async Task<Ros2Context> MakeEchoContext()
        {
            var mock = new MockTransportSession();
            mock.InstallEchoServiceTransport();
            return await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/mock:7447"), mock).WithTimeout();
        }

        [Fact]
        public async Task DeclareAndGet()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_test");
            Assert.Equal(30L, await node.DeclareParameterAsync("rate", 30L));
            Assert.Equal(new Ros2Parameter("rate", Ros2ParameterValue.Integer(30)), await node.GetParameterAsync("rate"));
        }

        [Fact]
        public async Task HasParameter()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_has");
            Assert.False(await node.HasParameterAsync("nope"));
            await node.DeclareParameterAsync("rate", 1L);
            Assert.True(await node.HasParameterAsync("rate"));
        }

        [Fact]
        public async Task SetWithRange()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_range");
            await node.DeclareParameterAsync("rate", 30L,
                new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120)));
            Assert.True((await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(60)))).Successful);
            Assert.False((await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(999)))).Successful);
        }

        [Fact]
        public async Task ListAndDescribe()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_list");
            await node.DeclareParameterAsync("rate", 30L, new Ros2ParameterDescriptor("rate", Ros2ParameterType.Integer));
            await node.DeclareParameterAsync("alpha", 0.5);
            var list = await node.ListParametersAsync();
            Assert.Equal(new HashSet<string> { "alpha", "rate" }, list.Names.ToHashSet());
            Assert.Equal(Ros2ParameterType.Integer, (await node.DescribeParameterAsync("rate")).Type);
        }

        [Fact]
        public async Task GetParameterOrDefaultFallback()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_default");
            Assert.Equal(7L, await node.GetParameterOrDefaultAsync("missing", 7L));
        }

        /// <summary>A descriptor whose name disagrees with the declared key: the key wins.</summary>
        [Fact]
        public async Task DeclareOverridesNonEmptyDescriptorName()
        {
            var node = await (await MakeEchoContext()).CreateNodeAsync("node_params_name_override");
            await node.DeclareParameterAsync("rate", 30L, new Ros2ParameterDescriptor("fps", Ros2ParameterType.Integer));
            Assert.Equal("rate", (await node.DescribeParameterAsync("rate")).Name);
        }
    }

    public class ParameterCallbacksTests
    {
        private static void Declared(ParameterStore store, string name, Ros2ParameterValue value) =>
            store.Declare(name, value, new Ros2ParameterDescriptor(name, value.Type));

        [Fact]
        public void PreSetMutatesProposedList()
        {
            var store = new ParameterStore();
            Declared(store, "rate", Ros2ParameterValue.Integer(30));
            store.RegisterPreSet(ps =>
            {
                for (int i = 0; i < ps.Count; i++)
                {
                    if (ps[i].Name == "rate" && ps[i].Value.Type == Ros2ParameterType.Integer)
                        ps[i] = new Ros2Parameter("rate", Ros2ParameterValue.Integer(ps[i].Value.IntegerValue * 2));
                }
            });
            Assert.True(store.Set(new Ros2Parameter("rate", Ros2ParameterValue.Integer(20))).Successful);
            Assert.Equal(Ros2ParameterValue.Integer(40), store.Get("rate").Value);
        }

        [Fact]
        public void OnSetVetoBlocksWrite()
        {
            var store = new ParameterStore();
            Declared(store, "rate", Ros2ParameterValue.Integer(30));
            store.RegisterOnSet(_ => Ros2SetParametersResult.Failure("vetoed"));
            var r = store.Set(new Ros2Parameter("rate", Ros2ParameterValue.Integer(20)));
            Assert.False(r.Successful);
            Assert.Equal("vetoed", r.Reason);
            Assert.Equal(Ros2ParameterValue.Integer(30), store.Get("rate").Value);
        }

        [Fact]
        public async Task PostSetSeesOnlySuccesses()
        {
            var store = new ParameterStore();
            Declared(store, "a", Ros2ParameterValue.Integer(1));
            Declared(store, "b", Ros2ParameterValue.Integer(2));
            var seen = new List<Ros2Parameter>();
            store.RegisterPostSet(ps => { lock (seen) seen.AddRange(ps); });
            store.SetMany(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(10)),
                new Ros2Parameter("missing", Ros2ParameterValue.Integer(0)),
                new Ros2Parameter("b", Ros2ParameterValue.Integer(20)),
            });
            Assert.True(await Eventually(() => { lock (seen) return seen.Count >= 2; }, DefaultTimeout));
            lock (seen) Assert.Equal(new[] { "a", "b" }, seen.Select(p => p.Name).OrderBy(n => n));
        }

        [Fact]
        public void SetAtomicallyVetoLeavesNothingChanged()
        {
            var store = new ParameterStore();
            Declared(store, "a", Ros2ParameterValue.Integer(1));
            Declared(store, "b", Ros2ParameterValue.Integer(2));
            store.RegisterOnSet(_ => Ros2SetParametersResult.Failure("no"));
            var r = store.SetAtomically(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(10)),
                new Ros2Parameter("b", Ros2ParameterValue.Integer(20)),
            });
            Assert.False(r.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(1), store.Get("a").Value);
            Assert.Equal(Ros2ParameterValue.Integer(2), store.Get("b").Value);
        }

        [Fact]
        public async Task NodeOnSetCallbackVetoesViaSet()
        {
            var ctx = await NodeParametersTests.MakeEchoContext();
            var node = await ctx.CreateNodeAsync("n1");
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                await node.SetOnSetParametersCallbackAsync(_ => new Ros2SetParametersResult(false, "guarded"));
                var r = await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(99)));
                Assert.False(r.Successful);
                Assert.Equal("guarded", r.Reason);
            }
            finally
            {
                await node.DestroyAsync().WithTimeout();
                await ctx.ShutdownAsync().WithTimeout();
            }
        }

        [Fact]
        public async Task NodeRemoveParameterCallback()
        {
            var ctx = await NodeParametersTests.MakeEchoContext();
            var node = await ctx.CreateNodeAsync("n2");
            try
            {
                await node.DeclareParameterAsync("rate", 30L);
                var h = await node.SetOnSetParametersCallbackAsync(_ => new Ros2SetParametersResult(false, "guarded"));
                Assert.True(await node.RemoveParameterCallbackAsync(h));
                Assert.True((await node.SetParameterAsync(new Ros2Parameter("rate", Ros2ParameterValue.Integer(99)))).Successful);
            }
            finally
            {
                await node.DestroyAsync().WithTimeout();
                await ctx.ShutdownAsync().WithTimeout();
            }
        }

        /// <summary>Post-set callbacks run inline before Set returns, so the count is exact.</summary>
        [Fact]
        public void RemovedCallbackStopsFiring()
        {
            var store = new ParameterStore();
            Declared(store, "a", Ros2ParameterValue.Integer(1));
            int count = 0;
            var h = store.RegisterPostSet(_ => Interlocked.Increment(ref count));
            store.Set(new Ros2Parameter("a", Ros2ParameterValue.Integer(2)));
            Assert.Equal(1, Volatile.Read(ref count));
            Assert.True(store.UnregisterCallback(h));
            store.Set(new Ros2Parameter("a", Ros2ParameterValue.Integer(3)));
            Assert.Equal(1, Volatile.Read(ref count));
        }
    }
}
