// Port of swift-ros2 Tests/SwiftROS2Tests/MatchedSubscriptionsTests.swift and TopicGraphTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;
using StringMsg = StdMsgs.Msg.String;

namespace CSharpROS2.Tests.Api
{
    public class MatchedSubscriptionsTests
    {
        private static readonly TimeSpan Hour = TimeSpan.FromSeconds(3600);

        private static async Task<(Ros2Node, Ros2Publisher<StringMsg>, MockTransportPublisher)> MakePublisher()
        {
            var session = new MockTransportSession();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);
            var node = await ctx.CreateNodeAsync("matched", "/t", NoParams);
            var pub = await node.CreatePublisherAsync<StringMsg>("probe");
            return (node, pub, session.Publishers.Last());
        }

        [Fact]
        public async Task UnknownTransportStateIsReportedAsMatched()
        {
            var (_, pub, transport) = await MakePublisher();
            transport.Matched = null;
            Assert.True(pub.HasMatchedSubscriptions);
        }

        [Fact]
        public async Task ReflectsTheTransportState()
        {
            var (_, pub, transport) = await MakePublisher();
            transport.Matched = false;
            Assert.False(pub.HasMatchedSubscriptions);
            transport.Matched = true;
            Assert.True(pub.HasMatchedSubscriptions);
        }

        [Fact]
        public async Task HandlerGetsTheCurrentStateBeforeRegistrationReturns()
        {
            var (_, pub, transport) = await MakePublisher();
            transport.Matched = false;
            var box = new Recorder<bool>();
            pub.OnMatchedSubscriptionsChanged(box.Append);
            Assert.Equal(new[] { false }, box.Value);
        }

        [Fact]
        public async Task HandlerFiresOnEveryChange()
        {
            var (_, pub, transport) = await MakePublisher();
            transport.Matched = false;
            var box = new Recorder<bool>();
            pub.OnMatchedSubscriptionsChanged(box.Append);
            transport.Matched = true;
            Assert.True(await Eventually(() => box.Value.SequenceEqual(new[] { false, true })));
            transport.Matched = false;
            Assert.True(await Eventually(() => box.Value.SequenceEqual(new[] { false, true, false })));
        }

        /// <summary>A confident false turning into unknown (null) must report true.</summary>
        [Fact]
        public async Task HandlerReportsTrueWhenTheStateBecomesUnknown()
        {
            var (_, pub, transport) = await MakePublisher();
            transport.Matched = false;
            var box = new Recorder<bool>();
            pub.OnMatchedSubscriptionsChanged(box.Append);
            transport.Matched = null;
            Assert.True(await Eventually(() => box.Value.SequenceEqual(new[] { false, true })));
            Assert.True(pub.HasMatchedSubscriptions);
        }

        [Fact]
        public async Task HandlerIsNotCalledAfterTheNodeIsDestroyed()
        {
            var (node, pub, transport) = await MakePublisher();
            transport.Matched = false;
            var box = new Recorder<bool>();
            pub.OnMatchedSubscriptionsChanged(box.Append);
            await node.DestroyAsync().WithTimeout();
            transport.Matched = true;
            await Task.Delay(300);
            Assert.Equal(new[] { false }, box.Value);
        }

        [Fact]
        public void MonitorPollReportsOnlyChanges()
        {
            var state = new Recorder<bool>();
            state.Append(false);
            var monitor = new MatchedSubscriptionsMonitor(() => state.Value.Count == 0 || state.Value.Last(), Hour);
            var seen = new Recorder<bool>();
            monitor.Start(seen.Append);
            monitor.Poll();
            state.Append(true);
            monitor.Poll();
            monitor.Poll();
            monitor.Stop();
            state.Append(false);
            monitor.Poll();
            Assert.Equal(new[] { false, true }, seen.Value);
        }

        [Fact]
        public void StopDrainsAnInFlightPollAndNoHandlerCallFollows()
        {
            var reader = new GatedReader();
            var monitor = new MatchedSubscriptionsMonitor(reader.Read, Hour);
            var seen = new Recorder<bool>();
            monitor.Start(seen.Append);
            Assert.Equal(new[] { false }, seen.Value);

            // A poll blocks inside Read, holding the monitor's lock, and would report a change.
            Task.Run(monitor.Poll);
            Assert.True(reader.Entered.Wait(TimeSpan.FromSeconds(5)), "the poll never reached Read()");

            using var stopReturned = new SemaphoreSlim(0);
            Task.Run(() =>
            {
                monitor.Stop();
                stopReturned.Release();
            });
            Assert.False(stopReturned.Wait(TimeSpan.FromMilliseconds(100)), "Stop() must wait for the poll that is in flight");

            reader.Release.Release();
            Assert.True(stopReturned.Wait(TimeSpan.FromSeconds(5)), "Stop() never returned");
            Assert.Equal(new[] { false }, seen.Value);
        }

        [Fact]
        public void StopWaitsForAHandlerCallThatIsAlreadyRunning()
        {
            var state = new Recorder<bool>();
            state.Append(false);
            var monitor = new MatchedSubscriptionsMonitor(() => state.Value.Last(), Hour);
            using var inHandler = new SemaphoreSlim(0);
            using var releaseHandler = new SemaphoreSlim(0);
            var finished = new Recorder<bool>();
            monitor.Start(value =>
            {
                if (!value) return;
                inHandler.Release();
                releaseHandler.Wait(TimeSpan.FromSeconds(10));
                finished.Append(value);
            });

            state.Append(true);
            Task.Run(monitor.Poll);
            Assert.True(inHandler.Wait(TimeSpan.FromSeconds(5)), "the handler was never called");

            using var stopReturned = new SemaphoreSlim(0);
            Task.Run(() =>
            {
                monitor.Stop();
                stopReturned.Release();
            });
            Assert.False(stopReturned.Wait(TimeSpan.FromMilliseconds(100)), "Stop() must wait for the handler call that is running");

            releaseHandler.Release();
            Assert.True(stopReturned.Wait(TimeSpan.FromSeconds(5)), "Stop() never returned");
            Assert.Equal(new[] { true }, finished.Value);
        }

        [Fact]
        public void StartAfterStopNeverCallsTheHandler()
        {
            var monitor = new MatchedSubscriptionsMonitor(() => true, Hour);
            monitor.Stop();
            var seen = new Recorder<bool>();
            monitor.Start(seen.Append);
            monitor.Poll();
            Assert.Empty(seen.Value);
        }

        [Fact]
        public void HandlerMayReRegisterFromItsOwnCallback()
        {
            var monitor = new MatchedSubscriptionsMonitor(() => true, Hour);
            var second = new Recorder<bool>();
            var done = Task.Run(() => monitor.Start(_ => monitor.Start(second.Append)));
            Assert.True(done.Wait(TimeSpan.FromSeconds(5)), "re-registering from the handler deadlocked");
            Assert.Equal(new[] { true }, second.Value);
            monitor.Stop();
        }

        [Fact]
        public void HandlerMayStopTheMonitorFromItsOwnCallback()
        {
            var monitor = new MatchedSubscriptionsMonitor(() => true, Hour);
            var done = Task.Run(() => monitor.Start(_ => monitor.Stop()));
            Assert.True(done.Wait(TimeSpan.FromSeconds(5)), "stopping from the handler deadlocked");
            var seen = new Recorder<bool>();
            monitor.Start(seen.Append);
            Assert.Empty(seen.Value);
        }

        /// <summary>A read source whose first call returns false at once; later calls block until released, then return true.</summary>
        private sealed class GatedReader
        {
            public readonly SemaphoreSlim Entered = new SemaphoreSlim(0);
            public readonly SemaphoreSlim Release = new SemaphoreSlim(0);
            private int _calls;

            public bool Read()
            {
                if (Interlocked.Increment(ref _calls) == 1) return false;
                Entered.Release();
                Release.Wait(TimeSpan.FromSeconds(10));
                return true;
            }
        }
    }

    /// <summary>Ros2Context.TopicGraphAsync groups a session's publishers by topic name and type and sorts them.</summary>
    public class TopicGraphTests
    {
        private static GraphPublisherEndpoint Endpoint(string topic, string type = "std_msgs/msg/String",
            TransportReliability reliability = TransportReliability.Reliable,
            TransportDurability durability = TransportDurability.Volatile, string node = "talker", string ns = "/") =>
            new GraphPublisherEndpoint(topic, type, reliability, durability, node, ns);

        private static Task<Ros2Context> Context(MockTransportSession session) =>
            Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/m:7447"), session);

        private static EndpointQos Q(QosReliability r, QosDurability d, string node, string ns) => new EndpointQos(r, d, node, ns);

        [Fact]
        public async Task GroupsByNameAndTypeAndSorts()
        {
            var session = new MockTopicGraphSession
            {
                Endpoints = new List<GraphPublisherEndpoint>
                {
                    Endpoint("/scan", "sensor_msgs/msg/LaserScan", TransportReliability.BestEffort, node: "lidar", ns: "/b"),
                    Endpoint("/map", "nav_msgs/msg/OccupancyGrid", TransportReliability.Reliable, TransportDurability.TransientLocal, node: "map_server"),
                    Endpoint("/scan", "sensor_msgs/msg/LaserScan", TransportReliability.Reliable, node: "lidar", ns: "/a"),
                    Endpoint("/chatter", node: "z_talker"),
                    Endpoint("/chatter", node: "talker", ns: "/ns"),
                    Endpoint("/chatter", reliability: TransportReliability.BestEffort, durability: TransportDurability.TransientLocal, node: "talker"),
                    Endpoint("/chatter", reliability: TransportReliability.BestEffort, durability: TransportDurability.Volatile, node: "talker"),
                    Endpoint("/chatter", reliability: TransportReliability.Reliable, durability: TransportDurability.TransientLocal, node: "talker"),
                    // A second publisher with the same node and QoS is kept.
                    Endpoint("/chatter", reliability: TransportReliability.Reliable, durability: TransportDurability.TransientLocal, node: "talker"),
                },
            };
            var ctx = await Context(session);
            var graph = await ctx.TopicGraphAsync().WithTimeout();

            var expected = new[]
            {
                new TopicInfo("/chatter", "std_msgs/msg/String", new[]
                {
                    Q(QosReliability.Reliable, QosDurability.TransientLocal, "talker", "/"),
                    Q(QosReliability.Reliable, QosDurability.TransientLocal, "talker", "/"),
                    Q(QosReliability.BestEffort, QosDurability.Volatile, "talker", "/"),
                    Q(QosReliability.BestEffort, QosDurability.TransientLocal, "talker", "/"),
                    Q(QosReliability.Reliable, QosDurability.Volatile, "z_talker", "/"),
                    Q(QosReliability.Reliable, QosDurability.Volatile, "talker", "/ns"),
                }),
                new TopicInfo("/map", "nav_msgs/msg/OccupancyGrid", new[]
                {
                    Q(QosReliability.Reliable, QosDurability.TransientLocal, "map_server", "/"),
                }),
                new TopicInfo("/scan", "sensor_msgs/msg/LaserScan", new[]
                {
                    Q(QosReliability.Reliable, QosDurability.Volatile, "lidar", "/a"),
                    Q(QosReliability.BestEffort, QosDurability.Volatile, "lidar", "/b"),
                }),
            };
            Assert.Equal(expected, graph);
            await ctx.ShutdownAsync().WithTimeout();
        }

        /// <summary>A name published with two types gives two entries, sorted by type.</summary>
        [Fact]
        public async Task TwoTypesOnOneNameGiveTwoEntries()
        {
            var session = new MockTopicGraphSession
            {
                Endpoints = new List<GraphPublisherEndpoint>
                {
                    Endpoint("/data", "std_msgs/msg/String", node: "b"),
                    Endpoint("/data", "std_msgs/msg/Int32", node: "a"),
                },
            };
            var ctx = await Context(session);
            var graph = await ctx.TopicGraphAsync().WithTimeout();
            Assert.Equal(new[] { "/data", "/data" }, graph.Select(t => t.Name));
            Assert.Equal(new[] { "std_msgs/msg/Int32", "std_msgs/msg/String" }, graph.Select(t => t.TypeName));
            Assert.Equal(new[] { new[] { "a" }, new[] { "b" } }, graph.Select(t => t.Publishers.Select(p => p.NodeName).ToArray()));
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task UnknownNodeStringsAreKept()
        {
            var session = new MockTopicGraphSession
            {
                Endpoints = new List<GraphPublisherEndpoint>
                {
                    Endpoint("/rt", node: GraphPublisherEndpoint.UnknownNodeName, ns: GraphPublisherEndpoint.UnknownNodeNamespace),
                },
            };
            var ctx = await Context(session);
            var graph = await ctx.TopicGraphAsync().WithTimeout();
            Assert.Equal("_NODE_NAME_UNKNOWN_", graph.First().Publishers.First().NodeName);
            Assert.Equal("_NODE_NAMESPACE_UNKNOWN_", graph.First().Publishers.First().NodeNamespace);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task EmptyGraph()
        {
            var ctx = await Context(new MockTopicGraphSession());
            Assert.Empty(await ctx.TopicGraphAsync().WithTimeout());
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task SessionErrorsPassThrough()
        {
            var session = new MockTopicGraphSession();
            var ctx = await Context(session);
            foreach (var error in new[] { TransportException.SessionUnhealthy("slow router"), TransportException.NotConnected() })
            {
                session.GraphError = error;
                var thrown = await Assert.ThrowsAsync<TransportException>(() => ctx.TopicGraphAsync().WithTimeout());
                Assert.Equal(error.Message, thrown.Message);
            }
            Assert.Equal(2, session.GraphCalls);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public async Task SessionWithoutGraphSupportThrowsUnsupportedFeature()
        {
            var ctx = await Context(new MockTransportSession());
            var e = await Assert.ThrowsAsync<TransportException>(() => ctx.TopicGraphAsync().WithTimeout());
            Assert.Equal(TransportErrorKind.UnsupportedFeature, e.Kind);
            Assert.Equal("topic graph", e.Detail);
            await ctx.ShutdownAsync().WithTimeout();
        }

        [Fact]
        public void PublicInitializersAndEquality()
        {
            var qos = Q(QosReliability.Reliable, QosDurability.Volatile, "n", "/");
            Assert.Equal(qos, Q(QosReliability.Reliable, QosDurability.Volatile, "n", "/"));
            Assert.NotEqual(qos, Q(QosReliability.BestEffort, QosDurability.Volatile, "n", "/"));
            var topic = new TopicInfo("/t", "std_msgs/msg/String", new[] { qos });
            Assert.Equal(topic, new TopicInfo("/t", "std_msgs/msg/String", new[] { qos }));
            Assert.NotEqual(topic, new TopicInfo("/t", "std_msgs/msg/String", Array.Empty<EndpointQos>()));
        }
    }
}
