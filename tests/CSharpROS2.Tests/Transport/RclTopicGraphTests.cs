// Port of swift-ros2 Tests/SwiftROS2TransportTests/RclTopicGraphTests.swift
// The topic graph of an RCL session over MockRclClient: rmw QoS values mapped to the graph's
// reliability and durability, the internal graph node and its lifetime, and snapshot serialization.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class RclTopicGraphTests
    {
        // rmw_qos_reliability_policy_e / rmw_qos_durability_policy_e values.
        private const int SystemDefault = 0;
        private const int Reliable = 1;
        private const int BestEffort = 2;
        private const int Unknown = 3;
        private const int BestAvailable = 4;
        private const int TransientLocal = 1;
        private const int Volatile = 2;

        private const string GraphNode = "node:_swift_ros2_graph";

        private static async Task<RclTransportSession> OpenSession(MockRclClient client)
        {
            var session = new RclTransportSession(client);
            await session.OpenAsync(TransportConfig.Rcl(0));
            return session;
        }

        private static RclGraphPublisherRecord Record(string topic, string type = "std_msgs/msg/String",
            int reliability = Reliable, int durability = Volatile, string node = "talker", string ns = "/") =>
            new RclGraphPublisherRecord(topic, type, reliability, durability, node, ns);

        private static async Task<TransportException> AssertTransportErrorAsync(TransportErrorKind kind, Func<Task> action)
        {
            var e = await Assert.ThrowsAsync<TransportException>(action);
            Assert.Equal(kind, e.Kind);
            return e;
        }

        private static Task AssertNotConnected(RclTransportSession session) =>
            AssertTransportErrorAsync(TransportErrorKind.NotConnected, () => session.PublisherEndpointsAsync());

        [Fact]
        public void RmwConstantsMatchTheRmwEnums()
        {
            Assert.Equal(Reliable, RclGraphPublisherRecord.RmwReliabilityReliable);
            Assert.Equal(TransientLocal, RclGraphPublisherRecord.RmwDurabilityTransientLocal);
        }

        [Fact]
        public async Task OnlyReliableReadsAsReliable()
        {
            var client = new MockRclClient
            {
                GraphRecords = new[] { SystemDefault, Reliable, BestEffort, Unknown, BestAvailable, 99, -1 }
                    .Select(v => Record($"/r{v}", reliability: v)).ToList(),
            };
            var session = await OpenSession(client);

            var endpoints = await session.PublisherEndpointsAsync();

            var reliability = endpoints.ToDictionary(e => e.TopicName, e => e.Reliability);
            Assert.Equal(new Dictionary<string, TransportReliability>
            {
                ["/r0"] = TransportReliability.BestEffort, ["/r1"] = TransportReliability.Reliable,
                ["/r2"] = TransportReliability.BestEffort, ["/r3"] = TransportReliability.BestEffort,
                ["/r4"] = TransportReliability.BestEffort, ["/r99"] = TransportReliability.BestEffort,
                ["/r-1"] = TransportReliability.BestEffort,
            }, reliability);
        }

        [Fact]
        public async Task OnlyTransientLocalReadsAsTransientLocal()
        {
            var client = new MockRclClient
            {
                GraphRecords = new[] { SystemDefault, TransientLocal, Volatile, Unknown, BestAvailable, 99 }
                    .Select(v => Record($"/d{v}", durability: v)).ToList(),
            };
            var session = await OpenSession(client);

            var endpoints = await session.PublisherEndpointsAsync();

            var durability = endpoints.ToDictionary(e => e.TopicName, e => e.Durability);
            Assert.Equal(new Dictionary<string, TransportDurability>
            {
                ["/d0"] = TransportDurability.Volatile, ["/d1"] = TransportDurability.TransientLocal,
                ["/d2"] = TransportDurability.Volatile, ["/d3"] = TransportDurability.Volatile,
                ["/d4"] = TransportDurability.Volatile, ["/d99"] = TransportDurability.Volatile,
            }, durability);
        }

        [Fact]
        public async Task NamesTypesAndNodesPassThroughInOrder()
        {
            var client = new MockRclClient
            {
                GraphRecords = new List<RclGraphPublisherRecord>
                {
                    Record("/graph_ns/map", "nav_msgs/msg/OccupancyGrid", durability: TransientLocal,
                        node: "graph_pub", ns: "/graph_ns"),
                    Record("/fibonacci/_action/feedback", "example_interfaces/action/Fibonacci_FeedbackMessage",
                        node: "graph_pub", ns: "/graph_ns"),
                    // Two types on one name are two endpoints.
                    Record("/chatter", "std_msgs/msg/String"),
                    Record("/chatter", "std_msgs/msg/Int32"),
                    // rmw's strings for a writer it cannot attribute are kept as they are.
                    Record("/raw", reliability: BestEffort, node: GraphPublisherEndpoint.UnknownNodeName,
                        ns: GraphPublisherEndpoint.UnknownNodeNamespace),
                },
            };
            var session = await OpenSession(client);

            var endpoints = await session.PublisherEndpointsAsync();

            Assert.Equal(new[]
            {
                new GraphPublisherEndpoint("/graph_ns/map", "nav_msgs/msg/OccupancyGrid", TransportReliability.Reliable,
                    TransportDurability.TransientLocal, "graph_pub", "/graph_ns"),
                new GraphPublisherEndpoint("/fibonacci/_action/feedback",
                    "example_interfaces/action/Fibonacci_FeedbackMessage", TransportReliability.Reliable,
                    TransportDurability.Volatile, "graph_pub", "/graph_ns"),
                new GraphPublisherEndpoint("/chatter", "std_msgs/msg/String", TransportReliability.Reliable,
                    TransportDurability.Volatile, "talker", "/"),
                new GraphPublisherEndpoint("/chatter", "std_msgs/msg/Int32", TransportReliability.Reliable,
                    TransportDurability.Volatile, "talker", "/"),
                new GraphPublisherEndpoint("/raw", "std_msgs/msg/String", TransportReliability.BestEffort,
                    TransportDurability.Volatile, "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"),
            }, endpoints);
        }

        [Fact]
        public async Task FirstCallCreatesOneGraphNodeAndLaterCallsReuseIt()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            Assert.Empty(client.NodesCreated); // open() must not create the graph node

            await session.PublisherEndpointsAsync();
            await session.PublisherEndpointsAsync();

            Assert.Equal(new[] { "_swift_ros2_graph" }, client.NodesCreated.Select(n => n.Name));
            Assert.Equal(new[] { "/" }, client.NodesCreated.Select(n => n.Namespace));
            var graphNode = client.NodeHandles[0];
            Assert.Equal(2, client.GraphQueryNodes.Count);
            Assert.All(client.GraphQueryNodes, n => Assert.Same(graphNode, n));
        }

        [Fact]
        public async Task EntitiesNeverBindToTheGraphNode()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            session.RegisterNode("imu_node", "/ios");
            await session.PublisherEndpointsAsync();

            // The unnamed path falls back to the last-registered node: the user's, not the graph node.
            var publisher = session.CreatePublisher("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData);

            var userNode = client.NodeHandles.First(n => n.Name == "imu_node");
            Assert.True(publisher.IsActive);
            Assert.Same(userNode, client.PublisherHandles[0].Node);
        }

        [Fact]
        public async Task CloseDestroysTheGraphNodeBeforeTheContext()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            session.RegisterNode("imu_node", "/ios");
            await session.PublisherEndpointsAsync();

            session.Close();

            var events = client.TeardownEvents;
            var graphIndex = events.IndexOf(GraphNode);
            var contextIndex = events.IndexOf("context");
            Assert.True(graphIndex >= 0 && contextIndex >= 0);
            Assert.True(graphIndex < contextIndex);
            Assert.Equal(1, events.Count(e => e == GraphNode));
        }

        [Fact]
        public async Task CloseWithoutASnapshotCreatesNoGraphNode()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);

            session.Close();

            Assert.DoesNotContain(GraphNode, client.TeardownEvents);
        }

        [Fact]
        public async Task NotConnectedBeforeOpenAndAfterClose()
        {
            var client = new MockRclClient();
            var session = new RclTransportSession(client);
            await AssertNotConnected(session);

            await session.OpenAsync(TransportConfig.Rcl(0));
            await session.PublisherEndpointsAsync();
            session.Close();

            await AssertNotConnected(session);
            Assert.Single(client.NodesCreated); // a closed session must not create a graph node again
        }

        [Fact]
        public async Task ReopenedSessionCreatesAFreshGraphNode()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            await session.PublisherEndpointsAsync();
            session.Close();

            await session.OpenAsync(TransportConfig.Rcl(0));
            await session.PublisherEndpointsAsync();

            Assert.Equal(new[] { "_swift_ros2_graph", "_swift_ros2_graph" }, client.NodesCreated.Select(n => n.Name));
            Assert.Same(client.NodeHandles.Last(), client.GraphQueryNodes.Last());
        }

        [Fact]
        public async Task GraphNodeCreationFailureIsSessionUnhealthyAndRetried()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            client.CreateNodeShouldThrow = TransportException.ConnectionFailed("rcl_node_init failed");

            var e = await AssertTransportErrorAsync(TransportErrorKind.SessionUnhealthy,
                () => session.PublisherEndpointsAsync());
            Assert.Contains("graph node", e.Detail);

            client.CreateNodeShouldThrow = null;
            await session.PublisherEndpointsAsync();
            Assert.Equal(new[] { "_swift_ros2_graph" }, client.NodesCreated.Select(n => n.Name));
        }

        [Fact]
        public async Task ClientTransportErrorPassesThrough()
        {
            var client = new MockRclClient
            {
                GraphPublishersShouldThrow = TransportException.SessionUnhealthy("rcl graph query failed: boom"),
            };
            var session = await OpenSession(client);

            var e = await AssertTransportErrorAsync(TransportErrorKind.SessionUnhealthy,
                () => session.PublisherEndpointsAsync());
            Assert.Equal("rcl graph query failed: boom", e.Detail);
        }

        private sealed class Boom : Exception
        {
        }

        [Fact]
        public async Task OtherClientErrorsMapToSessionUnhealthy()
        {
            var client = new MockRclClient { GraphPublishersShouldThrow = new Boom() };
            var session = await OpenSession(client);

            var e = await AssertTransportErrorAsync(TransportErrorKind.SessionUnhealthy,
                () => session.PublisherEndpointsAsync());
            Assert.True(e.IsRecoverable);
        }

        [Fact]
        public async Task CloseWaitsForASnapshotInFlight()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            using var entered = new SemaphoreSlim(0);
            using var release = new SemaphoreSlim(0);
            client.OnGraphPublishers = () =>
            {
                entered.Release();
                release.Wait();
            };
            var snapshot = session.PublisherEndpointsAsync();
            Assert.True(await entered.WaitAsync(TimeSpan.FromSeconds(5)));

            using var closed = new SemaphoreSlim(0);
            _ = Task.Run(() =>
            {
                try { session.Close(); } catch { }
                closed.Release();
            });
            // Close() marks the session closed at once but must not destroy the graph node or the
            // context under the running snapshot.
            Assert.False(await closed.WaitAsync(TimeSpan.FromMilliseconds(300)));
            Assert.False(session.IsConnected);
            Assert.DoesNotContain(GraphNode, client.TeardownEvents);
            Assert.DoesNotContain("context", client.TeardownEvents);

            release.Release();
            Assert.True(await closed.WaitAsync(TimeSpan.FromSeconds(5)));
            await snapshot;
            var events = client.TeardownEvents;
            var graphIndex = events.IndexOf(GraphNode);
            var contextIndex = events.IndexOf("context");
            Assert.True(graphIndex >= 0 && graphIndex < contextIndex);
        }

        [Fact]
        public async Task SnapshotsNeverOverlap()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            var running = 0;
            var maxRunning = 0;
            var probeLock = new object();
            client.OnGraphPublishers = () =>
            {
                lock (probeLock) maxRunning = Math.Max(maxRunning, ++running);
                Thread.Sleep(5);
                lock (probeLock) running--;
            };

            await Task.WhenAll(Enumerable.Range(0, 16).Select(_ => Task.Run(() => session.PublisherEndpointsAsync())));

            Assert.Equal(1, maxRunning);
            Assert.Equal(16, client.GraphQueryNodes.Count);
            Assert.Single(client.NodesCreated);
        }

        /// <summary>
        /// Adapted: Swift checks the snapshot runs on its labelled dispatch queue. The C# port has no
        /// dedicated queue (snapshots run on the thread pool, serialized by the graph lock), so this checks
        /// the observable part: the snapshot runs off the caller's thread — the call returns while the
        /// rcl query is still blocked.
        /// </summary>
        [Fact]
        public async Task SnapshotRunsOffTheCallersThread()
        {
            var client = new MockRclClient();
            var session = await OpenSession(client);
            using var release = new SemaphoreSlim(0);
            client.OnGraphPublishers = () => release.Wait();

            var snapshot = session.PublisherEndpointsAsync(); // must not block on the held query
            Assert.False(snapshot.IsCompleted);

            release.Release();
            await snapshot;
        }
    }
}
