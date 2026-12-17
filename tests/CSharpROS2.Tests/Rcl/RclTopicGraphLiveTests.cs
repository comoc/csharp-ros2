// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclTopicGraphLiveTests.swift
// Deviations: driven at the transport-session level (RclTransportSession.PublisherEndpointsAsync)
// rather than through ROS2Context.topicGraph(); the signal-mask assertions (#290, POSIX
// sigprocmask) do not apply on Windows and are dropped, like RclSignalMaskTests.

using System;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    /// <summary>The QoS values <c>crcl_graph_snapshot</c> reports are the ones the RCL session maps.</summary>
    public sealed class RclGraphConstantsTests
    {
        [Fact]
        public void TestRmwConstantsMatchTheBridge()
        {
            // CRCL_RMW_RELIABILITY_RELIABLE / CRCL_RMW_DURABILITY_TRANSIENT_LOCAL in rcl_bridge.h.
            Assert.Equal(1, RclGraphPublisherRecord.RmwReliabilityReliable);
            Assert.Equal(1, RclGraphPublisherRecord.RmwDurabilityTransientLocal);
        }
    }

    /// <summary>
    /// The topic graph against a real rcl + rmw_cyclonedds_cpp context. Domain 76 is used by no
    /// other test.
    /// </summary>
    [Collection(RclNativeCollection.Name)]
    public sealed class RclTopicGraphLiveTests
    {
        [RclLiveFact]
        public async Task TestListsOwnPublishersWithQoSAndNode()
        {
            var session = new RclTransportSession(new RclClient());
            await session.OpenAsync(TransportConfig.Rcl(76));
            try
            {
                // Read the graph before any node exists: this creates the graph node.
                await session.PublisherEndpointsAsync();
                session.RegisterNode("graph_live", "/graph_live");
                var latched = session.CreatePublisher("/graph_live/latched", "std_msgs/msg/String", null,
                    new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal,
                        TransportHistory.KeepLast(1)));
                var imu = session.CreatePublisher("/graph_live/imu", "sensor_msgs/msg/Imu", null,
                    new TransportQoS(TransportReliability.BestEffort, TransportDurability.Volatile,
                        TransportHistory.KeepLast(5)));

                var graph = await session.PublisherEndpointsAsync();
                var clock = Stopwatch.StartNew();
                while (clock.Elapsed < TimeSpan.FromSeconds(15))
                {
                    graph = await session.PublisherEndpointsAsync();
                    var names = graph.Select(e => e.TopicName).ToList();
                    if (names.Contains("/graph_live/latched") && names.Contains("/graph_live/imu")) break;
                    await Task.Delay(100);
                }
                GC.KeepAlive(latched);
                GC.KeepAlive(imu);


                var only = Assert.Single(graph, e => e.TopicName == "/graph_live/latched");
                Assert.Equal("std_msgs/msg/String", only.TypeName);
                Assert.Equal(TransportReliability.Reliable, only.Reliability);
                Assert.Equal(TransportDurability.TransientLocal, only.Durability);
                Assert.Equal("graph_live", only.NodeName);
                Assert.Equal("/graph_live", only.NodeNamespace);

                var imuEp = Assert.Single(graph, e => e.TopicName == "/graph_live/imu");
                Assert.Equal("sensor_msgs/msg/Imu", imuEp.TypeName);
                Assert.Equal(TransportReliability.BestEffort, imuEp.Reliability);
                Assert.Equal(TransportDurability.Volatile, imuEp.Durability);
                Assert.Equal("graph_live", imuEp.NodeName);

                // The graph node itself publishes nothing.
                Assert.DoesNotContain(graph, e => e.NodeName == RclTransportSession.GraphNodeName);
            }
            finally
            {
                session.Close();
            }
            var e2 = await Assert.ThrowsAsync<TransportException>(() => session.PublisherEndpointsAsync());
            Assert.Equal(TransportErrorKind.NotConnected, e2.Kind);
        }
    }
}
