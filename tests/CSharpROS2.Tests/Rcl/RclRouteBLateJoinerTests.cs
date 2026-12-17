// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclRouteBLateJoinerTests.swift
// (Swift compiles it out on Windows; this port runs it on the Windows runtime-rmw build.)

using System.Collections.Generic;
using System.Threading;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    /// <summary>
    /// A route-(b) subscription (a type in no marshal registry, read by RclClient's raw-CDR reader
    /// below rmw) that is transient-local and created after a route-(b) publisher in the same
    /// context published gets the cached sample before CreateSubscription returns, exactly once.
    /// Domain 81 is used by no other test (rmw_cyclonedds_cpp creates a domain once per id and
    /// process, and a wire DDS session never deletes the domain it created).
    /// </summary>
    [Collection(RclNativeCollection.Name)]
    public sealed class RclRouteBLateJoinerTests
    {
        [RclLiveFact]
        public void TestLateTransientLocalRouteBSubscriptionGetsTheCachedSampleOnce()
        {
            var client = new RclClient();
            client.CreateContext(81, TransportType.Dds, new string[0], null, null);
            try
            {
                var node = client.CreateNode("route_b_late_joiner_test", "/");
                try
                {
                    // In no marshal registry, so both endpoints take route (b).
                    const string type = "swift_ros2_test_msgs/msg/Blob";
                    const string topic = "/swift_ros2_route_b_late_joiner";
                    var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal,
                        TransportHistory.KeepLast(1));
                    var publisher = client.CreatePublisher(node, type, null, topic, qos);
                    try
                    {
                        var sample = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x68, 0x69, 0x00, 0x00 };
                        client.PublishSerialized(publisher, sample);

                        var received = new List<byte[]>();
                        var subscription = client.CreateSubscription(node, type, null, topic, qos, (data, _) =>
                        {
                            lock (received) received.Add(data);
                        });
                        try
                        {
                            lock (received)
                            {
                                Assert.Single(received); // delivered before CreateSubscription returned
                                Assert.Equal(sample, received[0]);
                            }
                            Thread.Sleep(300);
                            lock (received) Assert.Single(received); // and not again
                        }
                        finally
                        {
                            client.DestroySubscription(subscription);
                        }
                    }
                    finally
                    {
                        publisher.Close();
                    }
                }
                finally
                {
                    client.DestroyNode(node);
                }
            }
            finally
            {
                client.DestroyContext();
            }
        }
    }
}
