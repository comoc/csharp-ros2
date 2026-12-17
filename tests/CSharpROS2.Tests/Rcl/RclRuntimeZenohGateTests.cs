// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclRuntimeZenohGateTests.swift
// The rmw is selected at RUNTIME from the transport type, so a zenoh-backed rcl context can be
// opened. A marshal-registry miss there must NOT fall back to the route-(b) raw-CDR CycloneDDS
// sibling (silent data loss): the gate keys on the captured context transport.

using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclRuntimeZenohGateTests
    {
        private const string AbsentType = "foo_msgs/msg/Bar";

        /// <summary>
        /// Capture a Zenoh transport intent WITHOUT starting rmw: the non-embeddable locator fails
        /// CreateContext after the transport type is captured but before any rcl call.
        /// </summary>
        private static RclClient MakeZenohBackedClient()
        {
            var client = new RclClient();
            var e = Assert.Throws<TransportException>(() => client.CreateContext(
                87, TransportType.Zenoh, new string[0], null, "tcp/127.0.0.1:7447\"oops"));
            Assert.Equal(TransportErrorKind.InvalidConfiguration, e.Kind);
            return client;
        }

        private static void AssertRegistryMissError(TransportException e)
        {
            Assert.Equal(TransportErrorKind.UnsupportedFeature, e.Kind);
            Assert.Contains(AbsentType, e.Detail);
        }

        [RclFact]
        public void TestCreatePublisherThrowsOnRegistryMissWhenZenohBacked()
        {
            var client = MakeZenohBackedClient();
            AssertRegistryMissError(Assert.Throws<TransportException>(() => client.CreatePublisher(
                new FakeNodeHandle(), AbsentType, null, "/gate_pub", TransportQoS.SensorData)));
        }

        [RclFact]
        public void TestCreateSubscriptionThrowsOnRegistryMissWhenZenohBacked()
        {
            var client = MakeZenohBackedClient();
            AssertRegistryMissError(Assert.Throws<TransportException>(() => client.CreateSubscription(
                new FakeNodeHandle(), AbsentType, null, "/gate_sub", TransportQoS.SensorData, (_, __) => { })));
        }

        [RclFact]
        public void TestBundledTypePassesRuntimeGate()
        {
            // A bundled type gets past the gate and fails on the (fake) node handle instead.
            var client = MakeZenohBackedClient();
            var e = Assert.Throws<TransportException>(() => client.CreatePublisher(
                new FakeNodeHandle(), "sensor_msgs/msg/Imu", null, "/gate_bundled", TransportQoS.SensorData));
            Assert.Equal(TransportErrorKind.PublisherCreationFailed, e.Kind);
            Assert.Contains("invalid node handle", e.Detail);
        }

        [RclFact]
        public void TestRequireBundledTypesupportIsAvailableOutsideZenohVariant()
        {
            RclClient.RequireBundledTypesupport("sensor_msgs/msg/Imu");
        }
    }
}
