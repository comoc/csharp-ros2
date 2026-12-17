// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclInterfaceTypesupportGateTests.swift
// A service or action type missing from the bundled srv / action registry throws the same
// UnsupportedFeature a topic of an unbundled type throws, on every rmw (services and actions have no
// raw-CDR fallback).

using System;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclInterfaceTypesupportGateTests
    {
        private const string AbsentService = "foo_msgs/srv/Bar";
        private const string AbsentAction = "foo_msgs/action/Bar";

        private static void AssertUnsupported(Action body, string typeName)
        {
            var e = Assert.Throws<TransportException>(body);
            Assert.Equal(TransportErrorKind.UnsupportedFeature, e.Kind);
            Assert.Contains(typeName, e.Detail);
        }

        private static void AssertInvalidNode(Action body)
        {
            var e = Assert.Throws<TransportException>(body);
            Assert.Equal(TransportErrorKind.SubscriberCreationFailed, e.Kind);
            Assert.Contains("invalid node handle", e.Detail);
        }

        private static void ServiceServer(string type) =>
            new RclClient().CreateServiceServer(new FakeNodeHandle(), type, "/gate_srv", TransportQoS.Default, (_, __) => { });

        private static void ServiceClient(string type) =>
            new RclClient().CreateServiceClient(new FakeNodeHandle(), type, "/gate_srv", TransportQoS.Default, (_, __) => { });

        private static void ActionServer(string type) =>
            new RclClient().CreateActionServer(new FakeNodeHandle(), type, "/gate_action", TransportQoS.Default,
                new RclActionServerCallbacks((_, __) => { }, (_, __) => { }, (_, __) => { }));

        private static void ActionClient(string type) =>
            new RclClient().CreateActionClient(new FakeNodeHandle(), type, "/gate_action", TransportQoS.Default,
                new RclActionClientCallbacks((_, __) => { }, (_, __) => { }, (_, __) => { }, _ => { }, _ => { }));

        [RclFact]
        public void TestUnbundledServiceTypeThrowsUnsupportedFeature()
        {
            AssertUnsupported(() => ServiceServer(AbsentService), AbsentService);
            AssertUnsupported(() => ServiceClient(AbsentService), AbsentService);
        }

        [RclFact]
        public void TestUnbundledActionTypeThrowsUnsupportedFeature()
        {
            AssertUnsupported(() => ActionServer(AbsentAction), AbsentAction);
            AssertUnsupported(() => ActionClient(AbsentAction), AbsentAction);
        }

        [RclFact]
        public void TestBundledTypesPassTheGate()
        {
            // A bundled type gets past the gate and fails on the fake node handle.
            const string service = "example_interfaces/srv/AddTwoInts";
            const string action = "example_interfaces/action/Fibonacci";
            AssertInvalidNode(() => ServiceServer(service));
            AssertInvalidNode(() => ServiceClient(service));
            AssertInvalidNode(() => ActionServer(action));
            AssertInvalidNode(() => ActionClient(action));
        }
    }
}
