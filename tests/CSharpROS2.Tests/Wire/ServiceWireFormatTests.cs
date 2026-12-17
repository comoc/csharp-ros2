// Port of swift-ros2 Tests/SwiftROS2WireTests/ServiceWireFormatTests.swift
// Golden tests for the service-shaped wire format helpers (Zenoh service key expression,
// SS / SC liveliness tokens, DDS rq / rr topic names, service request/response type names).

using CSharpROS2.Messages;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Wire
{
    public class ServiceWireFormatTests
    {
        // MARK: - DDS service type names

        [Fact]
        public void DDSServiceRequestTypeName()
        {
            Assert.Equal("example_interfaces::srv::dds_::AddTwoInts_Request_",
                TypeNameConverter.ToDDSServiceRequestTypeName("example_interfaces/srv/AddTwoInts"));
            Assert.Equal("std_srvs::srv::dds_::Trigger_Request_",
                TypeNameConverter.ToDDSServiceRequestTypeName("std_srvs/srv/Trigger"));
        }

        [Fact]
        public void DDSServiceResponseTypeName()
        {
            Assert.Equal("example_interfaces::srv::dds_::AddTwoInts_Response_",
                TypeNameConverter.ToDDSServiceResponseTypeName("example_interfaces/srv/AddTwoInts"));
            Assert.Equal("std_srvs::srv::dds_::Trigger_Response_",
                TypeNameConverter.ToDDSServiceResponseTypeName("std_srvs/srv/Trigger"));
        }

        // MARK: - Zenoh service key expressions (service type, as rmw_zenoh_cpp)

        /// `std_srvs/srv/Trigger`'s service type hash.
        internal const string TriggerServiceHash = "RIHS01_eeff2cd6fa5ad9d27cdf4dec64818317839b62f212a91e6b5304b634b2062c5f";

        [Fact]
        public void ServiceKeyUsesServiceTypeAndHashOnHashedDistros()
        {
            foreach (var distro in new[] { Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical, Ros2Distro.Rolling })
            {
                var key = new ZenohWireCodec(distro).MakeServiceKeyExpr(123, "/e2e", "trigger", "std_srvs/srv/Trigger",
                    TriggerServiceHash);
                Assert.Equal($"123/e2e/trigger/std_srvs::srv::dds_::Trigger_/{TriggerServiceHash}", key);
            }
        }

        [Fact]
        public void HumbleServiceKeyUsesServiceTypeAndPlaceholder()
        {
            var key = new ZenohWireCodec(Ros2Distro.Humble).MakeServiceKeyExpr(123, "/", "/trigger", "std_srvs/srv/Trigger",
                TriggerServiceHash);
            Assert.Equal("123/trigger/std_srvs::srv::dds_::Trigger_/TypeHashNotSupported", key);
        }

        [Fact]
        public void ServiceKeyOmitsMissingHashOnJazzy()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeServiceKeyExpr(0, "", "trigger", "std_srvs/srv/Trigger", null);
            Assert.Equal("0/trigger/std_srvs::srv::dds_::Trigger_", key);
        }

        [Fact]
        public void ServiceKeyExpressionStripsLeadingSlashFromServiceName()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var withSlash = codec.MakeServiceKeyExpr(0, "", "/trigger", "std_srvs/srv/Trigger", "RIHS01_aaa");
            var withoutSlash = codec.MakeServiceKeyExpr(0, "", "trigger", "std_srvs/srv/Trigger", "RIHS01_aaa");
            Assert.Equal(withoutSlash, withSlash);
            Assert.Equal("0/trigger/std_srvs::srv::dds_::Trigger_/RIHS01_aaa", withSlash);
        }

        [Fact]
        public void ServiceKeyExpressionStripsLeadingSlashAndKeepsNamespace()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeServiceKeyExpr(0, "/ios", "/trigger", "std_srvs/srv/Trigger",
                "RIHS01_aaa");
            Assert.Equal("0/ios/trigger/std_srvs::srv::dds_::Trigger_/RIHS01_aaa", key);
        }

        [Fact]
        public void ParameterServiceKey()
        {
            const string hash = "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d";
            var key = new ZenohWireCodec(Ros2Distro.Lyrical).MakeServiceKeyExpr(123, "/e2e_srv",
                "swift_node/list_parameters", "rcl_interfaces/srv/ListParameters", hash);
            Assert.Equal($"123/e2e_srv/swift_node/list_parameters/rcl_interfaces::srv::dds_::ListParameters_/{hash}", key);
            var humbleKey = new ZenohWireCodec(Ros2Distro.Humble).MakeServiceKeyExpr(123, "/e2e_srv",
                "swift_node/list_parameters", "rcl_interfaces/srv/ListParameters", null);
            Assert.Equal(
                "123/e2e_srv/swift_node/list_parameters/rcl_interfaces::srv::dds_::ListParameters_/TypeHashNotSupported",
                humbleKey);
        }

        // MARK: - Zenoh entity liveliness tokens

        [Fact]
        public void ServiceServerTokenMatchesRmwZenoh()
        {
            var qos = QoSPolicy.ServicesDefault;
            foreach (var distro in new[] { Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical, Ros2Distro.Rolling })
            {
                var token = new ZenohWireCodec(distro).MakeEntityLivelinessToken("SS", 123, "aabb", "7", "9", "/e2e_srv",
                    "swift_node", "/e2e_srv/trigger", "std_srvs::srv::dds_::Trigger_", TriggerServiceHash, qos);
                Assert.Equal(
                    "@ros2_lv/123/aabb/7/9/SS/%/%e2e_srv/swift_node/%e2e_srv%trigger/std_srvs::srv::dds_::Trigger_/"
                    + $"{TriggerServiceHash}/{qos.ToKeyExpr()}",
                    token);
            }
        }

        [Fact]
        public void HumbleServiceClientTokenUsesPlaceholder()
        {
            var qos = QoSPolicy.ServicesDefault;
            var token = new ZenohWireCodec(Ros2Distro.Humble).MakeEntityLivelinessToken("SC", 123, "aabb", "1", "3", "/",
                "swift_node", "/trigger", "std_srvs::srv::dds_::Trigger_", TriggerServiceHash, qos);
            Assert.Equal(
                "@ros2_lv/123/aabb/1/3/SC/%/%/swift_node/%trigger/std_srvs::srv::dds_::Trigger_/TypeHashNotSupported/"
                + qos.ToKeyExpr(),
                token);
        }

        [Fact]
        public void EntityTokenOmitsMissingHashOnJazzy()
        {
            var qos = QoSPolicy.ServicesDefault;
            var token = new ZenohWireCodec(Ros2Distro.Jazzy).MakeEntityLivelinessToken("SS", 0, "aabb", "1", "2", "",
                "node", "trigger", "std_srvs::srv::dds_::Trigger_", null, qos);
            Assert.Equal($"@ros2_lv/0/aabb/1/2/SS/%/%/node/%trigger/std_srvs::srv::dds_::Trigger_/{qos.ToKeyExpr()}", token);
        }

        [Fact]
        public void ServiceServerLivelinessQuery()
        {
            var query = new ZenohWireCodec(Ros2Distro.Lyrical).MakeServiceServerLivelinessQuery(123, "/e2e_srv/trigger",
                "std_srvs::srv::dds_::Trigger_");
            Assert.Equal("@ros2_lv/123/*/*/*/SS/*/*/*/%e2e_srv%trigger/std_srvs::srv::dds_::Trigger_/**", query);
        }

        [Fact]
        public void ServiceEntityKindRawValues()
        {
            Assert.Equal("SS", ServiceEntityKind.ServiceServer.RawValue());
            Assert.Equal("SC", ServiceEntityKind.ServiceClient.RawValue());
        }

        // MARK: - DDS service topic names

        [Fact]
        public void DDSServiceTopicNames()
        {
            var names = new DDSWireCodec().GetServiceTopicNames("/add_two_ints", "example_interfaces/srv/AddTwoInts");
            Assert.Equal("rq/add_two_intsRequest", names.RequestTopic);
            Assert.Equal("rr/add_two_intsReply", names.ReplyTopic);
            Assert.Equal("example_interfaces::srv::dds_::AddTwoInts_Request_", names.RequestTypeName);
            Assert.Equal("example_interfaces::srv::dds_::AddTwoInts_Response_", names.ReplyTypeName);
        }

        [Fact]
        public void DDSServiceTopicNamesNoLeadingSlash()
        {
            var names = new DDSWireCodec().GetServiceTopicNames("trigger", "std_srvs/srv/Trigger");
            Assert.Equal("rq/triggerRequest", names.RequestTopic);
            Assert.Equal("rr/triggerReply", names.ReplyTopic);
        }

        [Fact]
        public void DDSServiceTopicNamesNamespacedService()
        {
            var names = new DDSWireCodec().GetServiceTopicNames("/ios/trigger", "std_srvs/srv/Trigger");
            Assert.Equal("rq/ios/triggerRequest", names.RequestTopic);
            Assert.Equal("rr/ios/triggerReply", names.ReplyTopic);
        }
    }
}
