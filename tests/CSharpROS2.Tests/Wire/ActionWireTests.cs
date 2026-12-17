// Port of swift-ros2 Tests/SwiftROS2WireTests/ActionWireTests.swift
// Wire-codec golden tests for ROS 2 Actions.

using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Messages;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Wire
{
    public class ActionWireTests
    {
        private const string Fib = "example_interfaces/action/Fibonacci";

        // MARK: - TypeNameConverter.ToDDSActionRoleTypeName

        [Fact]
        public void ActionRoleTypeNameSendGoalRequest() =>
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_Request_",
                TypeNameConverter.ToDDSActionRoleTypeName(Fib, "SendGoal", "Request"));

        [Fact]
        public void ActionRoleTypeNameSendGoalResponse() =>
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_Response_",
                TypeNameConverter.ToDDSActionRoleTypeName(Fib, "SendGoal", "Response"));

        [Fact]
        public void ActionRoleTypeNameGetResultRequest() =>
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_Request_",
                TypeNameConverter.ToDDSActionRoleTypeName(Fib, "GetResult", "Request"));

        [Fact]
        public void ActionRoleTypeNameGetResultResponse() =>
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_Response_",
                TypeNameConverter.ToDDSActionRoleTypeName(Fib, "GetResult", "Response"));

        [Fact]
        public void ActionRoleTypeNameFeedbackMessage() =>
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_FeedbackMessage_",
                TypeNameConverter.ToDDSActionRoleTypeName(Fib, "FeedbackMessage", null));

        [Fact]
        public void ActionRoleTypeNameMalformedFallback() =>
            // No `/action/` infix: conservative fallback that still emits a DDS-shape string.
            Assert.Equal("weird_pkg.Fibonacci_SendGoal_Request_",
                TypeNameConverter.ToDDSActionRoleTypeName("weird_pkg.Fibonacci", "SendGoal", "Request"));

        // MARK: - DDSWireCodec.GetActionTopicNames

        [Fact]
        public void DDSActionTopicNames()
        {
            var names = new DDSWireCodec().GetActionTopicNames("", "fibonacci", Fib);
            Assert.Equal("rq/fibonacci/_action/send_goalRequest", names.SendGoalRequestTopic);
            Assert.Equal("rr/fibonacci/_action/send_goalReply", names.SendGoalReplyTopic);
            Assert.Equal("rq/fibonacci/_action/cancel_goalRequest", names.CancelGoalRequestTopic);
            Assert.Equal("rr/fibonacci/_action/cancel_goalReply", names.CancelGoalReplyTopic);
            Assert.Equal("rq/fibonacci/_action/get_resultRequest", names.GetResultRequestTopic);
            Assert.Equal("rr/fibonacci/_action/get_resultReply", names.GetResultReplyTopic);
            Assert.Equal("rt/fibonacci/_action/feedback", names.FeedbackTopic);
            Assert.Equal("rt/fibonacci/_action/status", names.StatusTopic);

            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_Request_", names.SendGoalRequestTypeName);
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_Response_", names.SendGoalReplyTypeName);
            Assert.Equal("action_msgs::srv::dds_::CancelGoal_Request_", names.CancelGoalRequestTypeName);
            Assert.Equal("action_msgs::srv::dds_::CancelGoal_Response_", names.CancelGoalReplyTypeName);
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_Request_", names.GetResultRequestTypeName);
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_Response_", names.GetResultReplyTypeName);
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_FeedbackMessage_", names.FeedbackTypeName);
            Assert.Equal("action_msgs::msg::dds_::GoalStatusArray_", names.StatusTypeName);
        }

        [Fact]
        public void DDSActionTopicNamesWithNamespace()
        {
            var names = new DDSWireCodec().GetActionTopicNames("/ios", "fibonacci", Fib);
            Assert.Equal("rq/ios/fibonacci/_action/send_goalRequest", names.SendGoalRequestTopic);
            Assert.Equal("rt/ios/fibonacci/_action/feedback", names.FeedbackTopic);
            Assert.Equal("rt/ios/fibonacci/_action/status", names.StatusTopic);
        }

        [Fact]
        public void DDSActionTopicNamesStripsLeadingSlashOnAction()
        {
            var codec = new DDSWireCodec();
            var withSlash = codec.GetActionTopicNames("", "/fibonacci", Fib);
            var withoutSlash = codec.GetActionTopicNames("", "fibonacci", Fib);
            Assert.Equal(withoutSlash, withSlash);
            Assert.DoesNotContain("//", withSlash.SendGoalRequestTopic);
        }

        // MARK: - ZenohWireCodec.MakeActionKeyExpr

        [Fact]
        public void JazzyActionSendGoalKey()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.SendGoal, 0, "", "fibonacci", Fib,
                "RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557");
            Assert.Equal(
                "0/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557",
                key);
        }

        [Fact]
        public void JazzyActionCancelGoalKey()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.CancelGoal, 0, "", "fibonacci", Fib,
                "RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a");
            // cancel_goal uses action_msgs/srv/CancelGoal, NOT the per-action type.
            Assert.Equal(
                "0/fibonacci/_action/cancel_goal/action_msgs::srv::dds_::CancelGoal_/RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a",
                key);
        }

        [Fact]
        public void JazzyActionGetResultKey()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.GetResult, 0, "", "fibonacci", Fib,
                "RIHS01_1b0de0d5d29dc955d92f546706568428632771db13ec84c15ec1c1a59f424a57");
            Assert.Equal(
                "0/fibonacci/_action/get_result/example_interfaces::action::dds_::Fibonacci_GetResult_/RIHS01_1b0de0d5d29dc955d92f546706568428632771db13ec84c15ec1c1a59f424a57",
                key);
        }

        [Fact]
        public void JazzyActionFeedbackKey()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.Feedback, 0, "", "fibonacci", Fib,
                "RIHS01_c1de71afd52e49a89c53d8262366884185bc0a02f78ce051c4e46b0a7fe59bb2");
            Assert.Equal(
                "0/fibonacci/_action/feedback/example_interfaces::action::dds_::Fibonacci_FeedbackMessage_/RIHS01_c1de71afd52e49a89c53d8262366884185bc0a02f78ce051c4e46b0a7fe59bb2",
                key);
        }

        [Fact]
        public void JazzyActionStatusKey()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.Status, 0, "", "fibonacci", Fib,
                "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e");
            // status uses action_msgs/msg/GoalStatusArray, fixed across all actions.
            Assert.Equal(
                "0/fibonacci/_action/status/action_msgs::msg::dds_::GoalStatusArray_/RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e",
                key);
        }

        [Fact]
        public void JazzyActionKeyWithNamespace()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.SendGoal, 0, "/ios", "fibonacci", Fib,
                "RIHS01_aaa");
            Assert.Equal("0/ios/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_aaa", key);
        }

        [Fact]
        public void HumbleActionKeyAppendsTypeHashNotSupported()
        {
            var key = new ZenohWireCodec(Ros2Distro.Humble).MakeActionKeyExpr(ZenohActionRole.SendGoal, 0, "", "fibonacci", Fib, null);
            Assert.Equal(
                "0/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/TypeHashNotSupported", key);
        }

        [Fact]
        public void JazzyActionKeyOmitsEmptyHashSegment()
        {
            var key = new ZenohWireCodec(Ros2Distro.Jazzy).MakeActionKeyExpr(ZenohActionRole.SendGoal, 0, "", "fibonacci", Fib, null);
            Assert.Equal("0/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_", key);
        }

        [Fact]
        public void ActionKeyStripsLeadingSlashFromActionName()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var withSlash = codec.MakeActionKeyExpr(ZenohActionRole.Feedback, 0, "", "/fibonacci", Fib, "RIHS01_aaa");
            var withoutSlash = codec.MakeActionKeyExpr(ZenohActionRole.Feedback, 0, "", "fibonacci", Fib, "RIHS01_aaa");
            Assert.Equal(withoutSlash, withSlash);
            Assert.DoesNotContain("//", withSlash);
        }

        [Fact]
        public void ActionRoleRawValues()
        {
            Assert.Equal("send_goal", ZenohActionRole.SendGoal.RawValue());
            Assert.Equal("cancel_goal", ZenohActionRole.CancelGoal.RawValue());
            Assert.Equal("get_result", ZenohActionRole.GetResult.RawValue());
            Assert.Equal("feedback", ZenohActionRole.Feedback.RawValue());
            Assert.Equal("status", ZenohActionRole.Status.RawValue());
        }

        // MARK: - Action entities as rmw_zenoh_cpp names them

        [Fact]
        public void ActionRoleTypeNamesAreServiceTypes()
        {
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_", ZenohWireCodec.DdsTypeName(ZenohActionRole.SendGoal, Fib));
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_", ZenohWireCodec.DdsTypeName(ZenohActionRole.GetResult, Fib));
            Assert.Equal("action_msgs::srv::dds_::CancelGoal_", ZenohWireCodec.DdsTypeName(ZenohActionRole.CancelGoal, Fib));
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_FeedbackMessage_",
                ZenohWireCodec.DdsTypeName(ZenohActionRole.Feedback, Fib));
            Assert.Equal("action_msgs::msg::dds_::GoalStatusArray_", ZenohWireCodec.DdsTypeName(ZenohActionRole.Status, Fib));
        }

        [Fact]
        public void LegacyRequestTypeNamesOnlyForServiceRoles()
        {
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_SendGoal_Request_",
                ZenohWireCodec.LegacyRequestDDSTypeName(ZenohActionRole.SendGoal, Fib));
            Assert.Equal("example_interfaces::action::dds_::Fibonacci_GetResult_Request_",
                ZenohWireCodec.LegacyRequestDDSTypeName(ZenohActionRole.GetResult, Fib));
            Assert.Equal("action_msgs::srv::dds_::CancelGoal_Request_",
                ZenohWireCodec.LegacyRequestDDSTypeName(ZenohActionRole.CancelGoal, Fib));
            Assert.Null(ZenohWireCodec.LegacyRequestDDSTypeName(ZenohActionRole.Feedback, Fib));
            Assert.Null(ZenohWireCodec.LegacyRequestDDSTypeName(ZenohActionRole.Status, Fib));
            Assert.Equal(
                new[] { ZenohActionRole.SendGoal, ZenohActionRole.CancelGoal, ZenohActionRole.GetResult },
                ZenohWireEnumExtensions.AllActionRoles.Where(r => r.IsService()).ToArray());
        }

        [Fact]
        public void ActionRoleNames()
        {
            Assert.Equal("/e2e/fibonacci/_action/send_goal",
                ZenohWireCodec.ActionRoleName("", "/e2e/fibonacci", ZenohActionRole.SendGoal));
            Assert.Equal("/e2e/fibonacci/_action/status",
                ZenohWireCodec.ActionRoleName("/e2e", "fibonacci", ZenohActionRole.Status));
        }

        /// Every key of a Fibonacci action server on each distro, as rmw_zenoh_cpp declares them.
        [Fact]
        public void FibonacciActionKeysPerDistro()
        {
            var hashes = new Dictionary<ZenohActionRole, string>
            {
                [ZenohActionRole.SendGoal] = "RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557",
                [ZenohActionRole.GetResult] = "RIHS01_1b0de0d5d29dc955d92f546706568428632771db13ec84c15ec1c1a59f424a57",
                [ZenohActionRole.CancelGoal] = "RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a",
                [ZenohActionRole.Feedback] = "RIHS01_c1de71afd52e49a89c53d8262366884185bc0a02f78ce051c4e46b0a7fe59bb2",
                [ZenohActionRole.Status] = "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e",
            };
            var expectedTypes = new Dictionary<ZenohActionRole, string>
            {
                [ZenohActionRole.SendGoal] = "example_interfaces::action::dds_::Fibonacci_SendGoal_",
                [ZenohActionRole.GetResult] = "example_interfaces::action::dds_::Fibonacci_GetResult_",
                [ZenohActionRole.CancelGoal] = "action_msgs::srv::dds_::CancelGoal_",
                [ZenohActionRole.Feedback] = "example_interfaces::action::dds_::Fibonacci_FeedbackMessage_",
                [ZenohActionRole.Status] = "action_msgs::msg::dds_::GoalStatusArray_",
            };
            foreach (var distro in Ros2DistroExtensions.All)
            {
                var codec = new ZenohWireCodec(distro);
                foreach (var role in ZenohWireEnumExtensions.AllActionRoles)
                {
                    var key = codec.MakeActionKeyExpr(role, 123, "/e2e_srv", "fibonacci", Fib, hashes[role]);
                    var hash = distro.SupportsTypeHash() ? hashes[role] : "TypeHashNotSupported";
                    Assert.Equal($"123/e2e_srv/fibonacci/_action/{role.RawValue()}/{expectedTypes[role]}/{hash}", key);
                }
            }
        }
    }
}
