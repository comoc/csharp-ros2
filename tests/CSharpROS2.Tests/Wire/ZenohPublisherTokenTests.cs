// Port of swift-ros2 Tests/SwiftROS2WireTests/ZenohPublisherTokenTests.swift
// Reading rmw_zenoh MP liveliness tokens for the topic graph.

using System.Linq;
using CSharpROS2.Messages;
using CSharpROS2.Wire;
using Xunit;
using Info = CSharpROS2.Wire.ZenohPublisherTokenInfo;
using R = CSharpROS2.Wire.QoSPolicy.ReliabilityKind;
using D = CSharpROS2.Wire.QoSPolicy.DurabilityKind;

namespace CSharpROS2.Tests.Wire
{
    public class ZenohPublisherTokenTests
    {
        // MARK: - Type names

        [Fact]
        public void ToROSTypeNameInvertsTheDDSForm()
        {
            Assert.Equal("nav_msgs/msg/OccupancyGrid", TypeNameConverter.ToROSTypeName("nav_msgs::msg::dds_::OccupancyGrid_"));
            Assert.Equal("example_interfaces/action/Fibonacci_FeedbackMessage",
                TypeNameConverter.ToROSTypeName("example_interfaces::action::dds_::Fibonacci_FeedbackMessage_"));
            Assert.Equal("action_msgs/msg/GoalStatusArray",
                TypeNameConverter.ToROSTypeName(TypeNameConverter.GoalStatusArrayDDSTypeName));
            foreach (var name in new[] { "sensor_msgs/msg/Imu", "std_msgs/msg/String", "tf2_msgs/msg/TFMessage" })
                Assert.Equal(name, TypeNameConverter.ToROSTypeName(TypeNameConverter.ToDDSTypeName(name)));
        }

        /// A name of any other shape keeps its text, with `::` turned into `/`.
        [Fact]
        public void ToROSTypeNameKeepsOddShapes()
        {
            Assert.Equal("Custom_", TypeNameConverter.ToROSTypeName("Custom_"));
            Assert.Equal("pkg/Custom_", TypeNameConverter.ToROSTypeName("pkg::Custom_"));
            Assert.Equal("pkg/msg/Custom_", TypeNameConverter.ToROSTypeName("pkg::msg::Custom_"));
            Assert.Equal("pkg/msg/dds_/_", TypeNameConverter.ToROSTypeName("pkg::msg::dds_::_"));
            Assert.Equal("pkg/msg/dds_/Type", TypeNameConverter.ToROSTypeName("pkg::msg::dds_::Type"));
            Assert.Equal("a/b/c/dds_/T_", TypeNameConverter.ToROSTypeName("a::b::c::dds_::T_"));
            Assert.Equal("", TypeNameConverter.ToROSTypeName(""));
        }

        // MARK: - Query

        [Fact]
        public void PublisherLivelinessQueryMatchesEveryMPTokenOfTheDomain()
        {
            Assert.Equal("@ros2_lv/123/*/*/*/MP/**", new ZenohWireCodec(Ros2Distro.Jazzy).MakePublisherLivelinessQuery(123));
            Assert.Equal("@ros2_lv/0/*/*/*/MP/**", new ZenohWireCodec(Ros2Distro.Humble).MakePublisherLivelinessQuery(0));
        }

        // MARK: - Layouts

        [Fact]
        public void HumbleTokenWithTheHashPlaceholder()
        {
            var token = "@ros2_lv/0/aa11/0/10/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/TypeHashNotSupported/::,7:,:,:,,";
            Assert.Equal(new Info("/chatter", "std_msgs/msg/String", R.Reliable, D.Volatile, "talker", "/"),
                ZenohWireCodec.ParsePublisherToken(token));
        }

        [Fact]
        public void JazzyTokenWithAHash()
        {
            var token = "@ros2_lv/123/bb22/3/12/MP/%/%gt/pub_node/%gt%map/nav_msgs::msg::dds_::OccupancyGrid_/"
                + "RIHS01_f8a0c2e7bf8bc7f5d4b5f6a8b0e2c3d4e5f6a7b8c9d0e1f2a3b4c5d6e7f8a9b0/:1:,1:,:,:,,";
            Assert.Equal(new Info("/gt/map", "nav_msgs/msg/OccupancyGrid", R.Reliable, D.TransientLocal, "pub_node", "/gt"),
                ZenohWireCodec.ParsePublisherToken(token));
        }

        /// Jazzy and later omit an absent hash: the QoS is index 11.
        [Fact]
        public void HashlessTokenReadsIndex11AsTheQoS()
        {
            var token = "@ros2_lv/5/cc33/1/2/MP/%/%a%b/n/%a%b%scan/sensor_msgs::msg::dds_::LaserScan_/2::,5:,:,:,,";
            Assert.Equal(new Info("/a/b/scan", "sensor_msgs/msg/LaserScan", R.BestEffort, D.Volatile, "n", "/a/b"),
                ZenohWireCodec.ParsePublisherToken(token));
        }

        [Fact]
        public void LyricalTokenWithAHash()
        {
            var token = "@ros2_lv/123/dd44/0/7/MP/%/%e2e/host_node/%e2e%chatter/std_msgs::msg::dds_::String_/"
                + "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,10:,:,:,,";
            Assert.Equal(new Info("/e2e/chatter", "std_msgs/msg/String", R.Reliable, D.Volatile, "host_node", "/e2e"),
                ZenohWireCodec.ParsePublisherToken(token));
        }

        // MARK: - QoS fields

        [Fact]
        public void QoSFieldMapping()
        {
            Info? Parse(string qos) =>
                ZenohWireCodec.ParsePublisherToken($"@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/{qos}");
            Assert.Equal(R.Reliable, Parse("::,10:,:,:,,")?.Reliability);
            Assert.Equal(D.Volatile, Parse("::,10:,:,:,,")?.Durability);
            Assert.Equal(R.Reliable, Parse("1:2:,10:,:,:,,")?.Reliability);
            Assert.Equal(D.Volatile, Parse("1:2:,10:,:,:,,")?.Durability);
            Assert.Equal(R.BestEffort, Parse("2::,5:,:,:,,")?.Reliability);
            Assert.Equal(D.TransientLocal, Parse(":1:,1:,:,:,,")?.Durability);
            Assert.Equal(D.TransientLocal, Parse(":1:2,:,:,:,,")?.Durability);
            // Values this parser does not know never report more than the publisher offers.
            foreach (var value in new[] { "0", "3", "4", "x" })
            {
                Assert.Equal(R.BestEffort, Parse($"{value}::,10:,:,:,,")?.Reliability);
                Assert.Equal(D.Volatile, Parse($":{value}:,10:,:,:,,")?.Durability);
            }
        }

        // MARK: - Rejected and ignored components

        /// A hash-like index 11 that is neither form is read as the QoS, and rejected when it does not split.
        [Fact]
        public void UnknownHashFormIsReadAsTheQoS()
        {
            Assert.Null(ZenohWireCodec.ParsePublisherToken(
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/RIHS02_abcdef/::,10:,:,:,,"));
            Assert.Null(ZenohWireCodec.ParsePublisherToken(
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/RIHS02_abcdef"));
        }

        [Fact]
        public void ComponentsAfterTheQoSAreIgnored()
        {
            const string b = "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_";
            var expected = new Info("/t", "std_msgs/msg/String", R.Reliable, D.Volatile, "n", "/");
            Assert.Equal(expected, ZenohWireCodec.ParsePublisherToken($"{b}/::,10:,:,:,,/backends:cpu:"));
            Assert.Equal(expected, ZenohWireCodec.ParsePublisherToken($"{b}/RIHS01_00/::,10:,:,:,,/future/suffix"));
        }

        [Fact]
        public void ActionFeedbackAndStatusTokens()
        {
            var feedback = "@ros2_lv/0/z/1/9/MP/%/%gt/pub_node/%gt%fibonacci%_action%feedback/"
                + "example_interfaces::action::dds_::Fibonacci_FeedbackMessage_/RIHS01_11/::,10:,:,:,,";
            var status = "@ros2_lv/0/z/1/10/MP/%/%gt/pub_node/%gt%fibonacci%_action%status/"
                + "action_msgs::msg::dds_::GoalStatusArray_/RIHS01_22/:1:,1:,:,:,,";
            Assert.Equal(
                new Info("/gt/fibonacci/_action/feedback", "example_interfaces/action/Fibonacci_FeedbackMessage",
                    R.Reliable, D.Volatile, "pub_node", "/gt"),
                ZenohWireCodec.ParsePublisherToken(feedback));
            Assert.Equal(
                new Info("/gt/fibonacci/_action/status", "action_msgs/msg/GoalStatusArray",
                    R.Reliable, D.TransientLocal, "pub_node", "/gt"),
                ZenohWireCodec.ParsePublisherToken(status));
        }

        [Fact]
        public void OtherEntitiesAndMalformedTokensAreIgnored()
        {
            var rejected = new[]
            {
                // Subscription, with Lyrical's buffer component.
                "@ros2_lv/0/z/1/2/MS/%/%/n/%t/std_msgs::msg::dds_::String_/RIHS01_00/::,10:,:,:,,/backends:cpu:",
                "@ros2_lv/0/z/1/2/SS/%/%/n/%srv/std_srvs::srv::dds_::Trigger_/RIHS01_00/::,10:,:,:,,",
                "@ros2_lv/0/z/1/1/NN/%/%/n",
                // Too few components, wrong prefix, an unsplittable QoS, an empty node or topic.
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_",
                "@ros2_xx/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/::,10:,:,:,,",
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/garbage",
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/::10:,:,:,,",
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t/std_msgs::msg::dds_::String_/::,10:,:,",
                "@ros2_lv/0/z/1/2/MP/%/%//%t/std_msgs::msg::dds_::String_/::,10:,:,:,,",
                "@ros2_lv/0/z/1/2/MP/%/%/n/%/std_msgs::msg::dds_::String_/::,10:,:,:,,",
                "@ros2_lv/0/z/1/2/MP/%/%/n/%t//::,10:,:,:,,",
                "",
            };
            foreach (var token in rejected) Assert.Null(ZenohWireCodec.ParsePublisherToken(token));
        }

        // MARK: - Round trip

        /// Whatever MakeEntityLivelinessToken writes for a publisher reads back, on every distribution,
        /// with and without a hash.
        [Fact]
        public void RoundTripOnEveryDistro()
        {
            var cases = new (QoSPolicy, R, D)[]
            {
                (QoSPolicy.ReliableSensor, R.Reliable, D.Volatile),
                (QoSPolicy.Latched, R.Reliable, D.TransientLocal),
                (QoSPolicy.SensorData, R.BestEffort, D.Volatile),
                (new QoSPolicy(R.Reliable, D.Volatile, QoSPolicy.HistoryPolicyKind.KeepAll, 0), R.Reliable, D.Volatile),
            };
            foreach (var distro in Ros2DistroExtensions.All)
            {
                var codec = new ZenohWireCodec(distro);
                foreach (var hash in new string?[] { null, "RIHS01_" + string.Concat(Enumerable.Repeat("ab", 32)) })
                {
                    foreach (var (ns, expectedNs) in new[] { ("/", "/"), ("", "/"), ("/gt", "/gt"), ("/a/b", "/a/b") })
                    {
                        foreach (var (qos, reliability, durability) in cases)
                        {
                            var token = codec.MakeEntityLivelinessToken("MP", 42, "0123abcd", "3", "17", ns, "pub_node",
                                "/gt/map", "nav_msgs::msg::dds_::OccupancyGrid_", hash, qos);
                            Assert.Equal(
                                new Info("/gt/map", "nav_msgs/msg/OccupancyGrid", reliability, durability, "pub_node", expectedNs),
                                ZenohWireCodec.ParsePublisherToken(token));
                        }
                    }
                }
            }
        }
    }
}
