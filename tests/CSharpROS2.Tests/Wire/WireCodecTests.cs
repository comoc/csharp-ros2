// Port of swift-ros2 Tests/SwiftROS2WireTests/WireCodecTests.swift
// Tests for wire format codecs.

using System;
using System.Buffers.Binary;
using System.Linq;
using CSharpROS2.Messages;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Wire
{
    public class WireCodecTests
    {
        // MARK: - Type Name Conversion

        [Fact]
        public void DDSTypeNameConversion()
        {
            Assert.Equal("sensor_msgs::msg::dds_::Imu_", TypeNameConverter.ToDDSTypeName("sensor_msgs/msg/Imu"));
            Assert.Equal("geometry_msgs::msg::dds_::Twist_", TypeNameConverter.ToDDSTypeName("geometry_msgs/msg/Twist"));
            Assert.Equal("std_msgs::msg::dds_::String_", TypeNameConverter.ToDDSTypeName("std_msgs/msg/String"));
        }

        /// A name without the `<pkg>/<kind>/<Type>` shape keeps its segments, `::`-joined, without `dds_`.
        [Fact]
        public void TypeNameWithoutThreeSegmentsIsJoinedAsIs()
        {
            Assert.Equal("Custom_", TypeNameConverter.ToDDSTypeName("Custom"));
            Assert.Equal("pkg::Custom_", TypeNameConverter.ToDDSTypeName("pkg/Custom"));
            Assert.Equal("pkg::Custom_Request_", TypeNameConverter.ToDDSServiceRequestTypeName("pkg/Custom"));
            Assert.Equal("Custom_Response_", TypeNameConverter.ToDDSServiceResponseTypeName("Custom"));
        }

        [Fact]
        public void StripLeadingSlash()
        {
            Assert.Equal("ios", TypeNameConverter.StripLeadingSlash("/ios"));
            Assert.Equal("ios", TypeNameConverter.StripLeadingSlash("ios"));
            Assert.Equal("", TypeNameConverter.StripLeadingSlash(""));
        }

        // MARK: - Zenoh Wire Codec

        [Fact]
        public void JazzyKeyExpression()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            Assert.Equal("0/ios/imu/sensor_msgs::msg::dds_::Imu_/RIHS01_abc123",
                codec.MakeKeyExpr(0, "ios", "imu", "sensor_msgs/msg/Imu", "RIHS01_abc123"));
        }

        [Fact]
        public void HumbleKeyExpression()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Humble);
            Assert.Equal("0/ios/imu/sensor_msgs::msg::dds_::Imu_/TypeHashNotSupported",
                codec.MakeKeyExpr(0, "ios", "imu", "sensor_msgs/msg/Imu", null));
        }

        [Fact]
        public void JazzyKeyExpressionEmptyNamespace()
        {
            // Global topics like /tf_static: no double slash between the domain id and topic.
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            Assert.Equal("0/tf_static/tf2_msgs::msg::dds_::TFMessage_/RIHS01_abc123",
                codec.MakeKeyExpr(0, "", "tf_static", "tf2_msgs/msg/TFMessage", "RIHS01_abc123"));
        }

        [Fact]
        public void JazzyKeyExpressionWithoutTypeHash()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            // Jazzy omits the trailing segment when the hash is empty.
            Assert.Equal("0/ios/imu/sensor_msgs::msg::dds_::Imu_",
                codec.MakeKeyExpr(0, "ios", "imu", "sensor_msgs/msg/Imu", null));
        }

        /// A topic key follows the service key rule, empty segments included.
        [Fact]
        public void KeyExpressionNeverContainsAnEmptySegment()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            foreach (var (ns, topic) in new[] { ("/e2e_s3/", "/imu"), ("e2e_s3", "imu"), ("/e2e_s3", "imu/") })
            {
                Assert.Equal("0/e2e_s3/imu/sensor_msgs::msg::dds_::Imu_/RIHS01_a",
                    codec.MakeKeyExpr(0, ns, topic, "sensor_msgs/msg/Imu", "RIHS01_a"));
            }
            Assert.Equal("0/tf_static/tf2_msgs::msg::dds_::TFMessage_",
                codec.MakeKeyExpr(0, "/", "/tf_static", "tf2_msgs/msg/TFMessage", null));
        }

        // MARK: - Liveliness token QoS

        /// The QoS field of a token as rmw_zenoh_cpp's `keyexpr_to_qos` reads it.
        private sealed class RmwZenohQoS
        {
            public string Reliability;
            public string Durability;
            public string History;
            public string Depth;

            public RmwZenohQoS(string keyExpr)
            {
                var parts = keyExpr.Split(':');
                Assert.Equal(6, parts.Length);
                Reliability = parts[0].Length == 0 ? "reliable" : (parts[0] == "1" ? "reliable" : "best_effort");
                Durability = parts[1].Length == 0 ? "volatile" : (parts[1] == "1" ? "transient_local" : "volatile");
                var historyParts = parts[2].Split(',');
                History = historyParts[0].Length == 0 ? "keep_last" : (historyParts[0] == "2" ? "keep_all" : "keep_last");
                Depth = historyParts[1];
            }
        }

        [Fact]
        public void QoSKeyExprMatchesRmwZenohEncoding()
        {
            var reliable = new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.Volatile,
                QoSPolicy.HistoryPolicyKind.KeepLast, 10);
            Assert.Equal("::,10:,:,:,,", reliable.ToKeyExpr());

            var bestEffort = new QoSPolicy(QoSPolicy.ReliabilityKind.BestEffort, QoSPolicy.DurabilityKind.Volatile,
                QoSPolicy.HistoryPolicyKind.KeepLast, 5);
            Assert.Equal("2::,5:,:,:,,", bestEffort.ToKeyExpr());

            var latched = new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.TransientLocal,
                QoSPolicy.HistoryPolicyKind.KeepLast, 1);
            Assert.Equal(":1:,1:,:,:,,", latched.ToKeyExpr());

            var keepAll = new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.Volatile,
                QoSPolicy.HistoryPolicyKind.KeepAll, 1000);
            Assert.Equal("::2,1000:,:,:,,", keepAll.ToKeyExpr());
        }

        [Fact]
        public void QoSKeyExprReadsBackAsTheSameQoSInRmwZenoh()
        {
            var bestEffort = new RmwZenohQoS(QoSPolicy.SensorData.ToKeyExpr());
            Assert.Equal("best_effort", bestEffort.Reliability);
            Assert.Equal("volatile", bestEffort.Durability);

            var reliable = new RmwZenohQoS(QoSPolicy.ReliableSensor.ToKeyExpr());
            Assert.Equal("reliable", reliable.Reliability);

            var latched = new RmwZenohQoS(QoSPolicy.Latched.ToKeyExpr());
            Assert.Equal("reliable", latched.Reliability);
            Assert.Equal("transient_local", latched.Durability);

            var keepAll = new RmwZenohQoS(new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable,
                historyPolicy: QoSPolicy.HistoryPolicyKind.KeepAll, historyDepth: 7).ToKeyExpr());
            Assert.Equal("keep_all", keepAll.History);
            Assert.Equal("7", keepAll.Depth);
        }

        [Fact]
        public void LivelinessTokenEncodesBestEffortOnEveryDistro()
        {
            foreach (var distro in new[] { Ros2Distro.Humble, Ros2Distro.Jazzy, Ros2Distro.Kilted, Ros2Distro.Lyrical })
            {
                var codec = new ZenohWireCodec(distro);
                string Token(QoSPolicy qos) => codec.MakeEntityLivelinessToken(
                    "MP", 123, "abc123", "1", "2", "/", "talker", "/chatter",
                    "std_msgs::msg::dds_::String_", "RIHS01_hash", qos);
                var bestEffort = Token(new QoSPolicy(QoSPolicy.ReliabilityKind.BestEffort, historyDepth: 10));
                Assert.StartsWith("@ros2_lv/123/abc123/1/2/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/", bestEffort);
                Assert.EndsWith("/2::,10:,:,:,,", bestEffort);

                var reliable = Token(new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, historyDepth: 10));
                Assert.EndsWith("/::,10:,:,:,,", reliable);
            }
        }

        // MARK: - Attachment

        [Fact]
        public void AttachmentSize()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var gid = Enumerable.Repeat((byte)0x42, 16).ToArray();
            Assert.Equal(33, codec.BuildAttachment(0, 1234567890, gid).Length);
        }

        [Fact]
        public void AttachmentFormat()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var gid = Enumerable.Range(0, 16).Select(i => (byte)i).ToArray();
            var attachment = codec.BuildAttachment(42, 1_000_000_000, gid);
            Assert.Equal(42, BinaryPrimitives.ReadInt64LittleEndian(attachment.AsSpan(0)));
            Assert.Equal(1_000_000_000, BinaryPrimitives.ReadInt64LittleEndian(attachment.AsSpan(8)));
            Assert.Equal(0x10, attachment[16]);
            for (int i = 0; i < 16; i++) Assert.Equal((byte)i, attachment[17 + i]);
        }

        [Fact]
        public void AttachmentBoundaryValues()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var gid = Enumerable.Repeat((byte)0xFF, 16).ToArray();
            var attachment = codec.BuildAttachment(long.MinValue, long.MaxValue, gid);
            Assert.Equal(33, attachment.Length);
            Assert.Equal(long.MinValue, BinaryPrimitives.ReadInt64LittleEndian(attachment.AsSpan(0)));
            Assert.Equal(long.MaxValue, BinaryPrimitives.ReadInt64LittleEndian(attachment.AsSpan(8)));
            Assert.Equal(0x10, attachment[16]);
            for (int i = 0; i < 16; i++) Assert.Equal(0xFF, attachment[17 + i]);
        }

        // MARK: - DDS Wire Codec

        [Fact]
        public void DDSTopic()
        {
            var codec = new DDSWireCodec();
            Assert.Equal("rt/conduit/imu", codec.DdsTopic("/conduit/imu"));
            Assert.Equal("rt/conduit/imu", codec.DdsTopic("conduit/imu"));
        }

        [Fact]
        public void DDSUserData()
        {
            var codec = new DDSWireCodec();
            Assert.Equal("typehash=RIHS01_abc;", codec.UserDataString("RIHS01_abc"));
            Assert.Null(codec.UserDataString(null));
            Assert.Null(codec.UserDataString(""));
        }

        // MARK: - ROS2Distro

        [Fact]
        public void DistroWireFacts()
        {
            foreach (var distro in Ros2DistroExtensions.All)
            {
                var legacy = distro == Ros2Distro.Humble;
                Assert.Equal(legacy, distro.AlwaysIncludeTypeHashInKey());
                Assert.Equal("TypeHashNotSupported", distro.TypeHashPlaceholder());
                Assert.Equal(legacy ? "TypeHashNotSupported" : "RIHS01_abc", distro.FormatTypeHash("RIHS01_abc"));
                Assert.Equal(legacy ? "TypeHashNotSupported" : "", distro.FormatTypeHash(null));
            }
        }

        /// Lyrical speaks the Jazzy wire: every key expression and liveliness token must match byte for byte.
        [Fact]
        public void LyricalWireMatchesJazzy()
        {
            var jazzy = new ZenohWireCodec(Ros2Distro.Jazzy);
            var lyrical = new ZenohWireCodec(Ros2Distro.Lyrical);
            var qos = new QoSPolicy(QoSPolicy.ReliabilityKind.BestEffort, QoSPolicy.DurabilityKind.Volatile,
                QoSPolicy.HistoryPolicyKind.KeepLast, 10);
            foreach (var hash in new string?[] { "RIHS01_abc123", null })
            {
                Assert.Equal(
                    jazzy.MakeKeyExpr(123, "conduit", "imu", "sensor_msgs/msg/Imu", hash),
                    lyrical.MakeKeyExpr(123, "conduit", "imu", "sensor_msgs/msg/Imu", hash));
                Assert.Equal(
                    jazzy.MakeServiceKeyExpr(123, "conduit", "trigger", "std_srvs/srv/Trigger", hash),
                    lyrical.MakeServiceKeyExpr(123, "conduit", "trigger", "std_srvs/srv/Trigger", hash));
                foreach (var role in ZenohWireEnumExtensions.AllActionRoles)
                {
                    Assert.Equal(
                        jazzy.MakeActionKeyExpr(role, 123, "conduit", "fibonacci", "example_interfaces/action/Fibonacci", hash),
                        lyrical.MakeActionKeyExpr(role, 123, "conduit", "fibonacci", "example_interfaces/action/Fibonacci", hash));
                }
                foreach (var kind in new[] { "MP", "MS", "SS", "SC" })
                {
                    Assert.Equal(
                        jazzy.MakeEntityLivelinessToken(kind, 123, "abc123", "1", "2", "/conduit", "imu_node",
                            "/conduit/imu", "sensor_msgs::msg::dds_::Imu_", hash, qos),
                        lyrical.MakeEntityLivelinessToken(kind, 123, "abc123", "1", "2", "/conduit", "imu_node",
                            "/conduit/imu", "sensor_msgs::msg::dds_::Imu_", hash, qos));
                }
                Assert.Equal(
                    jazzy.MakeNodeLivelinessToken(123, "abc123", "1", "/conduit", "imu_node"),
                    lyrical.MakeNodeLivelinessToken(123, "abc123", "1", "/conduit", "imu_node"));
            }
        }

        // MARK: - Buffer endpoints (Lyrical and later)

        private const string PointCloudHash = "RIHS01_9198cabf7da3796ae6fe19c4cb3bdd3525492988c70522628af5daa124bae2b5";

        [Fact]
        public void UsesZenohBufferEndpointsFromLyrical()
        {
            Assert.False(Ros2Distro.Humble.UsesZenohBufferEndpoints());
            Assert.False(Ros2Distro.Jazzy.UsesZenohBufferEndpoints());
            Assert.False(Ros2Distro.Kilted.UsesZenohBufferEndpoints());
            Assert.True(Ros2Distro.Lyrical.UsesZenohBufferEndpoints());
            Assert.True(Ros2Distro.Rolling.UsesZenohBufferEndpoints());
        }

        /// Golden value from a Lyrical rmw_zenoh_cpp 0.10.6 publisher of PointCloud2 on /e2e/points.
        [Fact]
        public void CPUBufferGroupKeyExpr()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Lyrical);
            var key = codec.MakeKeyExpr(123, "/e2e", "points", "sensor_msgs/msg/PointCloud2", PointCloudHash);
            Assert.Equal($"123/e2e/points/sensor_msgs::msg::dds_::PointCloud2_/{PointCloudHash}/_buf_cpu",
                codec.MakeCPUBufferGroupKeyExpr(key));
        }

        [Fact]
        public void CPUBufferGroupKeyExprOnAGlobalTopic()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Rolling);
            var key = codec.MakeKeyExpr(0, "/", "image", "sensor_msgs/msg/Image", "RIHS01_abc");
            Assert.Equal("0/image/sensor_msgs::msg::dds_::Image_/RIHS01_abc/_buf_cpu", codec.MakeCPUBufferGroupKeyExpr(key));
        }

        // MARK: - Liveliness tokens captured from rmw_zenoh_cpp

        private sealed class CapturedEntity
        {
            public string Token = "";
            public string Kind = "";
            public string EntityId = "";
            public string Name = "";
            public string DdsTypeName = "";
            public string TypeHash = "";
            public QoSPolicy Qos;
        }

        private const string CapturedNamespace = "/e2e_s3";
        private const string CapturedNodeName = "ref_node";

        private const string StringHash = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
        private const string ImuHash = "RIHS01_7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b";
        private const string TriggerHash = "RIHS01_eeff2cd6fa5ad9d27cdf4dec64818317839b62f212a91e6b5304b634b2062c5f";
        private const string LookupSendGoalHash = "RIHS01_4646ff5706c86b04d0a1098d329951a9731a7517e16702905de6073cc72c8530";
        private const string CancelGoalHash = "RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a";
        private const string LookupGetResultHash = "RIHS01_3cd1715751899e3167b5aec3e4ac194f7da9e8493a77285f9f6a4c914f5e8b24";
        private const string LookupFeedbackHash = "RIHS01_10cb89922dcb103e95c185d43e8a5efa3d38db996f733151a2f3e2ac133f4839";
        private const string StatusArrayHash = "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e";

        private static readonly QoSPolicy Reliable10 = new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, historyDepth: 10);
        private static readonly QoSPolicy Latched1 =
            new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.TransientLocal, historyDepth: 1);
        private static readonly QoSPolicy SensorData5 = new QoSPolicy(QoSPolicy.ReliabilityKind.BestEffort, historyDepth: 5);

        private const string LyricalSession = "c0b37272f3cc5247f81e092daf4dd6c";
        private const string LyricalNodeToken = "@ros2_lv/123/c0b37272f3cc5247f81e092daf4dd6c/0/0/NN/%/%e2e_s3/ref_node";

        private static CapturedEntity[] LyricalEntities()
        {
            const string prefix = "@ros2_lv/123/c0b37272f3cc5247f81e092daf4dd6c/0";
            const string node = "%/%e2e_s3/ref_node";
            const string lookup = "tf2_msgs::action::dds_::LookupTransform";
            return new[]
            {
                new CapturedEntity
                {
                    Token = $"{prefix}/10/MP/{node}/%e2e_s3%chatter/std_msgs::msg::dds_::String_/{StringHash}/::,10:,:,:,,",
                    Kind = "MP", EntityId = "10", Name = "/e2e_s3/chatter", DdsTypeName = "std_msgs::msg::dds_::String_",
                    TypeHash = StringHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/11/MP/{node}/%e2e_s3%latched/std_msgs::msg::dds_::String_/{StringHash}/:1:,1:,:,:,,",
                    Kind = "MP", EntityId = "11", Name = "/e2e_s3/latched", DdsTypeName = "std_msgs::msg::dds_::String_",
                    TypeHash = StringHash, Qos = Latched1,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/12/MS/{node}/%e2e_s3%imu_in/sensor_msgs::msg::dds_::Imu_/{ImuHash}/2::,5:,:,:,,",
                    Kind = "MS", EntityId = "12", Name = "/e2e_s3/imu_in", DdsTypeName = "sensor_msgs::msg::dds_::Imu_",
                    TypeHash = ImuHash, Qos = SensorData5,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/13/SS/{node}/%e2e_s3%trigger/std_srvs::srv::dds_::Trigger_/{TriggerHash}/::,10:,:,:,,",
                    Kind = "SS", EntityId = "13", Name = "/e2e_s3/trigger", DdsTypeName = "std_srvs::srv::dds_::Trigger_",
                    TypeHash = TriggerHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/14/SC/{node}/%e2e_s3%remote_trigger/std_srvs::srv::dds_::Trigger_/{TriggerHash}/::,10:,:,:,,",
                    Kind = "SC", EntityId = "14", Name = "/e2e_s3/remote_trigger", DdsTypeName = "std_srvs::srv::dds_::Trigger_",
                    TypeHash = TriggerHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/15/SS/{node}/%e2e_s3%lookup%_action%send_goal/{lookup}_SendGoal_/{LookupSendGoalHash}/::,10:,:,:,,",
                    Kind = "SS", EntityId = "15", Name = "/e2e_s3/lookup/_action/send_goal",
                    DdsTypeName = $"{lookup}_SendGoal_", TypeHash = LookupSendGoalHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/16/SS/{node}/%e2e_s3%lookup%_action%cancel_goal/action_msgs::srv::dds_::CancelGoal_/{CancelGoalHash}/::,10:,:,:,,",
                    Kind = "SS", EntityId = "16", Name = "/e2e_s3/lookup/_action/cancel_goal",
                    DdsTypeName = "action_msgs::srv::dds_::CancelGoal_", TypeHash = CancelGoalHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/17/SS/{node}/%e2e_s3%lookup%_action%get_result/{lookup}_GetResult_/{LookupGetResultHash}/::,10:,:,:,,",
                    Kind = "SS", EntityId = "17", Name = "/e2e_s3/lookup/_action/get_result",
                    DdsTypeName = $"{lookup}_GetResult_", TypeHash = LookupGetResultHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/18/MP/{node}/%e2e_s3%lookup%_action%feedback/{lookup}_FeedbackMessage_/{LookupFeedbackHash}/::,10:,:,:,,",
                    Kind = "MP", EntityId = "18", Name = "/e2e_s3/lookup/_action/feedback",
                    DdsTypeName = $"{lookup}_FeedbackMessage_", TypeHash = LookupFeedbackHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/19/MP/{node}/%e2e_s3%lookup%_action%status/action_msgs::msg::dds_::GoalStatusArray_/{StatusArrayHash}/:1:,1:,:,:,,",
                    Kind = "MP", EntityId = "19", Name = "/e2e_s3/lookup/_action/status",
                    DdsTypeName = "action_msgs::msg::dds_::GoalStatusArray_", TypeHash = StatusArrayHash, Qos = Latched1,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/23/MS/{node}/%e2e_s3%remote_lookup%_action%feedback/{lookup}_FeedbackMessage_/{LookupFeedbackHash}/::,10:,:,:,,",
                    Kind = "MS", EntityId = "23", Name = "/e2e_s3/remote_lookup/_action/feedback",
                    DdsTypeName = $"{lookup}_FeedbackMessage_", TypeHash = LookupFeedbackHash, Qos = Reliable10,
                },
                new CapturedEntity
                {
                    Token = $"{prefix}/24/MS/{node}/%e2e_s3%remote_lookup%_action%status/action_msgs::msg::dds_::GoalStatusArray_/{StatusArrayHash}/:1:,1:,:,:,,",
                    Kind = "MS", EntityId = "24", Name = "/e2e_s3/remote_lookup/_action/status",
                    DdsTypeName = "action_msgs::msg::dds_::GoalStatusArray_", TypeHash = StatusArrayHash, Qos = Latched1,
                },
            };
        }

        [Fact]
        public void EntityTokensMatchCapturedLyricalTokens()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Lyrical);
            foreach (var e in LyricalEntities())
            {
                Assert.Equal(e.Token, codec.MakeEntityLivelinessToken(e.Kind, 123, LyricalSession, "0", e.EntityId,
                    CapturedNamespace, CapturedNodeName, e.Name, e.DdsTypeName, e.TypeHash, e.Qos));
            }
        }

        [Fact]
        public void NodeTokenMatchesCapturedTokens()
        {
            Assert.Equal(LyricalNodeToken, new ZenohWireCodec(Ros2Distro.Lyrical).MakeNodeLivelinessToken(
                123, LyricalSession, "0", CapturedNamespace, CapturedNodeName));
            // Humble (rmw_zenoh_cpp 0.1.9) writes the same node token.
            Assert.Equal("@ros2_lv/123/c8d03e3c90880c4e2458a1a64a8c8338/0/0/NN/%/%e2e_s3/ref_node",
                new ZenohWireCodec(Ros2Distro.Humble).MakeNodeLivelinessToken(
                    123, "c8d03e3c90880c4e2458a1a64a8c8338", "0", CapturedNamespace, CapturedNodeName));
            // A node in the root namespace (Lyrical): the namespace is mangled to `%`.
            Assert.Equal("@ros2_lv/123/f7c156db7e4b70727b9fc14a3220e2f5/0/0/NN/%/%/e2e_s3_root_ref",
                new ZenohWireCodec(Ros2Distro.Lyrical).MakeNodeLivelinessToken(
                    123, "f7c156db7e4b70727b9fc14a3220e2f5", "0", "/", "e2e_s3_root_ref"));
        }

        /// Humble: the hash segment is `TypeHashNotSupported`.
        [Fact]
        public void EntityTokensMatchCapturedHumbleTokens()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Humble);
            const string prefix = "@ros2_lv/123/c8d03e3c90880c4e2458a1a64a8c8338/0";
            var captured = new[]
            {
                ($"{prefix}/9/MP/%/%e2e_s3/ref_node/%e2e_s3%chatter/std_msgs::msg::dds_::String_/TypeHashNotSupported/::,10:,:,:,,",
                    "MP", "9", "/e2e_s3/chatter", "std_msgs::msg::dds_::String_", Reliable10),
                ($"{prefix}/11/MS/%/%e2e_s3/ref_node/%e2e_s3%imu_in/sensor_msgs::msg::dds_::Imu_/TypeHashNotSupported/2::,5:,:,:,,",
                    "MS", "11", "/e2e_s3/imu_in", "sensor_msgs::msg::dds_::Imu_", SensorData5),
                ($"{prefix}/12/SS/%/%e2e_s3/ref_node/%e2e_s3%trigger/std_srvs::srv::dds_::Trigger_/TypeHashNotSupported/::,10:,:,:,,",
                    "SS", "12", "/e2e_s3/trigger", "std_srvs::srv::dds_::Trigger_", Reliable10),
                ($"{prefix}/18/MP/%/%e2e_s3/ref_node/%e2e_s3%lookup%_action%status/action_msgs::msg::dds_::GoalStatusArray_/TypeHashNotSupported/:1:,1:,:,:,,",
                    "MP", "18", "/e2e_s3/lookup/_action/status", "action_msgs::msg::dds_::GoalStatusArray_", Latched1),
            };
            foreach (var (token, kind, entityId, name, type, qos) in captured)
            {
                Assert.Equal(token, codec.MakeEntityLivelinessToken(kind, 123, "c8d03e3c90880c4e2458a1a64a8c8338", "0",
                    entityId, CapturedNamespace, CapturedNodeName, name, type, StringHash, qos));
            }
        }

        /// A Lyrical subscription of a message with a `uint8[]` field announces itself as CPU-only.
        [Fact]
        public void CPUOnlySubscriptionTokenMatchesCapturedLyricalToken()
        {
            const string imageHash = "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47";
            var token = new ZenohWireCodec(Ros2Distro.Lyrical).MakeEntityLivelinessToken(
                "MS", 123, "f7c156db7e4b70727b9fc14a3220e2f5", "0", "11", "/", "e2e_s3_root_ref", "/e2e_s3/image_in",
                "sensor_msgs::msg::dds_::Image_", imageHash, SensorData5);
            Assert.Equal(
                "@ros2_lv/123/f7c156db7e4b70727b9fc14a3220e2f5/0/11/MS/%/%/e2e_s3_root_ref/%e2e_s3%image_in/"
                + $"sensor_msgs::msg::dds_::Image_/{imageHash}/2::,5:,:,:,,/backends:cpu:",
                $"{token}/{ZenohWireCodec.CpuBufferBackendsComponent}");
        }

        // MARK: - Transient-local history

        [Fact]
        public void HistoryQueryKeyExprAndParameters()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Humble);
            var key = codec.MakeKeyExpr(123, "/", "tf_static", "tf2_msgs/msg/TFMessage", null);
            Assert.Equal("123/tf_static/tf2_msgs::msg::dds_::TFMessage_/TypeHashNotSupported/@adv/**",
                codec.MakeHistoryQueryKeyExpr(key));
            Assert.Equal("_anyke;_max=1", codec.MakeHistoryQueryParameters(1));
            Assert.Equal("_anyke;_max=25", codec.MakeHistoryQueryParameters(25));
            Assert.Equal("_anyke", codec.MakeHistoryQueryParameters(null));
            Assert.Equal("_anyke", codec.MakeHistoryQueryParameters(0));
        }

        /// Golden attachment from a Lyrical rmw_zenoh_cpp 0.10.6 publisher (first sample).
        [Fact]
        public void ParsesAnRmwZenohAttachment()
        {
            const string hex = "01000000000000002868d05f137ede18104af90355a4c95ffeaa80509fcf0e4614";
            var bytes = Enumerable.Range(0, hex.Length / 2).Select(i => Convert.ToByte(hex.Substring(i * 2, 2), 16)).ToArray();
            var fields = ZenohAttachmentFields.Parse(bytes);
            Assert.NotNull(fields);
            Assert.Equal(1, fields!.Seq);
            Assert.Equal(0x18de_7e13_5fd0_6828, fields.TsNsec);
            Assert.Equal(
                new byte[] { 0x4a, 0xf9, 0x03, 0x55, 0xa4, 0xc9, 0x5f, 0xfe, 0xaa, 0x80, 0x50, 0x9f, 0xcf, 0x0e, 0x46, 0x14 },
                fields.Gid);
        }

        [Fact]
        public void AttachmentParsingRoundTripsAndRejectsOtherShapes()
        {
            var codec = new ZenohWireCodec(Ros2Distro.Jazzy);
            var gid = Enumerable.Range(0, 16).Select(i => (byte)i).ToArray();
            var built = codec.BuildAttachment(-5, long.MaxValue, gid);
            Assert.Equal(ZenohAttachmentFields.Parse(built), ZenohAttachmentFields.Parse(built));
            Assert.Equal(-5, ZenohAttachmentFields.Parse(built)?.Seq);
            Assert.Equal(long.MaxValue, ZenohAttachmentFields.Parse(built)?.TsNsec);
            Assert.Equal(gid, ZenohAttachmentFields.Parse(built)?.Gid);
            Assert.Null(ZenohAttachmentFields.Parse(built.AsSpan(0, 32)));
            var wrongPrefix = (byte[])built.Clone();
            wrongPrefix[16] = 0x0F;
            Assert.Null(ZenohAttachmentFields.Parse(wrongPrefix));
        }
    }
}
