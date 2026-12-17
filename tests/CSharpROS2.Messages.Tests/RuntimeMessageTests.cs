// Ports of swift-ros2-rosidl Tests/SwiftROS2CDRTests: BuiltinInterfacesTimeCDRTests, UUIDCDRTests,
// EncodeLengthErrorTests, BoundedStringCDRTests, ServiceTypeHashTests, ROS2ActionTypeInfoTests and the
// type-info / shape parts of SchemaDistroCDRTests, on the generated C# types.

using System;
using System.Linq;
using ActionMsgs.Srv;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using FixtureMsgs.Msg;
using RclInterfaces.Msg;
using RclInterfaces.Srv;
using UniqueIdentifierMsgs.Msg;
using Xunit;
using ActAction = FixtureMsgs.Action.Act;

namespace CSharpROS2.Messages.Tests
{
    public class RuntimeMessageTests
    {
        private static readonly byte[] Header = { 0x00, 0x01, 0x00, 0x00 };

        private static byte[] Encode(ICdrSerializable value, Ros2Distro? distro = null)
        {
            var encoder = distro.HasValue ? new CdrEncoder(distro.Value) : new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        private static T Decode<T>(byte[] bytes, Ros2Distro? distro = null) where T : ICdrSerializable, new()
        {
            var decoder = distro.HasValue ? new CdrDecoder(bytes, distro.Value) : new CdrDecoder(bytes);
            var value = Cdr.Read<T>(decoder);
            Assert.Equal(0, decoder.RemainingBytes);
            return value;
        }

        private static byte[] Concat(params byte[][] parts) => parts.SelectMany(p => p).ToArray();

        // MARK: - builtin_interfaces/Time

        [Fact]
        public void TimeRoundTrips()
        {
            var decoded = Decode<Time>(Encode(new Time { Sec = -42, Nanosec = 1_234_567 }));
            Assert.Equal(-42, decoded.Sec);
            Assert.Equal(1_234_567u, decoded.Nanosec);
        }

        [Fact]
        public void TimeGoldenBytes() =>
            Assert.Equal(Concat(Header, new byte[] { 1, 0, 0, 0, 2, 0, 0, 0 }), Encode(new Time { Sec = 1, Nanosec = 2 }));

        [Fact]
        public void TimeTypeName() => Assert.Equal("builtin_interfaces/msg/Time", Time.TypeInfo.TypeName);

        [Fact]
        public void NowReadsTheWallClock()
        {
            double before = Math.Floor(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0);
            var t = Time.Now();
            double after = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0 + 0.001;
            double seconds = t.Sec + t.Nanosec / 1e9;
            Assert.InRange(seconds, before, after);
            Assert.True(t.Nanosec < 1_000_000_000);
        }

        // MARK: - unique_identifier_msgs/UUID

        [Fact]
        public void UUIDRoundTrips()
        {
            byte[] bytes = Enumerable.Range(0, 16).Select(i => (byte)i).ToArray();
            Assert.Equal(bytes, Decode<UUID>(Encode(new UUID { Uuid = bytes })).Uuid);
        }

        [Fact]
        public void UUIDGoldenBytes() =>
            Assert.Equal(Concat(Header, Enumerable.Repeat((byte)0xAB, 16).ToArray()),
                Encode(new UUID { Uuid = Enumerable.Repeat((byte)0xAB, 16).ToArray() }));

        [Fact]
        public void UUIDGuidBridgeRoundTripsAndKeepsTheTextualByteOrder()
        {
            var guid = Guid.NewGuid();
            Assert.Equal(guid, UUID.FromGuid(guid).ToGuid());
            var known = Guid.Parse("00112233-4455-6677-8899-aabbccddeeff");
            Assert.Equal(Enumerable.Range(0, 16).Select(i => (byte)(i * 0x11)).ToArray(), UUID.FromGuid(known).Uuid);
        }

        // MARK: - Encode length errors

        [Fact]
        public void FixedArrayOfWrongLengthThrows()
        {
            var e = Assert.Throws<CdrSerializationException>(() => Encode(new UUID { Uuid = new byte[] { 1, 2, 3 } }));
            Assert.Equal("Uuid", e.Field);
            Assert.Equal("Field 'Uuid' is a fixed-size array of 16 elements but holds 3", e.Message);
        }

        [Fact]
        public void BoundedSequenceOverItsBoundThrows()
        {
            var descriptor = new ParameterDescriptor { IntegerRange = new[] { new IntegerRange(), new IntegerRange() } };
            var e = Assert.Throws<CdrSerializationException>(() => Encode(descriptor));
            Assert.Equal("Field 'IntegerRange' is a sequence of at most 1 elements but holds 2", e.Message);
        }

        [Fact]
        public void BoundedSequenceAtItsBoundEncodes() =>
            Encode(new ParameterDescriptor { IntegerRange = new[] { new IntegerRange() } });

        [Fact]
        public void BoundedSequenceOverItsBoundIsRejectedOnDecode()
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            new ParameterDescriptor().Encode(encoder);
            byte[] bytes = encoder.ToArray();
            // The last 4 bytes are the empty integer_range count: declare 2 elements.
            bytes[bytes.Length - 4] = 2;
            var e = Assert.Throws<CdrDecodingException>(() => Decode<ParameterDescriptor>(bytes));
            Assert.Contains("exceeds maximum 1", e.Message);
        }

        // MARK: - Bounded strings (fixture_msgs/BoundedStrings)

        private static readonly byte[] AtBound = Concat(
            Header,
            new byte[] { 0x06, 0x00, 0x00, 0x00, 0x61, 0x62, 0x63, 0x64, 0x65, 0x00, 0x00, 0x00 },
            new byte[] { 0x04, 0x00, 0x00, 0x00, 0x61, 0x62, 0x63, 0x00 },
            new byte[] { 0x02, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00 },
            new byte[] { 0x01, 0x00, 0x00, 0x00 },
            new byte[] { 0x05, 0x00, 0x00, 0x00, 0x77, 0x78, 0x79, 0x7A, 0x00 });

        private static BoundedStrings Strings(string name = "", string[]? pair = null, string[]? tags = null) =>
            new BoundedStrings { Name = name, Pair = pair ?? new[] { "", "" }, Tags = tags ?? Array.Empty<string>() };

        private static void AssertStringTooLong(BoundedStrings value, string field, int maximum, int actual)
        {
            var e = Assert.Throws<CdrSerializationException>(() => Encode(value));
            Assert.Equal($"Field '{field}' is a string of at most {maximum} bytes but holds {actual}", e.Message);
        }

        [Fact]
        public void StringsAtTheirBoundEncodeToGoldenBytes() =>
            Assert.Equal(AtBound, Encode(Strings("abcde", new[] { "abc", "d" }, new[] { "wxyz" })));

        [Fact]
        public void StringOverItsBoundThrows() => AssertStringTooLong(Strings("abcdef"), "Name", 5, 6);

        [Fact]
        public void BoundCountsBytesNotCharacters()
        {
            Encode(Strings("éé"));
            AssertStringTooLong(Strings("ééé"), "Name", 5, 6);
        }

        [Fact]
        public void ArrayElementOverItsBoundThrows() => AssertStringTooLong(Strings(pair: new[] { "abcd", "" }), "Pair", 3, 4);

        [Fact]
        public void SequenceElementOverItsBoundThrows() => AssertStringTooLong(Strings(tags: new[] { "abcde" }), "Tags", 4, 5);

        [Fact]
        public void StringsAtTheirBoundDecode() =>
            Assert.Equal(Strings("abcde", new[] { "abc", "d" }, new[] { "wxyz" }), Decode<BoundedStrings>(AtBound));

        [Fact]
        public void StringOverItsBoundIsRejected()
        {
            var bytes = AtBound.ToList();
            bytes.RemoveRange(4, 10);
            bytes.InsertRange(4, new byte[] { 0x07, 0x00, 0x00, 0x00, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66 });
            bytes.Insert(14, 0x00);
            var e = Assert.Throws<CdrDecodingException>(() => Decode<BoundedStrings>(bytes.ToArray()));
            Assert.Equal("CDR string holds 6 bytes which exceeds its bound of 5", e.Message);
        }

        [Fact]
        public void SequenceElementOverItsBoundIsRejected()
        {
            byte[] bytes = Concat(AtBound.Take(36).ToArray(), new byte[] { 0x06, 0x00, 0x00, 0x00, 0x77, 0x78, 0x79, 0x7A, 0x7B, 0x00 });
            var e = Assert.Throws<CdrDecodingException>(() => Decode<BoundedStrings>(bytes));
            Assert.Equal("CDR string holds 5 bytes which exceeds its bound of 4", e.Message);
        }

        // MARK: - Type information

        [Fact]
        public void ServiceTypeHashDefaultsToNull() =>
            Assert.Null(new Ros2ServiceTypeInfo("std_srvs/srv/Trigger", "std_srvs/srv/Trigger_Request", "std_srvs/srv/Trigger_Response").ServiceTypeHash);

        [Fact]
        public void CancelGoalServiceTypeHash() =>
            Assert.Equal("RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a", CancelGoal.TypeInfo.ServiceTypeHash);

        [Fact]
        public void RclInterfacesServiceTypeHashes()
        {
            Assert.Equal("RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc", GetParameters.TypeInfo.ServiceTypeHash);
            Assert.Equal("RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0", SetParameters.TypeInfo.ServiceTypeHash);
            Assert.Equal("RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d", ListParameters.TypeInfo.ServiceTypeHash);
        }

        [Fact]
        public void ActionServiceHashesDefaultToNull()
        {
            var info = new Ros2ActionTypeInfo("example_interfaces/action/Fibonacci", "RIHS01_g", "RIHS01_r", "RIHS01_f",
                "RIHS01_sgrq", "RIHS01_sgrp", "RIHS01_grrq", "RIHS01_grrp", "RIHS01_fm");
            Assert.Equal("RIHS01_fm", info.FeedbackMessageTypeHash);
            Assert.Null(info.SendGoalServiceTypeHash);
            Assert.Null(info.GetResultServiceTypeHash);
        }

        [Fact]
        public void ActFixtureHashesAreTheSwiftOnes()
        {
            var info = ActAction.TypeInfo;
            Assert.Equal("fixture_msgs/action/Act", info.ActionName);
            Assert.Equal("RIHS01_b8b7600fe73a98d7107e3d639f7d13dd121a8f12ec300a62c573acd211ad42b7", info.GoalTypeHash);
            Assert.Equal("RIHS01_0699ffcc119daabb6bc1e8b081f0cf4ae2447d9a24fc4a7370f427a434bd7191", info.ResultTypeHash);
            Assert.Equal("RIHS01_ec0935c080b949cdd9f86e8c40e3cc1d52ac53761dfdfb7d84cc0961e5e67b8b", info.FeedbackTypeHash);
            Assert.Equal("RIHS01_22d54771d8d85fc456af209b3e8a505301abbb22783eaf3f21247cc21d5c2bb7", info.SendGoalRequestTypeHash);
            Assert.Equal("RIHS01_698b5552b9a818944890898a9e6744255b47f97f87939336bca563b3c843b9f7", info.SendGoalResponseTypeHash);
            Assert.Equal("RIHS01_f9146aac8360004a3b3d17249cf08729c3c53b8259fdfac9a5bbbfe8ae045766", info.GetResultRequestTypeHash);
            Assert.Equal("RIHS01_6c398a543d3679dfc83947df1ad599f5a5744dc69595d4fa1a1a0997e363dc84", info.GetResultResponseTypeHash);
            Assert.Equal("RIHS01_88a019abff2821a93d2497687c843f160b14222d3db1e96185a270f4492f0615", info.FeedbackMessageTypeHash);
            Assert.Equal("RIHS01_5d51c79cac3c8719c95c7a366df5a66ea0ab42941b3f54bece4fe00c97509b0f", info.SendGoalServiceTypeHash);
            Assert.Equal("RIHS01_61dad0729d4ae8cd6bd5d564e33a7003fab0801b4fc39e5fa7efa070e5e90a27", info.GetResultServiceTypeHash);
        }

        [Fact]
        public void TypeInfoForHasNoHashesOnHumbleOnly()
        {
            foreach (var distro in Ros2DistroExtensions.All)
            {
                bool hashes = distro.SupportsTypeHash();
                var message = Time.TypeInfoFor(distro);
                Assert.Equal(Time.TypeInfo.TypeName, message.TypeName);
                Assert.NotNull(Time.TypeInfo.TypeHash);
                Assert.Equal(hashes ? Time.TypeInfo.TypeHash : null, message.TypeHash);
                Assert.Equal(message.TypeHash, new Time().GetTypeInfo(distro).TypeHash);

                var service = CancelGoal.TypeInfoFor(distro);
                var serviceDefault = CancelGoal.TypeInfo;
                Assert.Equal(serviceDefault.ServiceName, service.ServiceName);
                Assert.Equal(serviceDefault.RequestTypeName, service.RequestTypeName);
                Assert.Equal(serviceDefault.ResponseTypeName, service.ResponseTypeName);
                Assert.Equal(hashes ? serviceDefault.RequestTypeHash : null, service.RequestTypeHash);
                Assert.Equal(hashes ? serviceDefault.ResponseTypeHash : null, service.ResponseTypeHash);
                Assert.Equal(hashes ? serviceDefault.ServiceTypeHash : null, service.ServiceTypeHash);
                Assert.Same(service, CancelGoal.Descriptor.GetTypeInfo(distro));

                var action = ActAction.TypeInfoFor(distro);
                var d = ActAction.TypeInfo;
                Assert.Equal(d.ActionName, action.ActionName);
                var pairs = new[]
                {
                    (action.GoalTypeHash, d.GoalTypeHash), (action.ResultTypeHash, d.ResultTypeHash),
                    (action.FeedbackTypeHash, d.FeedbackTypeHash), (action.SendGoalRequestTypeHash, d.SendGoalRequestTypeHash),
                    (action.SendGoalResponseTypeHash, d.SendGoalResponseTypeHash),
                    (action.GetResultRequestTypeHash, d.GetResultRequestTypeHash),
                    (action.GetResultResponseTypeHash, d.GetResultResponseTypeHash),
                    (action.FeedbackMessageTypeHash, d.FeedbackMessageTypeHash),
                    (action.SendGoalServiceTypeHash, d.SendGoalServiceTypeHash),
                    (action.GetResultServiceTypeHash, d.GetResultServiceTypeHash),
                };
                foreach (var (got, baseline) in pairs)
                {
                    Assert.NotNull(baseline);
                    Assert.Equal(hashes ? baseline : null, got);
                }
            }
        }

        // MARK: - Shapes that differ among distributions (fixture_msgs/ModernVarying, Grow)

        private static ModernVarying Varying() =>
            new ModernVarying { A = 1, SinceJazzy = 1.5f, KiltedOnly = 9, UntilLyrical = "x", SinceLyrical = -2.25 };

        [Fact]
        public void SinceLyricalFieldIsWrittenOnLyricalAndRollingOnly()
        {
            byte[] minusTwoPointTwoFive = BitConverter.GetBytes(-2.25);
            var expectedCount = new[] { (Ros2Distro.Humble, 14), (Ros2Distro.Jazzy, 18), (Ros2Distro.Kilted, 22), (Ros2Distro.Lyrical, 20), (Ros2Distro.Rolling, 20) };
            foreach (var (distro, count) in expectedCount)
            {
                byte[] bytes = Encode(Varying(), distro);
                Assert.Equal(count, bytes.Length);
                Assert.Equal(distro >= Ros2Distro.Lyrical, bytes.Skip(bytes.Length - 8).SequenceEqual(minusTwoPointTwoFive));
                var decoded = Decode<ModernVarying>(bytes, distro);
                Assert.Equal(1, decoded.A);
                Assert.Equal(distro >= Ros2Distro.Jazzy ? 1.5f : 0f, decoded.SinceJazzy);
                Assert.Equal(distro == Ros2Distro.Kilted ? 9 : 7, decoded.KiltedOnly);
                Assert.Equal(distro < Ros2Distro.Lyrical ? "x" : "", decoded.UntilLyrical);
                Assert.Equal(distro >= Ros2Distro.Lyrical ? -2.25 : 0.0, decoded.SinceLyrical);
            }
        }

        [Fact]
        public void JazzyShapedPayloadDecodesWithTheFieldAtItsDefault()
        {
            byte[] bytes = Encode(Varying());
            Assert.Equal(Encode(Varying(), Ros2Distro.Jazzy), bytes);
            Assert.Equal(new ModernVarying { A = 1, SinceJazzy = 1.5f, KiltedOnly = 7, UntilLyrical = "x", SinceLyrical = 0 },
                Decode<ModernVarying>(bytes));
        }

        [Fact]
        public void TypeWhoseHashDiffersAmongDistributionsReportsEachOne()
        {
            string? jazzy = ModernVarying.TypeInfoFor(Ros2Distro.Jazzy).TypeHash;
            string? kilted = ModernVarying.TypeInfoFor(Ros2Distro.Kilted).TypeHash;
            string? lyrical = ModernVarying.TypeInfoFor(Ros2Distro.Lyrical).TypeHash;
            Assert.Null(ModernVarying.TypeInfoFor(Ros2Distro.Humble).TypeHash);
            Assert.Equal(jazzy, ModernVarying.TypeInfo.TypeHash);
            Assert.Equal(lyrical, ModernVarying.TypeInfoFor(Ros2Distro.Rolling).TypeHash);
            Assert.Equal("RIHS01_97dd4ad2462d9345f7577e9404897705837a490f11bb7b4721fdf0eb25f1ac0e", jazzy);
            Assert.Equal("RIHS01_d775f0349b043eb1f93b636728fa1d308b253c54174d1227c70eb000d39161bd", kilted);
            Assert.Equal("RIHS01_1c4dc7c8fca4a4bf2ae9af936335228d2266f2dd6ad52be5e5cc36e18588f1dd", lyrical);
        }

        [Fact]
        public void DistributionWithoutFieldsWritesAndReadsOneZeroByte()
        {
            var value = new Grow { Old = 3, X = -2.25 };
            var expected = new[]
            {
                (Ros2Distro.Humble, Concat(Header, new byte[] { 3, 0, 0, 0 })),
                (Ros2Distro.Jazzy, Concat(Header, new byte[] { 0 })),
                (Ros2Distro.Kilted, Concat(Header, new byte[] { 0 })),
                (Ros2Distro.Lyrical, Concat(Header, BitConverter.GetBytes(-2.25))),
            };
            foreach (var (distro, bytes) in expected)
            {
                Assert.Equal(bytes, Encode(value, distro));
                Decode<Grow>(bytes, distro);
            }
        }
    }
}
