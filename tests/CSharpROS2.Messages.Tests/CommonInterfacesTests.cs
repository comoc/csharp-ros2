// Ports of swift-ros2-common-interfaces Tests/CommonInterfacesTests: DistroShapeTests,
// EmptyMessageWireContractTests, HeaderHelperTests, TFMessageBoundsTests, plus the sensor_msgs helpers.

using System;
using System.Linq;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using GeometryMsgs.Msg;
using SensorMsgs;
using SensorMsgs.Msg;
using StdMsgs.Msg;
using Tf2Msgs.Msg;
using Xunit;

namespace CSharpROS2.Messages.Tests
{
    public class CommonInterfacesTests
    {
        private static byte[] Encode(ICdrSerializable value, CdrEncoder encoder)
        {
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        // MARK: - Shapes per distribution

        [Fact]
        public void HumbleRangeOmitsVarianceAndRoundTrips()
        {
            var range = new SensorMsgs.Msg.Range { Range_ = 1.25f, Variance = 0.5f };
            byte[] humble = Encode(range, new CdrEncoder(isLegacySchema: true));
            byte[] modern = Encode(range, new CdrEncoder());
            Assert.Equal(4, modern.Length - humble.Length);
            var decoded = Cdr.Read<SensorMsgs.Msg.Range>(new CdrDecoder(humble, isLegacySchema: true));
            Assert.Equal(1.25f, decoded.Range_);
            Assert.Equal(0f, decoded.Variance);
            // A modern decoder needs the variance bytes the Humble payload lacks.
            Assert.ThrowsAny<Exception>(() => Cdr.Read<SensorMsgs.Msg.Range>(new CdrDecoder(humble)));
        }

        [Fact]
        public void RangeHashPerDistribution()
        {
            Assert.Null(SensorMsgs.Msg.Range.TypeInfoFor(Ros2Distro.Humble).TypeHash);
            Assert.Equal(SensorMsgs.Msg.Range.TypeInfo.TypeHash, SensorMsgs.Msg.Range.TypeInfoFor(Ros2Distro.Lyrical).TypeHash);
            Assert.Equal(SensorMsgs.Msg.Range.TypeInfo.TypeHash, SensorMsgs.Msg.Range.TypeInfoFor(Ros2Distro.Rolling).TypeHash);
            Assert.Equal("RIHS01_b42b62562e93cbfe9d42b82fe5994dfa3d63d7d5c90a317981703f7388adff3a", SensorMsgs.Msg.Range.TypeInfo.TypeHash);
        }

        [Fact]
        public void RangeDefinitionHasVarianceFromJazzyOn()
        {
            Assert.DoesNotContain("variance", SensorMsgs.Msg.Range.TypeDescription.MessageDefinition(Ros2Distro.Humble));
            Assert.Contains("\nfloat32 variance", SensorMsgs.Msg.Range.TypeDescription.MessageDefinition(Ros2Distro.Jazzy));
        }

        [Fact]
        public void DefaultQuaternionIsIdentity()
        {
            Assert.Equal(1.0, new Quaternion().W);
            Assert.Equal(new Quaternion(), Quaternion.Identity);
            Assert.Equal(1.0, new Pose().Orientation.W);
        }

        [Fact]
        public void TriggerHashesAreTheSwiftOnes()
        {
            var info = StdSrvs.Srv.Trigger.TypeInfo;
            Assert.Equal("std_srvs/srv/Trigger", info.ServiceName);
            Assert.Equal("RIHS01_d010825374ce8918e72bfd826c82603e60f45419e932ea976f807b74a863a199", info.RequestTypeHash);
            Assert.Equal("RIHS01_2d946c21e2fc3f1e9ca6986a8191d85fcc70097a8bb7771a053564bc47009cdf", info.ResponseTypeHash);
            Assert.Equal("RIHS01_eeff2cd6fa5ad9d27cdf4dec64818317839b62f212a91e6b5304b634b2062c5f", info.ServiceTypeHash);
        }

        // MARK: - Empty message wire contract

        [Fact]
        public void EmptyMsgEncodesTheRosidlSentinelByte() =>
            Assert.Equal(new byte[] { 0, 1, 0, 0, 0 }, Encode(new Empty(), new CdrEncoder()));

        [Fact]
        public void EmptyMsgDecodesARosidlPayload()
        {
            var decoder = new CdrDecoder(new byte[] { 0, 1, 0, 0, 0 });
            Cdr.Read<Empty>(decoder);
            Assert.Equal(0, decoder.RemainingBytes);
        }

        [Fact]
        public void EmptySrvHalvesAgreeWithTheMessageContract() =>
            Assert.Equal(Encode(new Empty(), new CdrEncoder()), Encode(new StdSrvs.Srv.Empty_Request(), new CdrEncoder()));

        // MARK: - Header helpers

        [Fact]
        public void NowStampsTheWallClockAndFrame()
        {
            double before = Math.Floor(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0);
            var header = Header.Now("imu_link");
            double after = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0 + 0.001;
            Assert.Equal("imu_link", header.FrameId);
            Assert.InRange(header.TimestampNanoseconds / 1e9, before, after);
        }

        [Fact]
        public void FlatStampAccessorsRoundTrip()
        {
            var header = Header.Create(3_000_000_000, 5, "map");
            Assert.Equal(3_000_000_000u, header.Sec);
            Assert.Equal(unchecked((int)3_000_000_000u), header.Stamp.Sec);
            header.Nanosec = 7;
            Assert.Equal(7u, header.Stamp.Nanosec);
        }

        // MARK: - TFMessage bounds

        [Fact]
        public void TFMessageRejectsOversizedTransformCount()
        {
            var e = Assert.Throws<CdrDecodingException>(() =>
                Cdr.Read<TFMessage>(new CdrDecoder(new byte[] { 0, 1, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF })));
            Assert.Contains("exceeds maximum", e.Message);
        }

        [Fact]
        public void TFMessageRoundTrips()
        {
            var msg = new TFMessage
            {
                Transforms = new[]
                {
                    new TransformStamped
                    {
                        Header = Header.Create(1, 2, "map"), ChildFrameId = "base_link",
                        Transform = new Transform
                        {
                            Translation = new Vector3 { X = 1.5, Y = -2.5, Z = 0.25 },
                            Rotation = new Quaternion { X = 0, Y = 0, Z = 0.7071, W = 0.7071 },
                        },
                    },
                    new TransformStamped
                    {
                        Header = Header.Create(3, 4, "odom"), ChildFrameId = "laser",
                        Transform = new Transform { Translation = new Vector3 { Z = 1 }, Rotation = Quaternion.Identity },
                    },
                },
            };
            byte[] bytes = Cdr.Serialize(msg);
            Assert.Equal(msg.Transforms, Cdr.Deserialize<TFMessage>(bytes).Transforms);
        }

        // MARK: - sensor_msgs helpers

        [Fact]
        public void CovarianceConstants()
        {
            Assert.Equal(-1.0, SensorMsgs.CovarianceConstants.Unknown);
            Assert.Equal(Enumerable.Repeat(-1.0, 9), SensorMsgs.CovarianceConstants.UnknownCovariance3x3());
            Assert.Equal(new double[9], SensorMsgs.CovarianceConstants.ZeroCovariance3x3());
        }

        [Fact]
        public void BatteryStateFactoryDefaultsUnmeasuredQuantitiesToNaN()
        {
            var state = BatteryState.Create(voltage: 12.5f, powerSupplyStatus: BatteryPowerSupplyStatus.Charging);
            Assert.Equal(12.5f, state.Voltage);
            Assert.True(float.IsNaN(state.Temperature) && float.IsNaN(state.Percentage));
            Assert.Equal(BatteryState.POWER_SUPPLY_STATUS_CHARGING, state.PowerSupplyStatus);
            Assert.True(state.Present);
        }

        [Fact]
        public void RangeAndNavSatFixFactories()
        {
            Assert.Equal(SensorMsgs.Msg.Range.INFRARED, SensorMsgs.Msg.Range.Create(RangeRadiationType.Infrared, range: 2f).RadiationType);
            var fix = NavSatFix.Create(NavSatFixCovarianceType.Known, positionCovariance: new[] { 1.0 });
            Assert.Equal(new double[9], fix.PositionCovariance);
            Assert.True(double.IsNaN(fix.Altitude));
            Assert.Equal(NavSatFix.COVARIANCE_TYPE_KNOWN, fix.PositionCovarianceType);
            Assert.Equal(NavSatStatus.STATUS_NO_FIX, NavSatStatus.StatusNoFix);
        }

        [Fact]
        public void PointFieldHelpers()
        {
            Assert.Equal(new[] { "x", "y", "z", "rgb" }, PointField.XyzrgbFields.Select(f => f.Name));
            Assert.Equal(new uint[] { 0, 4, 8 }, PointField.XyzFields.Select(f => f.Offset));
            Assert.Equal(PointField.UINT32, PointField.Rgb().Datatype);
            Assert.Equal(8, PointFieldDataType.Float64.ByteSize());
            Assert.Equal(1, PointFieldDataType.Int8.ByteSize());
        }

        [Fact]
        public void RegionOfInterestFullFrame()
        {
            var roi = RegionOfInterest.FullFrame(640, 480);
            Assert.Equal((0u, 0u, 480u, 640u, false), (roi.XOffset, roi.YOffset, roi.Height, roi.Width, roi.DoRectify));
        }
    }
}
