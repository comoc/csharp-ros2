// Ports of swift-ros2-rosidl Tests/SwiftROS2CDRTests/MessageDescriptionTests.swift and
// swift-ros2-common-interfaces Tests/CommonInterfacesTests/MessageDescriptionTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using FixtureMsgs.Msg;
using GeometryMsgs.Msg;
using NavMsgs.Msg;
using RclInterfaces.Msg;
using SensorMsgs.Msg;
using StdMsgs.Msg;
using Xunit;

namespace CSharpROS2.Messages.Tests
{
    public class MessageDescriptionTests
    {
        private static readonly string Separator = new string('=', 80);

        private static Ros2MessageDescription DescriptionOf(Type type) =>
            (Ros2MessageDescription)type.GetField("TypeDescription", BindingFlags.Public | BindingFlags.Static)!.GetValue(null)!;

        private static Ros2MessageTypeInfo TypeInfoOf(Type type) =>
            (Ros2MessageTypeInfo)type.GetProperty("TypeInfo", BindingFlags.Public | BindingFlags.Static)!.GetValue(null)!;

        // MARK: - rcl_interfaces

        [Fact]
        public void FieldsUseROSNamesInDefinitionOrder()
        {
            var d = ParameterDescriptor.TypeDescription;
            Assert.Equal(new[] { "name", "type", "description", "additional_constraints", "read_only", "dynamic_typing",
                "floating_point_range", "integer_range" }, d.Fields.Select(f => f.Name));
            Assert.Equal(Ros2FieldType.Sequence(Ros2FieldType.OfMessage(FloatingPointRange.TypeDescription), 1), d.Fields[6].Type);
            Assert.Equal("false", d.Fields[4].DefaultValue);
            Assert.Equal(ParameterDescriptor.TypeInfo.TypeName, d.RosTypeName);
            Assert.Equal(4, d.FieldIndex("read_only"));
            Assert.Equal(-1, d.FieldIndex("readOnly"));
        }

        [Fact]
        public void ValueOfFieldReadsEveryKind()
        {
            var value = new ParameterValue
            {
                Type = ParameterType.PARAMETER_INTEGER, BoolValue = true, IntegerValue = -42, DoubleValue = 2.5,
                StringValue = "text", ByteArrayValue = new byte[] { 0xAA, 0x01 }, BoolArrayValue = new[] { false, true },
                IntegerArrayValue = new long[] { 7, -8, 9 }, DoubleArrayValue = new[] { 0.25 }, StringArrayValue = new[] { "a", "b" },
            };
            Assert.Equal(ParameterType.PARAMETER_INTEGER, value.GetFieldValue("type")!.Number);
            Assert.Equal(1, value.GetFieldValue("bool_value")!.Number);
            Assert.Equal(-42, value.GetFieldValue("integer_value")!.Number);
            Assert.Equal(2.5, value.GetFieldValue("double_value")!.Number);
            Assert.Equal("text", value.GetFieldValue("string_value")!.StringValue);
            Assert.Null(value.GetFieldValue("string_value")!.Number);
            var bytes = value.GetFieldValue("byte_array_value")!.ArrayValue;
            Assert.Equal(new double?[] { 0xAA, 0x01 }, bytes.Select(b => b.Number));
            Assert.Equal(Ros2FieldValueKind.UInt, bytes[0].Kind);
            var integers = value.GetFieldValue("integer_array_value")!.ArrayValue;
            Assert.Equal(3, integers.Count);
            Assert.Equal(-8, integers[1].IntValue);
            Assert.Equal(new double?[] { 0, 1 }, value.GetFieldValue("bool_array_value")!.ArrayValue.Select(b => b.Number));
            Assert.Equal(new double?[] { 0.25 }, value.GetFieldValue("double_array_value")!.ArrayValue.Select(b => b.Number));
            Assert.Equal("b", value.GetFieldValue("string_array_value")!.ArrayValue[1].StringValue);
        }

        [Fact]
        public void NestedMessageIsReadThroughItsOwnDescription()
        {
            var log = new Log { Stamp = new Time { Sec = 12, Nanosec = 34 }, Level = Log.WARN, Name = "node" };
            var stamp = log.GetFieldValue("stamp")!.MessageValue;
            Assert.Equal(12, stamp.GetFieldValue("sec")!.Number);
            Assert.Equal(34u, ((Time)stamp).Nanosec);
            Assert.Equal(Log.WARN, log.GetFieldValue("level")!.Number);
            var ev = new ParameterEvent { NewParameters = new[] { new Parameter { Name = "a", Value = new ParameterValue { DoubleValue = 1.5 } } } };
            var parameter = ev.GetFieldValue("new_parameters")!.ArrayValue[0].MessageValue;
            Assert.Equal(1.5, parameter.GetFieldValue("value")!.MessageValue.GetFieldValue("double_value")!.Number);
        }

        [Fact]
        public void NoValueOutsideTheFields()
        {
            var time = new Time { Sec = 1, Nanosec = 2 };
            Assert.Null(time.GetFieldValue(-1));
            Assert.Null(time.GetFieldValue(Time.TypeDescription.Fields.Count));
            Assert.Null(time.GetFieldValue("nanoseconds"));
            Assert.NotNull(time.GetFieldValue(Time.TypeDescription.Fields.Count - 1));
        }

        [Fact]
        public void DefinitionListsEachDependencyAfterTheType() =>
            Assert.Equal(string.Join("\n",
                "string name", "uint8 type", "string description", "string additional_constraints", "bool read_only false",
                "bool dynamic_typing false", "rcl_interfaces/FloatingPointRange[<=1] floating_point_range",
                "rcl_interfaces/IntegerRange[<=1] integer_range", Separator, "MSG: rcl_interfaces/FloatingPointRange",
                "float64 from_value", "float64 to_value", "float64 step", Separator, "MSG: rcl_interfaces/IntegerRange",
                "int64 from_value", "int64 to_value", "uint64 step", ""),
                ParameterDescriptor.TypeDescription.MessageDefinition(Ros2Distro.Jazzy));

        [Fact]
        public void DefinitionVisitsDependenciesDepthFirstAndOnce()
        {
            string text = ParameterEvent.TypeDescription.MessageDefinition(Ros2Distro.Lyrical);
            Assert.Equal(new[] { "MSG: builtin_interfaces/Time", "MSG: rcl_interfaces/Parameter", "MSG: rcl_interfaces/ParameterValue" },
                text.Split('\n').Where(l => l.StartsWith("MSG: ", StringComparison.Ordinal)));
            Assert.StartsWith("builtin_interfaces/Time stamp\nstring node\n", text);
            Assert.Contains("rcl_interfaces/Parameter[] deleted_parameters\n", text);
            Assert.Contains("MSG: rcl_interfaces/ParameterValue\nuint8 type\nbool bool_value\n", text);
            Assert.Contains("\nstring[] string_array_value\n", text);
        }

        [Fact]
        public void DefinitionStartsWithTheConstants()
        {
            string text = Log.TypeDescription.MessageDefinition(Ros2Distro.Kilted);
            Assert.StartsWith("uint8 DEBUG=10\nuint8 INFO=20\nuint8 WARN=30\nuint8 ERROR=40\nuint8 FATAL=50\n"
                + "builtin_interfaces/Time stamp\nuint8 level\n", text);
            Assert.Equal(new[] { "DEBUG", "INFO", "WARN", "ERROR", "FATAL" }, Log.TypeDescription.Constants.Select(c => c.Name));
            Assert.Empty(Time.TypeDescription.Constants);
        }

        [Fact]
        public void DefinitionHasTheFieldsOfTheDistribution()
        {
            string[] Lines(Ros2Distro distro) => ModernVarying.TypeDescription.MessageDefinition(distro).Split(new[] { '\n' }, StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(new[] { "int32 a", "string until_lyrical" }, Lines(Ros2Distro.Humble));
            Assert.Equal(new[] { "int32 a", "float32 since_jazzy", "string until_lyrical" }, Lines(Ros2Distro.Jazzy));
            Assert.Equal(new[] { "int32 a", "float32 since_jazzy", "uint8 kilted_only 7", "string until_lyrical" }, Lines(Ros2Distro.Kilted));
            Assert.Equal(new[] { "int32 a", "float32 since_jazzy", "float64 since_lyrical" }, Lines(Ros2Distro.Lyrical));
            Assert.Equal(Lines(Ros2Distro.Lyrical), Lines(Ros2Distro.Rolling));
            var kiltedOnly = ModernVarying.TypeDescription.Fields[2];
            Assert.Equal(new[] { Ros2Distro.Kilted }, Ros2DistroExtensions.All.Where(kiltedOnly.IsPresent));
        }

        [Fact]
        public void RuntimeTypeListsHoldThePackagesMessagesByName()
        {
            var names = RclInterfaces.RclInterfacesMessageTypes.All.Select(t => DescriptionOf(t).RosTypeName).ToList();
            Assert.Equal(names.OrderBy(n => n, StringComparer.Ordinal), names);
            Assert.Contains("rcl_interfaces/msg/ParameterDescriptor", names);
            Assert.DoesNotContain(names, n => n.Contains("/srv/"));
            foreach (var type in RclInterfaces.RclInterfacesMessageTypes.All)
                Assert.Equal(DescriptionOf(type).RosTypeName, TypeInfoOf(type).TypeName);
            Assert.Equal(2, BuiltinInterfaces.BuiltinInterfacesMessageTypes.All.Count);
        }

        // MARK: - common_interfaces

        private static readonly IReadOnlyList<Type> CommonTypes = new[]
        {
            DiagnosticMsgs.DiagnosticMsgsMessageTypes.All, GeometryMsgs.GeometryMsgsMessageTypes.All, NavMsgs.NavMsgsMessageTypes.All,
            SensorMsgs.SensorMsgsMessageTypes.All, ShapeMsgs.ShapeMsgsMessageTypes.All, StdMsgs.StdMsgsMessageTypes.All,
            StereoMsgs.StereoMsgsMessageTypes.All, Tf2Msgs.Tf2MsgsMessageTypes.All, TrajectoryMsgs.TrajectoryMsgsMessageTypes.All,
            VisualizationMsgs.VisualizationMsgsMessageTypes.All,
        }.SelectMany(t => t).ToList();

        [Fact]
        public void CommonTypeListsHoldEveryMessageOnce()
        {
            var names = CommonTypes.Select(t => DescriptionOf(t).RosTypeName).ToList();
            Assert.Equal(124, names.Count);
            Assert.Equal(names.Count, names.Distinct().Count());
            Assert.All(names, n => Assert.Contains("/msg/", n));
            var sensor = SensorMsgs.SensorMsgsMessageTypes.All.Select(t => DescriptionOf(t).RosTypeName).ToList();
            Assert.Equal(sensor.OrderBy(n => n, StringComparer.Ordinal), sensor);
            foreach (var type in CommonTypes)
            {
                Assert.Equal(DescriptionOf(type).RosTypeName, TypeInfoOf(type).TypeName);
                Assert.True(typeof(IRos2Message).IsAssignableFrom(type));
            }
        }

        [Fact]
        public void EveryFieldReadsAValueOfItsType()
        {
            var zeros = new byte[4 + (1 << 16)];
            zeros[1] = 1;
            foreach (var type in CommonTypes)
            {
                var message = (IRos2DescribedMessage)Activator.CreateInstance(type)!;
                ((ICdrSerializable)message).Decode(new CdrDecoder(zeros));
                var fields = message.Description.Fields;
                for (int i = 0; i < fields.Count; i++)
                {
                    var value = message.GetFieldValue(i);
                    Assert.NotNull(value);
                    Assert.True(Matches(value!, fields[i].Type), $"{message.Description.RosTypeName}.{fields[i].Name}");
                }
                Assert.Null(message.GetFieldValue(fields.Count));
            }
        }

        [Fact]
        public void LaserScanFieldsByROSName()
        {
            var scan = new LaserScan { AngleMin = -1.5f, Ranges = new[] { 1f, 2.5f } };
            Assert.Equal(new[] { "header", "angle_min", "angle_max" }, LaserScan.TypeDescription.Fields.Take(3).Select(f => f.Name));
            Assert.Equal(-1.5, scan.GetFieldValue("angle_min")!.Number);
            Assert.Null(scan.GetFieldValue("angleMin"));
            Assert.Equal(new double?[] { 1, 2.5 }, scan.GetFieldValue("ranges")!.ArrayValue.Select(r => r.Number));
        }

        [Fact]
        public void NestedFieldsAreReadThroughTheirMessages()
        {
            var odometry = new Odometry
            {
                Header = Header.Create(5, 6, "odom"),
                Twist = new TwistWithCovariance { Twist = new Twist { Linear = new Vector3 { X = 0.75 } } },
            };
            var linear = odometry.GetFieldValue("twist")!.MessageValue.GetFieldValue("twist")!.MessageValue.GetFieldValue("linear")!.MessageValue;
            Assert.Equal(0.75, linear.GetFieldValue("x")!.Number);
            var stamp = odometry.GetFieldValue("header")!.MessageValue.GetFieldValue("stamp")!.MessageValue;
            Assert.Equal(5, stamp.GetFieldValue("sec")!.Number);
        }

        [Fact]
        public void ImuDefinitionListsItsDependenciesOnce() =>
            Assert.Equal(string.Join("\n",
                "std_msgs/Header header", "geometry_msgs/Quaternion orientation", "float64[9] orientation_covariance",
                "geometry_msgs/Vector3 angular_velocity", "float64[9] angular_velocity_covariance",
                "geometry_msgs/Vector3 linear_acceleration", "float64[9] linear_acceleration_covariance",
                Separator, "MSG: std_msgs/Header", "builtin_interfaces/Time stamp", "string frame_id",
                Separator, "MSG: builtin_interfaces/Time", "int32 sec", "uint32 nanosec",
                Separator, "MSG: geometry_msgs/Quaternion", "float64 x 0.0", "float64 y 0.0", "float64 z 0.0", "float64 w 1.0",
                Separator, "MSG: geometry_msgs/Vector3", "float64 x", "float64 y", "float64 z", ""),
                Imu.TypeDescription.MessageDefinition(Ros2Distro.Jazzy));

        [Fact]
        public void BatteryStateDefinitionStartsWithItsConstants()
        {
            string text = BatteryState.TypeDescription.MessageDefinition(Ros2Distro.Lyrical);
            Assert.StartsWith("uint8 POWER_SUPPLY_STATUS_UNKNOWN=0\n", text);
            Assert.Contains("\nstd_msgs/Header header\nfloat32 voltage\n", text);
            Assert.Equal(23, BatteryState.TypeDescription.Constants.Count);
        }

        private static bool Matches(Ros2FieldValue value, Ros2FieldType type)
        {
            switch (value.Kind)
            {
                case Ros2FieldValueKind.Bool: return type.Kind == Ros2FieldKind.Bool;
                case Ros2FieldValueKind.Int:
                    return type.Kind is Ros2FieldKind.Char or Ros2FieldKind.Int8 or Ros2FieldKind.Int16 or Ros2FieldKind.Int32 or Ros2FieldKind.Int64;
                case Ros2FieldValueKind.UInt:
                    return type.Kind is Ros2FieldKind.Byte or Ros2FieldKind.UInt8 or Ros2FieldKind.UInt16 or Ros2FieldKind.UInt32 or Ros2FieldKind.UInt64;
                case Ros2FieldValueKind.Float: return type.Kind is Ros2FieldKind.Float32 or Ros2FieldKind.Float64;
                case Ros2FieldValueKind.String: return type.Kind is Ros2FieldKind.String or Ros2FieldKind.WString;
                case Ros2FieldValueKind.Message:
                    return type.Kind == Ros2FieldKind.Message && value.MessageValue.Description.RosTypeName == type.Message!.RosTypeName;
                case Ros2FieldValueKind.Array:
                    if (type.Kind == Ros2FieldKind.Array)
                        return value.ArrayValue.Count == type.Length && value.ArrayValue.All(e => Matches(e, type.Element!));
                    return type.Kind == Ros2FieldKind.Sequence && value.ArrayValue.All(e => Matches(e, type.Element!));
                default: return false;
            }
        }
    }
}
