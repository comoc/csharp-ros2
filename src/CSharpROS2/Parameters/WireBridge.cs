// Port of swift-ros2 Sources/SwiftROS2/Parameters/WireBridge.swift
// Translation between the public Ros2* parameter types and the RclInterfaces wire types.

using RclInterfaces.Msg;

namespace CSharpROS2
{
    internal static class WireBridge
    {
        public static Ros2ParameterValue FromWire(ParameterValue wire)
        {
            switch (wire.Type)
            {
                case 1: return Ros2ParameterValue.Bool(wire.BoolValue);
                case 2: return Ros2ParameterValue.Integer(wire.IntegerValue);
                case 3: return Ros2ParameterValue.Double(wire.DoubleValue);
                case 4: return Ros2ParameterValue.String(wire.StringValue);
                case 5: return Ros2ParameterValue.ByteArray(wire.ByteArrayValue);
                case 6: return Ros2ParameterValue.BoolArray(wire.BoolArrayValue);
                case 7: return Ros2ParameterValue.IntegerArray(wire.IntegerArrayValue);
                case 8: return Ros2ParameterValue.DoubleArray(wire.DoubleArrayValue);
                case 9: return Ros2ParameterValue.StringArray(wire.StringArrayValue);
                default: return Ros2ParameterValue.NotSet;
            }
        }

        public static ParameterValue ToWire(this Ros2ParameterValue value)
        {
            var w = new ParameterValue { Type = (byte)value.Type };
            switch (value.Type)
            {
                case Ros2ParameterType.Bool: w.BoolValue = value.BoolValue; break;
                case Ros2ParameterType.Integer: w.IntegerValue = value.IntegerValue; break;
                case Ros2ParameterType.Double: w.DoubleValue = value.DoubleValue; break;
                case Ros2ParameterType.String: w.StringValue = value.StringValue; break;
                case Ros2ParameterType.ByteArray: w.ByteArrayValue = value.ByteArrayValue; break;
                case Ros2ParameterType.BoolArray: w.BoolArrayValue = value.BoolArrayValue; break;
                case Ros2ParameterType.IntegerArray: w.IntegerArrayValue = value.IntegerArrayValue; break;
                case Ros2ParameterType.DoubleArray: w.DoubleArrayValue = value.DoubleArrayValue; break;
                case Ros2ParameterType.StringArray: w.StringArrayValue = value.StringArrayValue; break;
            }
            return w;
        }

        // The wire IntegerRange.step is uint64; IntegerStep is long?. Round-trip through the bit pattern so the
        // pair is lossless even for negative steps.
        public static Ros2ParameterDescriptor FromWire(ParameterDescriptor wire)
        {
            var floating = wire.FloatingPointRange.Length > 0 ? wire.FloatingPointRange[0] : null;
            var integer = wire.IntegerRange.Length > 0 ? wire.IntegerRange[0] : null;
            var type = wire.Type <= 9 ? (Ros2ParameterType)wire.Type : Ros2ParameterType.NotSet;
            return new Ros2ParameterDescriptor(
                name: wire.Name,
                type: type,
                description: wire.Description_,
                additionalConstraints: wire.AdditionalConstraints,
                readOnly: wire.ReadOnly,
                dynamicTyping: wire.DynamicTyping,
                floatingPointRange: floating == null ? (ClosedRange<double>?)null : new ClosedRange<double>(floating.FromValue, floating.ToValue),
                floatingPointStep: floating?.Step,
                integerRange: integer == null ? (ClosedRange<long>?)null : new ClosedRange<long>(integer.FromValue, integer.ToValue),
                integerStep: integer == null ? (long?)null : unchecked((long)integer.Step));
        }

        public static ParameterDescriptor ToWire(this Ros2ParameterDescriptor d)
        {
            var w = new ParameterDescriptor
            {
                Name = d.Name,
                Type = (byte)d.Type,
                Description_ = d.Description,
                AdditionalConstraints = d.AdditionalConstraints,
                ReadOnly = d.ReadOnly,
                DynamicTyping = d.DynamicTyping,
            };
            if (d.FloatingPointRange is ClosedRange<double> fr)
            {
                w.FloatingPointRange = new[]
                {
                    new FloatingPointRange { FromValue = fr.LowerBound, ToValue = fr.UpperBound, Step = d.FloatingPointStep ?? 0.0 },
                };
            }
            if (d.IntegerRange is ClosedRange<long> ir)
            {
                w.IntegerRange = new[]
                {
                    new IntegerRange
                    {
                        FromValue = ir.LowerBound, ToValue = ir.UpperBound,
                        Step = d.IntegerStep.HasValue ? unchecked((ulong)d.IntegerStep.Value) : 0,
                    },
                };
            }
            return w;
        }

        public static Ros2Parameter FromWire(Parameter wire) => new Ros2Parameter(wire.Name, FromWire(wire.Value));

        public static Parameter ToWire(this Ros2Parameter p) => new Parameter { Name = p.Name, Value = p.Value.ToWire() };
    }
}
