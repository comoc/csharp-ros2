// Port of swift-ros2 Sources/SwiftROS2/Parameters/ROS2ParameterType.swift, ROS2ParameterValue.swift,
// ROS2Parameter.swift and the value half of ROS2ParameterConvertible.swift.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace CSharpROS2
{
    /// <summary>
    /// Discriminator for the ten ROS 2 parameter value categories. Raw values match the
    /// <c>rcl_interfaces/msg/ParameterType</c> constants (<c>PARAMETER_NOT_SET = 0</c> … <c>PARAMETER_STRING_ARRAY = 9</c>).
    /// </summary>
    public enum Ros2ParameterType : byte
    {
        NotSet = 0,
        Bool = 1,
        Integer = 2,
        Double = 3,
        String = 4,
        ByteArray = 5,
        BoolArray = 6,
        IntegerArray = 7,
        DoubleArray = 8,
        StringArray = 9,
    }

    /// <summary>
    /// Type-erased, immutable value of a ROS 2 parameter: the nine typed slots of
    /// <c>rcl_interfaces/msg/ParameterValue</c> plus <see cref="NotSet"/>. Equality is structural.
    /// Native values convert implicitly (<c>Ros2ParameterValue v = 30L;</c>).
    /// </summary>
    public sealed class Ros2ParameterValue : IEquatable<Ros2ParameterValue>
    {
        /// <summary>The value's category.</summary>
        public Ros2ParameterType Type { get; }

        private readonly object? _value;

        private Ros2ParameterValue(Ros2ParameterType type, object? value)
        {
            Type = type;
            _value = value;
        }

        /// <summary>An absent or default-constructed value.</summary>
        public static readonly Ros2ParameterValue NotSet = new Ros2ParameterValue(Ros2ParameterType.NotSet, null);

        public static Ros2ParameterValue Bool(bool v) => new Ros2ParameterValue(Ros2ParameterType.Bool, v);
        public static Ros2ParameterValue Integer(long v) => new Ros2ParameterValue(Ros2ParameterType.Integer, v);
        public static Ros2ParameterValue Double(double v) => new Ros2ParameterValue(Ros2ParameterType.Double, v);
        public static Ros2ParameterValue String(string v) =>
            new Ros2ParameterValue(Ros2ParameterType.String, v ?? throw new ArgumentNullException(nameof(v)));
        public static Ros2ParameterValue ByteArray(byte[] v) => Array(Ros2ParameterType.ByteArray, v);
        public static Ros2ParameterValue BoolArray(bool[] v) => Array(Ros2ParameterType.BoolArray, v);
        public static Ros2ParameterValue IntegerArray(long[] v) => Array(Ros2ParameterType.IntegerArray, v);
        public static Ros2ParameterValue DoubleArray(double[] v) => Array(Ros2ParameterType.DoubleArray, v);
        public static Ros2ParameterValue StringArray(string[] v) => Array(Ros2ParameterType.StringArray, v);

        private static Ros2ParameterValue Array<T>(Ros2ParameterType type, T[] v) =>
            new Ros2ParameterValue(type, (T[])(v ?? throw new ArgumentNullException(nameof(v))).Clone());

        // MARK: - Typed accessors (throw InvalidOperationException on a different type)

        public bool BoolValue => Get<bool>(Ros2ParameterType.Bool);
        public long IntegerValue => Get<long>(Ros2ParameterType.Integer);
        public double DoubleValue => Get<double>(Ros2ParameterType.Double);
        public string StringValue => Get<string>(Ros2ParameterType.String);
        public byte[] ByteArrayValue => (byte[])Get<byte[]>(Ros2ParameterType.ByteArray).Clone();
        public bool[] BoolArrayValue => (bool[])Get<bool[]>(Ros2ParameterType.BoolArray).Clone();
        public long[] IntegerArrayValue => (long[])Get<long[]>(Ros2ParameterType.IntegerArray).Clone();
        public double[] DoubleArrayValue => (double[])Get<double[]>(Ros2ParameterType.DoubleArray).Clone();
        public string[] StringArrayValue => (string[])Get<string[]>(Ros2ParameterType.StringArray).Clone();

        /// <summary>The boxed payload (<c>bool</c>, <c>long</c>, <c>double</c>, <c>string</c> or an array), null for not-set.</summary>
        public object? RawValue => _value is System.Array a ? a.Clone() : _value;

        private T Get<T>(Ros2ParameterType expected)
        {
            if (Type != expected) throw new InvalidOperationException($"parameter value is {Type}, not {expected}");
            return (T)_value!;
        }

        // MARK: - Implicit conversions

        public static implicit operator Ros2ParameterValue(bool v) => Bool(v);
        public static implicit operator Ros2ParameterValue(int v) => Integer(v);
        public static implicit operator Ros2ParameterValue(long v) => Integer(v);
        public static implicit operator Ros2ParameterValue(double v) => Double(v);
        public static implicit operator Ros2ParameterValue(string v) => String(v);
        public static implicit operator Ros2ParameterValue(byte[] v) => ByteArray(v);
        public static implicit operator Ros2ParameterValue(bool[] v) => BoolArray(v);
        public static implicit operator Ros2ParameterValue(long[] v) => IntegerArray(v);
        public static implicit operator Ros2ParameterValue(double[] v) => DoubleArray(v);
        public static implicit operator Ros2ParameterValue(string[] v) => StringArray(v);

        // MARK: - Equality

        public bool Equals(Ros2ParameterValue? other)
        {
            if (other is null || Type != other.Type) return false;
            switch (_value)
            {
                case null: return other._value == null;
                case byte[] a: return a.SequenceEqual((byte[])other._value!);
                case bool[] a: return a.SequenceEqual((bool[])other._value!);
                case long[] a: return a.SequenceEqual((long[])other._value!);
                case double[] a: return a.SequenceEqual((double[])other._value!);
                case string[] a: return a.SequenceEqual((string[])other._value!);
                default: return _value.Equals(other._value);
            }
        }

        public override bool Equals(object? obj) => Equals(obj as Ros2ParameterValue);

        public override int GetHashCode()
        {
            if (_value is System.Array a) return (int)Type * 397 ^ a.Length;
            return (int)Type * 397 ^ (_value?.GetHashCode() ?? 0);
        }

        public static bool operator ==(Ros2ParameterValue? a, Ros2ParameterValue? b) => a is null ? b is null : a.Equals(b);
        public static bool operator !=(Ros2ParameterValue? a, Ros2ParameterValue? b) => !(a == b);

        public override string ToString()
        {
            switch (_value)
            {
                case null: return "notSet";
                case System.Collections.IEnumerable e when !(_value is string):
                    return $"{Type}([{string.Join(", ", e.Cast<object>().Select(Format))}])";
                default: return $"{Type}({Format(_value)})";
            }
        }

        private static string Format(object o) => o is IFormattable f ? f.ToString(null, CultureInfo.InvariantCulture) : o.ToString() ?? "";
    }

    /// <summary>
    /// A name + value pair representing one ROS 2 parameter assignment. Distinct from the wire-level
    /// <c>rcl_interfaces/msg/Parameter</c>. Immutable.
    /// </summary>
    public sealed class Ros2Parameter : IEquatable<Ros2Parameter>
    {
        public string Name { get; }
        public Ros2ParameterValue Value { get; }

        public Ros2Parameter(string name, Ros2ParameterValue value)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
            Value = value ?? throw new ArgumentNullException(nameof(value));
        }

        public bool Equals(Ros2Parameter? other) => other != null && Name == other.Name && Value.Equals(other.Value);
        public override bool Equals(object? obj) => Equals(obj as Ros2Parameter);
        public override int GetHashCode() => Name.GetHashCode() ^ Value.GetHashCode();
        public override string ToString() => $"{Name}={Value}";
    }

    /// <summary>
    /// Converts native values to and from <see cref="Ros2ParameterValue"/> (Swift <c>ROS2ParameterConvertible</c>).
    /// Supported: <c>bool</c>, <c>int</c>, <c>long</c>, <c>double</c>, <c>string</c>, <c>byte[]</c>,
    /// <c>bool[]</c>, <c>long[]</c>, <c>double[]</c>, <c>string[]</c>, and <see cref="Ros2ParameterValue"/> itself.
    /// </summary>
    public static class Ros2ParameterConvertible
    {
        /// <summary>The parameter type <typeparamref name="T"/> maps to.</summary>
        public static Ros2ParameterType ParameterType<T>()
        {
            var t = typeof(T);
            if (t == typeof(bool)) return Ros2ParameterType.Bool;
            if (t == typeof(int) || t == typeof(long)) return Ros2ParameterType.Integer;
            if (t == typeof(double)) return Ros2ParameterType.Double;
            if (t == typeof(string)) return Ros2ParameterType.String;
            if (t == typeof(byte[])) return Ros2ParameterType.ByteArray;
            if (t == typeof(bool[])) return Ros2ParameterType.BoolArray;
            if (t == typeof(long[])) return Ros2ParameterType.IntegerArray;
            if (t == typeof(double[])) return Ros2ParameterType.DoubleArray;
            if (t == typeof(string[])) return Ros2ParameterType.StringArray;
            if (t == typeof(Ros2ParameterValue)) return Ros2ParameterType.NotSet;
            throw new NotSupportedException($"{t} is not a ROS 2 parameter type");
        }

        /// <summary>The parameter value of <paramref name="value"/>.</summary>
        public static Ros2ParameterValue ToParameterValue<T>(T value)
        {
            switch (value)
            {
                case Ros2ParameterValue v: return v;
                case bool v: return Ros2ParameterValue.Bool(v);
                case int v: return Ros2ParameterValue.Integer(v);
                case long v: return Ros2ParameterValue.Integer(v);
                case double v: return Ros2ParameterValue.Double(v);
                case string v: return Ros2ParameterValue.String(v);
                case byte[] v: return Ros2ParameterValue.ByteArray(v);
                case bool[] v: return Ros2ParameterValue.BoolArray(v);
                case long[] v: return Ros2ParameterValue.IntegerArray(v);
                case double[] v: return Ros2ParameterValue.DoubleArray(v);
                case string[] v: return Ros2ParameterValue.StringArray(v);
                default: throw new NotSupportedException($"{typeof(T)} is not a ROS 2 parameter type");
            }
        }

        /// <summary>
        /// The native value of <paramref name="value"/>. Throws <see cref="Ros2ParameterException"/>
        /// (<see cref="Ros2ParameterErrorKind.InvalidType"/>) when the types differ, and
        /// <see cref="Ros2ParameterErrorKind.InvalidValue"/> when a <c>long</c> does not fit an <c>int</c>.
        /// </summary>
        public static T FromParameterValue<T>(Ros2ParameterValue value)
        {
            if (typeof(T) == typeof(Ros2ParameterValue)) return (T)(object)value;
            var expected = ParameterType<T>();
            if (value.Type != expected) throw Ros2ParameterException.InvalidType("", expected, value.Type);
            if (typeof(T) == typeof(int))
            {
                long v = value.IntegerValue;
                if (v < int.MinValue || v > int.MaxValue)
                    throw Ros2ParameterException.InvalidValue("", $"integer {v} does not fit in Int on this platform");
                return (T)(object)(int)v;
            }
            return (T)value.RawValue!;
        }
    }
}
