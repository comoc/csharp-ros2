// Port of swift-ros2-rosidl SwiftROS2Messages/MessageDescription.swift (Apache-2.0).
// What a generated message type says about its fields: ROS names and types, their values in a
// message, and the message definition as rosbag2 and MCAP record it.

using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace CSharpROS2.Messages
{
    /// <summary>
    /// A message whose fields the generator describes. Every generated message, service request
    /// and response, and action part implements it.
    /// </summary>
    public interface IRos2DescribedMessage
    {
        /// <summary>The description of the type (shared by every instance).</summary>
        Ros2MessageDescription Description { get; }

        /// <summary>The value of the field at <paramref name="index"/> in the description's fields, or null.</summary>
        Ros2FieldValue? GetFieldValue(int index);
    }

    public static class Ros2DescribedMessageExtensions
    {
        /// <summary>The value of the field whose ROS name is <paramref name="name"/>, or null.</summary>
        public static Ros2FieldValue? GetFieldValue(this IRos2DescribedMessage message, string name)
        {
            int index = message.Description.FieldIndex(name);
            return index < 0 ? null : message.GetFieldValue(index);
        }
    }

    /// <summary>The fields and constants of a message type.</summary>
    public sealed class Ros2MessageDescription
    {
        private readonly Func<IReadOnlyList<Ros2Field>> _fieldsFactory;
        private IReadOnlyList<Ros2Field>? _fields;

        /// <summary>The ROS type name, e.g. <c>sensor_msgs/msg/LaserScan</c>.</summary>
        public string RosTypeName { get; }

        /// <summary>The constants, in definition order.</summary>
        public IReadOnlyList<Ros2Constant> Constants { get; }

        /// <summary>
        /// Fields are built lazily so that descriptions of types that refer to each other can be
        /// created in static initializers.
        /// </summary>
        public Ros2MessageDescription(
            string rosTypeName, Func<IReadOnlyList<Ros2Field>> fields, IReadOnlyList<Ros2Constant>? constants = null)
        {
            RosTypeName = rosTypeName;
            _fieldsFactory = fields;
            Constants = constants ?? Array.Empty<Ros2Constant>();
        }

        /// <summary>The fields in definition order, of every distribution the type was generated for.</summary>
        public IReadOnlyList<Ros2Field> Fields => _fields ??= _fieldsFactory();

        /// <summary>The position of the field named <paramref name="name"/>, or -1.</summary>
        public int FieldIndex(string name)
        {
            var fields = Fields;
            for (int i = 0; i < fields.Count; i++)
                if (fields[i].Name == name) return i;
            return -1;
        }

        /// <summary>
        /// The message definition in the <c>ros2msg</c> form rosbag2 and MCAP record: the
        /// constants and fields <paramref name="distro"/> has, then each message type they reach,
        /// once, after a line of 80 <c>=</c> and a <c>MSG: &lt;package&gt;/&lt;Type&gt;</c> line.
        /// </summary>
        public string MessageDefinition(Ros2Distro distro)
        {
            var text = new StringBuilder(Body(this, distro));
            var seen = new HashSet<string> { RosTypeName };
            // Stack pops last-pushed first; push in reverse so the first dependency comes out first.
            var pending = new Stack<Ros2MessageDescription>(Enumerable.Reverse(Dependencies(this, distro)));
            while (pending.Count > 0)
            {
                var next = pending.Pop();
                if (!seen.Add(next.RosTypeName)) continue;
                text.Append(new string('=', 80)).Append('\n');
                text.Append("MSG: ").Append(ShortName(next.RosTypeName)).Append('\n');
                text.Append(Body(next, distro));
                foreach (var dep in Enumerable.Reverse(Dependencies(next, distro))) pending.Push(dep);
            }
            return text.ToString();
        }

        internal static string ShortName(string rosTypeName)
        {
            var parts = rosTypeName.Split('/');
            return parts.Length == 3 ? $"{parts[0]}/{parts[2]}" : rosTypeName;
        }

        private static string Body(Ros2MessageDescription type, Ros2Distro distro)
        {
            var text = new StringBuilder();
            foreach (var c in type.Constants)
                text.Append(c.Type.DefinitionText).Append(' ').Append(c.Name).Append('=').Append(c.Value).Append('\n');
            foreach (var f in type.Fields)
            {
                if (!f.IsPresent(distro)) continue;
                text.Append(f.Type.DefinitionText).Append(' ').Append(f.Name);
                if (f.DefaultValue != null) text.Append(' ').Append(f.DefaultValue);
                text.Append('\n');
            }
            return text.ToString();
        }

        private static List<Ros2MessageDescription> Dependencies(Ros2MessageDescription type, Ros2Distro distro)
        {
            var result = new List<Ros2MessageDescription>();
            foreach (var f in type.Fields)
            {
                if (!f.IsPresent(distro)) continue;
                var t = f.Type;
                while (t.Kind == Ros2FieldKind.Array || t.Kind == Ros2FieldKind.Sequence) t = t.Element!;
                if (t.Kind == Ros2FieldKind.Message) result.Add(t.Message!);
            }
            return result;
        }
    }

    /// <summary>One field of a generated message type.</summary>
    public sealed class Ros2Field
    {
        /// <summary>The ROS name, as the definition spells it (<c>angle_min</c>).</summary>
        public string Name { get; }
        public Ros2FieldType Type { get; }

        /// <summary>The default value as the definition writes it, or null.</summary>
        public string? DefaultValue { get; }

        /// <summary>The first distribution that has the field, or null when the oldest one does.</summary>
        public Ros2Distro? Since { get; }

        /// <summary>The first distribution after <see cref="Since"/> without the field, or null.</summary>
        public Ros2Distro? Until { get; }

        public Ros2Field(string name, Ros2FieldType type, string? defaultValue = null,
            Ros2Distro? since = null, Ros2Distro? until = null)
        {
            Name = name;
            Type = type;
            DefaultValue = defaultValue;
            Since = since;
            Until = until;
        }

        /// <summary>Whether <paramref name="distro"/>'s definition of the type has this field.</summary>
        public bool IsPresent(Ros2Distro distro)
        {
            if (Since is Ros2Distro s && distro < s) return false;
            if (Until is Ros2Distro u && distro >= u) return false;
            return true;
        }
    }

    /// <summary>One constant of a generated message type.</summary>
    public sealed class Ros2Constant
    {
        public string Name { get; }
        public Ros2FieldType Type { get; }

        /// <summary>The value as the definition writes it.</summary>
        public string Value { get; }

        public Ros2Constant(string name, Ros2FieldType type, string value)
        {
            Name = name;
            Type = type;
            Value = value;
        }
    }

    public enum Ros2FieldKind
    {
        Bool, Byte, Char, Int8, UInt8, Int16, UInt16, Int32, UInt32, Int64, UInt64, Float32, Float64,
        String, WString, Message, Array, Sequence,
    }

    /// <summary>The ROS type of a field.</summary>
    public sealed class Ros2FieldType : IEquatable<Ros2FieldType>
    {
        public Ros2FieldKind Kind { get; }

        /// <summary>Bound of a bounded string or sequence, or null.</summary>
        public int? MaxLength { get; }

        /// <summary>Length of a fixed-size array.</summary>
        public int Length { get; }

        /// <summary>Element type of an array or sequence.</summary>
        public Ros2FieldType? Element { get; }

        /// <summary>Description of a nested message type.</summary>
        public Ros2MessageDescription? Message { get; }

        private Ros2FieldType(Ros2FieldKind kind, int? maxLength = null, int length = 0,
            Ros2FieldType? element = null, Ros2MessageDescription? message = null)
        {
            Kind = kind;
            MaxLength = maxLength;
            Length = length;
            Element = element;
            Message = message;
        }

        public static readonly Ros2FieldType Bool = new Ros2FieldType(Ros2FieldKind.Bool);
        public static readonly Ros2FieldType Byte = new Ros2FieldType(Ros2FieldKind.Byte);
        public static readonly Ros2FieldType Char = new Ros2FieldType(Ros2FieldKind.Char);
        public static readonly Ros2FieldType Int8 = new Ros2FieldType(Ros2FieldKind.Int8);
        public static readonly Ros2FieldType UInt8 = new Ros2FieldType(Ros2FieldKind.UInt8);
        public static readonly Ros2FieldType Int16 = new Ros2FieldType(Ros2FieldKind.Int16);
        public static readonly Ros2FieldType UInt16 = new Ros2FieldType(Ros2FieldKind.UInt16);
        public static readonly Ros2FieldType Int32 = new Ros2FieldType(Ros2FieldKind.Int32);
        public static readonly Ros2FieldType UInt32 = new Ros2FieldType(Ros2FieldKind.UInt32);
        public static readonly Ros2FieldType Int64 = new Ros2FieldType(Ros2FieldKind.Int64);
        public static readonly Ros2FieldType UInt64 = new Ros2FieldType(Ros2FieldKind.UInt64);
        public static readonly Ros2FieldType Float32 = new Ros2FieldType(Ros2FieldKind.Float32);
        public static readonly Ros2FieldType Float64 = new Ros2FieldType(Ros2FieldKind.Float64);

        public static Ros2FieldType String(int? maxLength = null) => new Ros2FieldType(Ros2FieldKind.String, maxLength);
        public static Ros2FieldType WString(int? maxLength = null) => new Ros2FieldType(Ros2FieldKind.WString, maxLength);
        public static Ros2FieldType OfMessage(Ros2MessageDescription description) =>
            new Ros2FieldType(Ros2FieldKind.Message, message: description);
        public static Ros2FieldType Array(Ros2FieldType element, int length) =>
            new Ros2FieldType(Ros2FieldKind.Array, length: length, element: element);
        public static Ros2FieldType Sequence(Ros2FieldType element, int? maxLength = null) =>
            new Ros2FieldType(Ros2FieldKind.Sequence, maxLength, element: element);

        /// <summary>Whether a value of this type is a single number (or a bool as 0 or 1).</summary>
        public bool IsNumber => Kind <= Ros2FieldKind.Float64;

        /// <summary>The type as a message definition writes it: <c>float64[9]</c>, <c>string&lt;=8</c>, <c>std_msgs/Header</c>.</summary>
        public string DefinitionText
        {
            get
            {
                switch (Kind)
                {
                    case Ros2FieldKind.String: return MaxLength is int m ? $"string<={m}" : "string";
                    case Ros2FieldKind.WString: return MaxLength is int w ? $"wstring<={w}" : "wstring";
                    case Ros2FieldKind.Message: return Ros2MessageDescription.ShortName(Message!.RosTypeName);
                    case Ros2FieldKind.Array: return $"{Element!.DefinitionText}[{Length}]";
                    case Ros2FieldKind.Sequence:
                        return $"{Element!.DefinitionText}[{(MaxLength is int s ? "<=" + s : "")}]";
                    default: return Kind.ToString().ToLowerInvariant();
                }
            }
        }

        public bool Equals(Ros2FieldType? other) => other != null && DefinitionText == other.DefinitionText;
        public override bool Equals(object? obj) => Equals(obj as Ros2FieldType);
        public override int GetHashCode() => DefinitionText.GetHashCode();
        public override string ToString() => DefinitionText;
    }

    public enum Ros2FieldValueKind { Bool, Int, UInt, Float, String, Message, Array }

    /// <summary>The value of a field in a message.</summary>
    public sealed class Ros2FieldValue
    {
        public Ros2FieldValueKind Kind { get; }
        private readonly bool _bool;
        private readonly long _int;
        private readonly ulong _uint;
        private readonly double _float;
        private readonly object? _ref;

        private Ros2FieldValue(Ros2FieldValueKind kind, bool b = false, long i = 0, ulong u = 0, double f = 0,
            object? r = null)
        {
            Kind = kind;
            _bool = b;
            _int = i;
            _uint = u;
            _float = f;
            _ref = r;
        }

        public static Ros2FieldValue FromBool(bool value) => new Ros2FieldValue(Ros2FieldValueKind.Bool, b: value);
        /// <summary>An int8, char, int16, int32 or int64.</summary>
        public static Ros2FieldValue FromInt(long value) => new Ros2FieldValue(Ros2FieldValueKind.Int, i: value);
        /// <summary>A byte, uint8, uint16, uint32 or uint64.</summary>
        public static Ros2FieldValue FromUInt(ulong value) => new Ros2FieldValue(Ros2FieldValueKind.UInt, u: value);
        public static Ros2FieldValue FromFloat(double value) => new Ros2FieldValue(Ros2FieldValueKind.Float, f: value);
        public static Ros2FieldValue FromString(string value) => new Ros2FieldValue(Ros2FieldValueKind.String, r: value);
        public static Ros2FieldValue FromMessage(IRos2DescribedMessage value) =>
            new Ros2FieldValue(Ros2FieldValueKind.Message, r: value);
        public static Ros2FieldValue FromArray(Ros2ArrayValue value) => new Ros2FieldValue(Ros2FieldValueKind.Array, r: value);

        public bool BoolValue => Kind == Ros2FieldValueKind.Bool ? _bool : throw Wrong();
        public long IntValue => Kind == Ros2FieldValueKind.Int ? _int : throw Wrong();
        public ulong UIntValue => Kind == Ros2FieldValueKind.UInt ? _uint : throw Wrong();
        public double FloatValue => Kind == Ros2FieldValueKind.Float ? _float : throw Wrong();
        public string StringValue => Kind == Ros2FieldValueKind.String ? (string)_ref! : throw Wrong();
        public IRos2DescribedMessage MessageValue =>
            Kind == Ros2FieldValueKind.Message ? (IRos2DescribedMessage)_ref! : throw Wrong();
        public Ros2ArrayValue ArrayValue => Kind == Ros2FieldValueKind.Array ? (Ros2ArrayValue)_ref! : throw Wrong();

        /// <summary>The value as a number when it is a single number (a bool as 0 or 1), or null.</summary>
        public double? Number
        {
            get
            {
                switch (Kind)
                {
                    case Ros2FieldValueKind.Bool: return _bool ? 1 : 0;
                    case Ros2FieldValueKind.Int: return _int;
                    case Ros2FieldValueKind.UInt: return _uint;
                    case Ros2FieldValueKind.Float: return _float;
                    default: return null;
                }
            }
        }

        private InvalidOperationException Wrong() => new InvalidOperationException($"The field value is a {Kind}");
    }

    /// <summary>The elements of an array or sequence field, read lazily.</summary>
    public sealed class Ros2ArrayValue : IReadOnlyList<Ros2FieldValue>
    {
        private readonly Func<int, Ros2FieldValue> _element;

        public int Count { get; }

        private Ros2ArrayValue(int count, Func<int, Ros2FieldValue> element)
        {
            Count = count;
            _element = element;
        }

        public static Ros2ArrayValue Of(IReadOnlyList<bool> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromBool(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<sbyte> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<short> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<int> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<long> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<byte> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromUInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<ushort> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromUInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<uint> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromUInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<ulong> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromUInt(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<float> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromFloat(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<double> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromFloat(v[i]));
        public static Ros2ArrayValue Of(IReadOnlyList<string> v) => new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromString(v[i]));
        public static Ros2ArrayValue OfMessages<M>(IReadOnlyList<M> v) where M : IRos2DescribedMessage =>
            new Ros2ArrayValue(v.Count, i => Ros2FieldValue.FromMessage(v[i]));

        /// <summary>A <c>char[]</c> / <c>int8[]</c> sequence is signed; <c>byte[]</c> and <c>uint8[]</c> are not.</summary>
        public Ros2FieldValue this[int index]
        {
            get
            {
                if (index < 0 || index >= Count)
                    throw new ArgumentOutOfRangeException(nameof(index), $"index {index} out of range 0..<{Count}");
                return _element(index);
            }
        }

        public IEnumerator<Ros2FieldValue> GetEnumerator()
        {
            for (int i = 0; i < Count; i++) yield return _element(i);
        }

        IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
    }
}
