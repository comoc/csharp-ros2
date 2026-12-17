// Port of swift-ros2-rosidl SwiftROS2Gen/Emitter/OracleSampleEmitter.swift (Apache-2.0).
//
// Deterministic sample values for the CDR oracle: every field gets a fixed non-default value so a
// wrong offset, length prefix or alignment shows up. Bounded strings and sequences stay inside
// their bounds. The values are the Swift generator's, so the C# encodings can be compared with
// the bytes of the Swift oracle corpus.

using System;
using System.Linq;

namespace CSharpROS2.Gen
{
    internal sealed class OracleSampleEmitter
    {
        private const string SampleString = "swift-ros2";
        private readonly CSharpEmitter _emitter;

        public OracleSampleEmitter(CSharpEmitter emitter) => _emitter = emitter;

        /// <summary><c>Sample_StdMsgs_Msg_Header</c> for <c>global::StdMsgs.Msg.Header</c>.</summary>
        public static string MethodName(string classRef) =>
            "Sample_" + classRef.Replace("global::", "").Replace('.', '_');

        /// <summary>A C# expression for a sample value of <paramref name="type"/>.</summary>
        public string SampleExpression(FieldType type)
        {
            switch (type)
            {
                case FieldType.Primitive p:
                    return p.Type switch
                    {
                        PrimitiveType.Bool => "true",
                        PrimitiveType.Byte or PrimitiveType.UInt8 => "7",
                        PrimitiveType.Char or PrimitiveType.Int8 => "-5",
                        PrimitiveType.Int16 => "-300",
                        PrimitiveType.UInt16 => "300",
                        PrimitiveType.Int32 => "-70000",
                        PrimitiveType.UInt32 => "70000",
                        PrimitiveType.Int64 => "-5000000000",
                        PrimitiveType.UInt64 => "5000000000",
                        PrimitiveType.Float32 => "1.5f",
                        PrimitiveType.Float64 => "-2.25",
                        _ => $"\"{SampleString}\"",
                    };
                case FieldType.BoundedString b:
                    return $"\"{SampleString.Substring(0, Math.Min(b.UpperBound, SampleString.Length))}\"";
                case FieldType.Nested n:
                    return MethodName(_emitter.ClassRef(n.Package, n.TypeName)) + "()";
                case FieldType.Array a:
                    return $"global::System.Linq.Enumerable.ToArray(global::System.Linq.Enumerable.Repeat<{_emitter.CsType(a.Element)}>({SampleExpression(a.Element)}, {a.Length}))";
                case FieldType.Sequence s:
                {
                    int count = Math.Min(2, s.UpperBound ?? 2);
                    string item = SampleExpression(s.Element);
                    return $"new {_emitter.CsType(s.Element)}[] {{ {string.Join(", ", Enumerable.Repeat(item, count))} }}";
                }
                default:
                    throw new InvalidOperationException();
            }
        }

        /// <summary>A static factory method that returns the sample value of <paramref name="ir"/>.</summary>
        public string EmitFactory(MessageIR ir)
        {
            string cls = _emitter.ClassRef(ir.Package, ir.TypeName);
            var props = CSharpEmitter.PropertyNames(ir);
            var o = new CodeWriter();
            o.Line($"internal static {cls} {MethodName(cls)}()");
            o.Line("{");
            o.Line($"    var value = new {cls}();");
            foreach (var field in ir.Fields)
                o.Line($"    value.{props[field.Ros2Name]} = {SampleExpression(field.Type)};");
            o.Line("    return value;");
            o.Line("}");
            return o.ToString();
        }
    }
}
