// Port of swift-ros2-rosidl SwiftROS2Gen/Parser/{IDLFile,IDLAction,PrimitiveType,ParseError}.swift (Apache-2.0).

using System;
using System.Collections.Generic;
using System.Linq;

namespace CSharpROS2.Gen
{
    /// <summary>The ROS 2 primitive field types.</summary>
    public enum PrimitiveType
    {
        Bool, Byte, Char, Int8, UInt8, Int16, UInt16, Int32, UInt32, Int64, UInt64, Float32, Float64, String, WString,
    }

    public static class PrimitiveTypes
    {
        /// <summary>The ROS spelling, <c>uint8</c>.</summary>
        public static string RawValue(this PrimitiveType p) => p.ToString().ToLowerInvariant();

        public static bool TryParse(string raw, out PrimitiveType type)
        {
            foreach (PrimitiveType p in Enum.GetValues(typeof(PrimitiveType)))
            {
                if (p.RawValue() == raw)
                {
                    type = p;
                    return true;
                }
            }
            type = default;
            return false;
        }

        /// <summary>The C# type of an unmodified primitive field.</summary>
        public static string CSharpTypeName(this PrimitiveType p) => p switch
        {
            PrimitiveType.Bool => "bool",
            PrimitiveType.Byte or PrimitiveType.UInt8 => "byte",
            PrimitiveType.Char or PrimitiveType.Int8 => "sbyte",
            PrimitiveType.Int16 => "short",
            PrimitiveType.UInt16 => "ushort",
            PrimitiveType.Int32 => "int",
            PrimitiveType.UInt32 => "uint",
            PrimitiveType.Int64 => "long",
            PrimitiveType.UInt64 => "ulong",
            PrimitiveType.Float32 => "float",
            PrimitiveType.Float64 => "double",
            _ => "string",
        };
    }

    /// <summary>A syntax or type error encountered while parsing a <c>.msg</c> file.</summary>
    public sealed class ParseError : Exception
    {
        public string File { get; }
        public int Line { get; }
        public string Detail { get; }

        public ParseError(string file, int line, string message) : base($"{file}:{line}: {message}")
        {
            File = file;
            Line = line;
            Detail = message;
        }
    }

    /// <summary>The type of a field as parsed from the <c>.msg</c> source.</summary>
    public abstract record IdlFieldType
    {
        public sealed record Primitive(PrimitiveType Type) : IdlFieldType;

        /// <summary>A reference to another message type; a null package means the declaring package.</summary>
        public sealed record Nested(string? Package, string TypeName) : IdlFieldType;

        public sealed record Array(IdlFieldType Element, int Length) : IdlFieldType;

        public sealed record Sequence(IdlFieldType Element, int? UpperBound) : IdlFieldType;

        public sealed record BoundedString(bool IsWide, int UpperBound) : IdlFieldType;
    }

    /// <summary>A single field declaration parsed from a <c>.msg</c> file.</summary>
    public sealed record IdlField(string Name, IdlFieldType Type, string? DefaultExpression, int SourceLine)
    {
        /// <summary>Whether <paramref name="other"/> is the same declaration, ignoring its line.</summary>
        public bool SameDeclaration(IdlField other) =>
            Name == other.Name && Type == other.Type && DefaultExpression == other.DefaultExpression;
    }

    /// <summary>A constant declaration parsed from a <c>.msg</c> file.</summary>
    public sealed record IdlConstant(string Name, PrimitiveType Type, string Value, int SourceLine)
    {
        public bool SameDeclaration(IdlConstant other) => Name == other.Name && Type == other.Type && Value == other.Value;
    }

    /// <summary>The parsed representation of a single <c>.msg</c> file.</summary>
    public sealed class IdlFile
    {
        public string Package { get; }
        public string TypeName { get; }
        public IReadOnlyList<IdlField> Fields { get; }
        public IReadOnlyList<IdlConstant> Constants { get; }

        public IdlFile(string package, string typeName, IReadOnlyList<IdlField> fields, IReadOnlyList<IdlConstant>? constants = null)
        {
            Package = package;
            TypeName = typeName;
            Fields = fields;
            Constants = constants ?? System.Array.Empty<IdlConstant>();
        }

        /// <summary>Whether <paramref name="other"/> declares the same fields and constants in the same order.</summary>
        public bool SameDeclarations(IdlFile other) =>
            Package == other.Package && TypeName == other.TypeName && Fields.Count == other.Fields.Count
            && Constants.Count == other.Constants.Count
            && Fields.Zip(other.Fields).All(p => p.First.SameDeclaration(p.Second))
            && Constants.Zip(other.Constants).All(p => p.First.SameDeclaration(p.Second));
    }

    /// <summary>The parsed representation of a single <c>.srv</c> file.</summary>
    public sealed record IdlService(string Package, string TypeName, IdlFile Request, IdlFile Response);

    /// <summary>The parsed representation of a single <c>.action</c> file.</summary>
    public sealed record IdlAction(string Package, string TypeName, IdlFile Goal, IdlFile Result, IdlFile Feedback);
}
