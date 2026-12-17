// Port of swift-ros2-rosidl SwiftROS2Gen/Hash/RIHS01.swift (Apache-2.0).
//
// The algorithm mirrors rosidl_generator_type_description.calculate_type_hash: build the
// TypeDescription in the canonical key order without default values, serialize it as
// json.dumps(separators=(", ", ": ")) does, SHA-256 the UTF-8 bytes and prepend "RIHS01_".

using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Text;

namespace CSharpROS2.Gen
{
    public static class Rihs01
    {
        /// <summary>Hashes a (possibly nested) IR against <paramref name="registry"/> as given.</summary>
        public static string Hash(MessageIR ir, IReadOnlyDictionary<string, MessageIR> registry)
        {
            var bytes = CanonicalBytes(ir, registry);
            var digest = SHA256.HashData(bytes);
            var hex = new StringBuilder("RIHS01_", 7 + 64);
            foreach (var b in digest) hex.Append(b.ToString("x2"));
            return hex.ToString();
        }

        /// <summary>
        /// The RIHS01 hash of one distro's view of a multi-distro IR: the root and every registry
        /// type keep only the fields that distro (or its schema distro) has.
        /// </summary>
        public static string Hash(MessageIR ir, string distro, IReadOnlyDictionary<string, MessageIR>? registry = null)
        {
            var scoped = Projected(ir, distro);
            var scopedRegistry = (registry ?? new Dictionary<string, MessageIR>())
                .ToDictionary(p => p.Key, p => Projected(p.Value, distro));
            return Hash(scoped, scopedRegistry);
        }

        private static MessageIR Projected(MessageIR ir, string distro)
        {
            string shape = ir.PerDistroFieldPresence.Count == 0
                ? distro
                : IRBuilder.SchemaDistro(distro, ir.PerDistroFieldPresence.Keys.ToList());
            return ir.With(fields: ir.Fields.Where(f => f.Availability.Includes(shape)).ToList());
        }

        internal static byte[] CanonicalBytes(MessageIR ir, IReadOnlyDictionary<string, MessageIR> registry)
        {
            var rootFields = CanonicalFields(ir, registry);
            var referenced = ReferencedTypeDescriptions(ir, registry);
            return Encoding.UTF8.GetBytes(BuildJson(ir.RosTypeName, rootFields, referenced));
        }

        private readonly record struct FieldEntry(string Name, int TypeId, int Capacity, int StringCapacity, string NestedTypeName);

        private static List<FieldEntry> CanonicalFields(MessageIR ir, IReadOnlyDictionary<string, MessageIR> registry)
        {
            if (ir.Fields.Count == 0)
                return new List<FieldEntry> { new FieldEntry("structure_needs_at_least_one_member", FieldTypeId.UInt8, 0, 0, "") };
            return ir.Fields.Select(f =>
            {
                var r = Resolve(f.Type, registry);
                return new FieldEntry(f.Ros2Name, r.TypeId, r.Capacity, r.StringCapacity, r.NestedTypeName);
            }).ToList();
        }

        private static FieldEntry Resolve(FieldType ft, IReadOnlyDictionary<string, MessageIR> registry)
        {
            switch (ft)
            {
                case FieldType.Primitive p:
                    return new FieldEntry("", FieldTypeId.ForPrimitive(p.Type), 0, 0, "");
                case FieldType.Nested n:
                    return new FieldEntry("", FieldTypeId.NestedType, 0, 0, CanonicalNestedTypeName(n.Package, n.TypeName, registry));
                case FieldType.Array a:
                {
                    var inner = Resolve(a.Element, registry);
                    return inner with { TypeId = inner.TypeId + FieldTypeId.ArrayOffset, Capacity = a.Length };
                }
                case FieldType.Sequence s:
                {
                    var inner = Resolve(s.Element, registry);
                    return s.UpperBound is int upper
                        ? inner with { TypeId = inner.TypeId + FieldTypeId.BoundedSequenceOffset, Capacity = upper }
                        : inner with { TypeId = inner.TypeId + FieldTypeId.UnboundedSequenceOffset, Capacity = 0 };
                }
                case FieldType.BoundedString b:
                    return new FieldEntry("", b.IsWide ? FieldTypeId.BoundedWString : FieldTypeId.BoundedString, 0, b.UpperBound, "");
                default:
                    throw new System.InvalidOperationException();
            }
        }

        /// <summary><c>&lt;pkg&gt;/&lt;kind&gt;/&lt;Type&gt;</c> of a nested reference: msg, srv, action, else msg.</summary>
        internal static string CanonicalNestedTypeName(string package, string typeName, IReadOnlyDictionary<string, MessageIR> registry)
        {
            foreach (var kind in MessageKinds.All)
            {
                string candidate = $"{package}/{kind.RawValue()}/{typeName}";
                if (registry.ContainsKey(candidate)) return candidate;
            }
            return $"{package}/msg/{typeName}";
        }

        /// <summary>Every nested IR reachable from the root, once, sorted by ROS type name.</summary>
        private static List<(string TypeName, List<FieldEntry> Fields)> ReferencedTypeDescriptions(
            MessageIR root, IReadOnlyDictionary<string, MessageIR> registry)
        {
            var visited = new HashSet<string>();
            var queue = new List<MessageIR> { root };
            var collected = new List<MessageIR>();
            for (int idx = 0; idx < queue.Count; idx++)
            {
                foreach (var field in queue[idx].Fields)
                {
                    var target = field.Type.NestedTarget();
                    if (target == null) continue;
                    string key = CanonicalNestedTypeName(target.Package, target.TypeName, registry);
                    if (!visited.Add(key)) continue;
                    if (!registry.TryGetValue(key, out var nested))
                        throw new System.InvalidOperationException(
                            $"RIHS01: unresolved nested type '{key}' — Pipeline must surface this as GeneratorError before reaching the hasher");
                    collected.Add(nested);
                    queue.Add(nested);
                }
            }
            return collected
                .OrderBy(m => m.RosTypeName, System.StringComparer.Ordinal)
                .Select(m => (m.RosTypeName, CanonicalFields(m, registry)))
                .ToList();
        }

        private static string BuildJson(string typeName, List<FieldEntry> fields, List<(string TypeName, List<FieldEntry> Fields)> referenced)
        {
            string referencedStr = string.Join(", ", referenced.Select(e =>
                $"{{\"type_name\": \"{e.TypeName}\", \"fields\": [{RenderFields(e.Fields)}]}}"));
            return $"{{\"type_description\": {{\"type_name\": \"{typeName}\", \"fields\": [{RenderFields(fields)}]}}, "
                + $"\"referenced_type_descriptions\": [{referencedStr}]}}";
        }

        private static string RenderFields(List<FieldEntry> fields) => string.Join(", ", fields.Select(f =>
            $"{{\"name\": \"{f.Name}\", \"type\": {{\"type_id\": {f.TypeId}, "
            + $"\"capacity\": {f.Capacity}, \"string_capacity\": {f.StringCapacity}, "
            + $"\"nested_type_name\": \"{f.NestedTypeName}\"}}}}"));

        /// <summary>The <c>type_description_interfaces/msg/FieldType</c> ids.</summary>
        private static class FieldTypeId
        {
            public const int NestedType = 1;
            public const int UInt8 = 3;
            public const int BoundedString = 21;
            public const int BoundedWString = 22;
            public const int ArrayOffset = 48;
            public const int BoundedSequenceOffset = 96;
            public const int UnboundedSequenceOffset = 144;

            public static int ForPrimitive(PrimitiveType p) => p switch
            {
                PrimitiveType.Int8 => 2,
                PrimitiveType.UInt8 => 3,
                PrimitiveType.Int16 => 4,
                PrimitiveType.UInt16 => 5,
                PrimitiveType.Int32 => 6,
                PrimitiveType.UInt32 => 7,
                PrimitiveType.Int64 => 8,
                PrimitiveType.UInt64 => 9,
                PrimitiveType.Float32 => 10,
                PrimitiveType.Float64 => 11,
                // rosidl normalizes `char` to `uint8` before hashing.
                PrimitiveType.Char => 3,
                PrimitiveType.Bool => 15,
                PrimitiveType.Byte => 16,
                PrimitiveType.String => 17,
                _ => 18, // wstring
            };
        }
    }
}
