// Port of swift-ros2-rosidl SwiftROS2Gen/IR/IRBuilder.swift (Apache-2.0).

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

namespace CSharpROS2.Gen
{
    /// <summary>Transforms parsed IDL into the distro-neutral <see cref="MessageIR"/>.</summary>
    public static class IRBuilder
    {
        private static readonly char[] Whitespaces = { ' ', '\t' };

        /// <summary>
        /// Canonical ordering of distros for the multi-distro merge walk. Every other distro list in
        /// the generator derives from this one.
        /// </summary>
        public static readonly IReadOnlyList<string> DistroOrder = new[] { "humble", "jazzy", "kilted", "lyrical", "rolling" };

        /// <summary>The distros with RIHS01 type hashes: every distro after Humble.</summary>
        public static readonly IReadOnlyList<string> ModernDistros = DistroOrder.Where(d => d != "humble").ToArray();

        internal static int DistroIndex(string distro)
        {
            for (int i = 0; i < DistroOrder.Count; i++)
                if (DistroOrder[i] == distro) return i;
            return -1;
        }

        /// <summary>Builds the IR of one parsed IDL file.</summary>
        public static MessageIR Build(IdlFile idl, MessageKind kind = MessageKind.Msg)
        {
            var fields = idl.Fields.Select(f =>
            {
                var irType = Lift(f.Type, idl.Package);
                var dv = f.DefaultExpression == null
                    ? null
                    : AtLine(f.SourceLine, () => ParseDefault(f.DefaultExpression, irType, f.Name));
                return new FieldIR(f.Name, SnakeToCamel(f.Name), irType, dv);
            }).ToList();
            var constants = idl.Constants.Select(c =>
                new ConstantIR(c.Name, c.Type, AtLine(c.SourceLine, () => ParseConstantValue(c.Value, c.Type, c.Name)))).ToList();
            return new MessageIR(idl.Package, idl.TypeName, kind, fields, constants);
        }

        internal static T AtLine<T>(int line, Func<T> body)
        {
            try
            {
                return body();
            }
            catch (IRBuildError error) when (error.Line == null)
            {
                throw new IRBuildError(error.Message, line);
            }
        }

        // MARK: - Lifting

        internal static FieldType Lift(IdlFieldType t, string currentPackage) => t switch
        {
            IdlFieldType.Primitive p => new FieldType.Primitive(p.Type),
            IdlFieldType.Nested n => new FieldType.Nested(n.Package ?? currentPackage, n.TypeName),
            IdlFieldType.Array a => new FieldType.Array(Lift(a.Element, currentPackage), a.Length),
            IdlFieldType.Sequence s => new FieldType.Sequence(Lift(s.Element, currentPackage), s.UpperBound),
            IdlFieldType.BoundedString b => new FieldType.BoundedString(b.IsWide, b.UpperBound),
            _ => throw new InvalidOperationException(),
        };

        // MARK: - Defaults

        internal static DefaultValue ParseDefault(string expr, FieldType type, string fieldName)
        {
            switch (type)
            {
                case FieldType.Primitive p:
                    return ParseConstantValue(expr, p.Type, fieldName);
                case FieldType.Array a:
                {
                    var items = ListItems(expr, "array", fieldName);
                    if (items.Count != a.Length)
                        throw new IRBuildError($"default for '{fieldName}' has {items.Count} elements, expected {a.Length}");
                    return new DefaultValue.Array(items.Select(i => ParseDefault(i, a.Element, fieldName)).ToList());
                }
                case FieldType.Sequence s:
                {
                    var items = ListItems(expr, "sequence", fieldName);
                    if (s.UpperBound is int upper && items.Count > upper)
                        throw new IRBuildError($"default for '{fieldName}' has {items.Count} elements, exceeds bound {upper}");
                    return new DefaultValue.Array(items.Select(i => ParseDefault(i, s.Element, fieldName)).ToList());
                }
                case FieldType.BoundedString b:
                {
                    string stripped = StripQuotes(expr);
                    int count = CharacterCount(stripped);
                    if (count > b.UpperBound)
                        throw new IRBuildError(
                            $"default for bounded-string field '{fieldName}' has {count} chars, exceeds bound {b.UpperBound}");
                    return new DefaultValue.String(stripped);
                }
                default:
                    throw new IRBuildError($"nested field '{fieldName}' cannot have a default value");
            }
        }

        /// <summary>Swift <c>String.count</c>: extended grapheme clusters.</summary>
        private static int CharacterCount(string s) => new StringInfo(s).LengthInTextElements;

        private static string StripQuotes(string raw) =>
            raw.StartsWith("\"", StringComparison.Ordinal) && raw.EndsWith("\"", StringComparison.Ordinal) && CharacterCount(raw) >= 2
                ? raw.Substring(1, raw.Length - 2)
                : raw;

        /// <summary>The items of <c>[a, b, c]</c>, trimmed; a comma inside quotes does not split.</summary>
        internal static List<string> ListItems(string expr, string kind, string fieldName)
        {
            string trimmed = expr.Trim(Whitespaces);
            if (!trimmed.StartsWith("[", StringComparison.Ordinal) || !trimmed.EndsWith("]", StringComparison.Ordinal) || trimmed.Length < 2)
                throw new IRBuildError($"default for {kind} field '{fieldName}' must be '[...]', got '{expr}'");
            string inside = trimmed.Substring(1, trimmed.Length - 2);
            if (inside.All(char.IsWhiteSpace)) return new List<string>();
            var items = new List<string>();
            var current = new StringBuilder();
            char? quote = null;
            bool escaped = false;
            foreach (char character in inside)
            {
                if (escaped)
                {
                    escaped = false;
                }
                else if (character == '\\' && quote != null)
                {
                    escaped = true;
                }
                else if (quote is char open)
                {
                    if (character == open) quote = null;
                }
                else if (character == '"' || character == '\'')
                {
                    quote = character;
                }
                else if (character == ',')
                {
                    items.Add(current.ToString().Trim(Whitespaces));
                    current.Clear();
                    continue;
                }
                current.Append(character);
            }
            items.Add(current.ToString().Trim(Whitespaces));
            return items;
        }

        // MARK: - Constant values

        internal static DefaultValue ParseConstantValue(string raw, PrimitiveType type, string name)
        {
            switch (type)
            {
                case PrimitiveType.Bool:
                    return ParseBool(raw) is bool b
                        ? new DefaultValue.Bool(b)
                        : throw new IRBuildError($"'{name}' bool literal must be true/false/1/0, got '{raw}'");
                case PrimitiveType.Int8:
                case PrimitiveType.Int16:
                case PrimitiveType.Int32:
                case PrimitiveType.Int64:
                case PrimitiveType.Char:
                {
                    if (!long.TryParse(raw, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out long n))
                        throw new IRBuildError($"'{name}' {type.RawValue()} literal '{raw}' is not an integer");
                    ValidateIntRange(n, type, name);
                    return new DefaultValue.Int(n);
                }
                case PrimitiveType.UInt8:
                case PrimitiveType.UInt16:
                case PrimitiveType.UInt32:
                case PrimitiveType.UInt64:
                case PrimitiveType.Byte:
                {
                    // Swift `UInt64("+5")` accepts a leading '+'; a '-' is rejected.
                    if (raw.StartsWith("-", StringComparison.Ordinal)
                        || !ulong.TryParse(raw, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out ulong n))
                        throw new IRBuildError($"'{name}' {type.RawValue()} literal '{raw}' is not a non-negative integer");
                    ValidateUIntRange(n, type, name);
                    return new DefaultValue.UInt(n);
                }
                case PrimitiveType.Float32:
                case PrimitiveType.Float64:
                    return SwiftDouble.TryParse(raw, out double d)
                        ? new DefaultValue.Float(d)
                        : throw new IRBuildError($"'{name}' {type.RawValue()} literal '{raw}' is not a number");
                default:
                    return new DefaultValue.String(StripQuotes(raw));
            }
        }

        internal static bool? ParseBool(string s) => s.ToLowerInvariant() switch
        {
            "true" or "1" => true,
            "false" or "0" => false,
            _ => null,
        };

        internal static void ValidateIntRange(long n, PrimitiveType type, string name)
        {
            long lo, hi;
            switch (type)
            {
                case PrimitiveType.Char:
                case PrimitiveType.Int8: (lo, hi) = (sbyte.MinValue, sbyte.MaxValue); break;
                case PrimitiveType.Int16: (lo, hi) = (short.MinValue, short.MaxValue); break;
                case PrimitiveType.Int32: (lo, hi) = (int.MinValue, int.MaxValue); break;
                default: return;
            }
            if (n < lo || n > hi)
                throw new IRBuildError($"constant '{name}' value {n} out of range for {type.RawValue()} ({lo}...{hi})");
        }

        internal static void ValidateUIntRange(ulong n, PrimitiveType type, string name)
        {
            ulong hi;
            switch (type)
            {
                case PrimitiveType.Byte:
                case PrimitiveType.UInt8: hi = byte.MaxValue; break;
                case PrimitiveType.UInt16: hi = ushort.MaxValue; break;
                case PrimitiveType.UInt32: hi = uint.MaxValue; break;
                default: return;
            }
            if (n > hi) throw new IRBuildError($"constant '{name}' value {n} out of range for {type.RawValue()} (0...{hi})");
        }

        // MARK: - Naming

        public static string SnakeToCamel(string snake)
        {
            int leading = 0;
            while (leading < snake.Length && snake[leading] == '_') leading++;
            var parts = snake.Substring(leading).Split('_', StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length == 0) return snake;
            var result = new StringBuilder(new string('_', leading));
            result.Append(parts[0].ToLowerInvariant());
            foreach (var part in parts.Skip(1))
                result.Append(part.Substring(0, 1).ToUpperInvariant()).Append(part.Substring(1).ToLowerInvariant());
            return result.ToString();
        }

        // MARK: - Actions

        /// <summary>Builds an <see cref="ActionIR"/> from a parsed <see cref="IdlAction"/>.</summary>
        public static ActionIR Build(IdlAction idl) => Action(
            idl.Package, idl.TypeName,
            Build(idl.Goal, MessageKind.Action), Build(idl.Result, MessageKind.Action), Build(idl.Feedback, MessageKind.Action));

        /// <summary>Builds one action from the <c>.action</c> of each distribution that has it.</summary>
        public static ActionIR Build(IReadOnlyDictionary<string, IdlAction> actions)
        {
            var identity = actions[OldestDistro(actions.Keys)];
            return Action(
                identity.Package, identity.TypeName,
                Build(actions.ToDictionary(p => p.Key, p => p.Value.Goal), MessageKind.Action),
                Build(actions.ToDictionary(p => p.Key, p => p.Value.Result), MessageKind.Action),
                Build(actions.ToDictionary(p => p.Key, p => p.Value.Feedback), MessageKind.Action));
        }

        internal static ActionIR Action(string package, string typeName, MessageIR goal, MessageIR result, MessageIR feedback)
        {
            var w = SynthesizeActionWrappers(package, typeName);
            return new ActionIR(package, typeName, goal, result, feedback, w[0], w[1], w[2], w[3], w[4]);
        }

        /// <summary>The five wire-level wrappers of the rcl action protocol, with the rosidl field shapes.</summary>
        internal static MessageIR[] SynthesizeActionWrappers(string actionPackage, string actionTypeName)
        {
            var goalId = new FieldIR("goal_id", "goalId", new FieldType.Nested("unique_identifier_msgs", "UUID"));
            var accepted = new FieldIR("accepted", "accepted", new FieldType.Primitive(PrimitiveType.Bool));
            var stamp = new FieldIR("stamp", "stamp", new FieldType.Nested("builtin_interfaces", "Time"));
            var status = new FieldIR("status", "status", new FieldType.Primitive(PrimitiveType.Int8));
            var goal = new FieldIR("goal", "goal", new FieldType.Nested(actionPackage, $"{actionTypeName}_Goal"));
            var result = new FieldIR("result", "result", new FieldType.Nested(actionPackage, $"{actionTypeName}_Result"));
            var feedback = new FieldIR("feedback", "feedback", new FieldType.Nested(actionPackage, $"{actionTypeName}_Feedback"));
            MessageIR Wrapper(string suffix, params FieldIR[] fields) =>
                new MessageIR(actionPackage, $"{actionTypeName}_{suffix}", MessageKind.Action, fields);
            return new[]
            {
                Wrapper("SendGoal_Request", goalId, goal),
                Wrapper("SendGoal_Response", accepted, stamp),
                Wrapper("GetResult_Request", goalId),
                Wrapper("GetResult_Response", status, result),
                Wrapper("FeedbackMessage", goalId, feedback),
            };
        }

        /// <summary>
        /// Computes the RIHS01 hashes of every contained type and of the <c>_SendGoal</c> /
        /// <c>_GetResult</c> services for <paramref name="distro"/>, and stores them.
        /// </summary>
        public static void PopulateActionHashes(ActionIR ir, string distro, IReadOnlyDictionary<string, MessageIR>? extraRegistry = null)
        {
            var registry = extraRegistry == null
                ? new Dictionary<string, MessageIR>()
                : new Dictionary<string, MessageIR>(extraRegistry);
            foreach (var m in ir.Parts.Concat(ir.Wrappers)) registry[m.RosTypeName] = m;
            ServiceDescription.Register(ir, registry);

            string Hash(MessageIR message) => Rihs01.Hash(message, distro, registry);
            var hashes = new ActionHashes(
                Hash(ir.Goal), Hash(ir.Result), Hash(ir.Feedback),
                Hash(ir.SendGoalRequest), Hash(ir.SendGoalResponse),
                Hash(ir.GetResultRequest), Hash(ir.GetResultResponse),
                Hash(ir.FeedbackMessage),
                Hash(ServiceDescription.ServiceIR(ir.Package, MessageKind.Action, $"{ir.TypeName}_SendGoal")),
                Hash(ServiceDescription.ServiceIR(ir.Package, MessageKind.Action, $"{ir.TypeName}_GetResult")));

            ir.Goal.PerDistroHashes[distro] = hashes.GoalHash;
            ir.Result.PerDistroHashes[distro] = hashes.ResultHash;
            ir.Feedback.PerDistroHashes[distro] = hashes.FeedbackHash;
            ir.SendGoalRequest.PerDistroHashes[distro] = hashes.SendGoalRequestHash;
            ir.SendGoalResponse.PerDistroHashes[distro] = hashes.SendGoalResponseHash;
            ir.GetResultRequest.PerDistroHashes[distro] = hashes.GetResultRequestHash;
            ir.GetResultResponse.PerDistroHashes[distro] = hashes.GetResultResponseHash;
            ir.FeedbackMessage.PerDistroHashes[distro] = hashes.FeedbackMessageHash;
            ir.PerDistroHashes[distro] = hashes;
        }

        // MARK: - Multi-distro

        /// <summary>The oldest of <paramref name="distros"/> in <see cref="DistroOrder"/>; else the first alphabetically.</summary>
        internal static string OldestDistro(IEnumerable<string> distros)
        {
            var set = distros.ToList();
            return DistroOrder.FirstOrDefault(set.Contains) ?? set.OrderBy(d => d, StringComparer.Ordinal).First();
        }

        /// <summary>
        /// The distro whose IDL gives a type read for the distros <paramref name="read"/> its shape and
        /// hash on <paramref name="distro"/>: <paramref name="distro"/> itself when it was read, else the
        /// newest read distro older than it, else the oldest read one.
        /// </summary>
        public static string SchemaDistro(string distro, IReadOnlyCollection<string> read)
        {
            int index = DistroIndex(distro);
            if (read.Contains(distro) || index < 0) return distro;
            var ordered = DistroOrder.Where(read.Contains).ToList();
            if (ordered.Count == 0) return distro;
            return ordered.LastOrDefault(d => DistroIndex(d) < index) ?? ordered[0];
        }

        /// <summary>Builds a unified IR from one parsed IDL per distro.</summary>
        public static MessageIR Build(IReadOnlyDictionary<string, IdlFile> idls, MessageKind kind = MessageKind.Msg)
        {
            try
            {
                return Merge(idls, kind);
            }
            catch (FieldOrderError error)
            {
                throw new IRBuildError(error.Message);
            }
        }

        internal static MessageIR Merge(IReadOnlyDictionary<string, IdlFile> idls, MessageKind kind)
        {
            if (idls.Count == 0) throw new ArgumentException("IRBuilder.Build(perDistro:) needs at least one IDL");

            var identityPerDistro = idls.ToDictionary(p => p.Key, p => $"{p.Value.Package}/{p.Value.TypeName}");
            if (identityPerDistro.Values.Distinct().Count() > 1)
            {
                var any = idls.First().Value;
                string detail = string.Join(", ", identityPerDistro.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => $"{p.Key}={p.Value}"));
                throw new IRMergeError(IRMergeError.ErrorKind.IdentityMismatch, $"{any.Package}/{any.TypeName}",
                    $"{any.Package}/{any.TypeName}: distros disagree on identity: {detail}");
            }
            string firstKey = idls.Keys.OrderBy(k => k, StringComparer.Ordinal).First();
            string canonicalPackage = idls[firstKey].Package;
            string canonicalType = idls[firstKey].TypeName;

            var orderedDistros = DistroOrder.Where(idls.ContainsKey).ToList();

            var fieldOrder = new List<string>();
            var fieldListPerDistro = new List<(string Distro, List<string> Fields)>();
            var fieldTypeByName = new Dictionary<string, FieldType>();
            var fieldTypesPerDistro = new Dictionary<string, Dictionary<string, FieldType>>();
            var latestFieldByName = new Dictionary<string, (DefaultValue? Default, string Camel)>();
            var presenceByName = new Dictionary<string, HashSet<string>>();
            var presencePerDistro = new Dictionary<string, HashSet<string>>();

            foreach (var distro in orderedDistros)
            {
                var idl = idls[distro];
                var thisPresence = new HashSet<string>();
                var thisFields = new List<string>();
                foreach (var f in idl.Fields)
                {
                    var irType = Lift(f.Type, idl.Package);
                    if (thisPresence.Add(f.Name)) thisFields.Add(f.Name);
                    if (!fieldTypesPerDistro.TryGetValue(f.Name, out var perDistro))
                        fieldTypesPerDistro[f.Name] = perDistro = new Dictionary<string, FieldType>();
                    perDistro[distro] = irType;
                    if (!fieldTypeByName.ContainsKey(f.Name))
                    {
                        fieldTypeByName[f.Name] = irType;
                        fieldOrder.Add(f.Name);
                    }
                    var dv = f.DefaultExpression == null
                        ? null
                        : AtLine(f.SourceLine, () => ParseDefault(f.DefaultExpression, irType, f.Name));
                    latestFieldByName[f.Name] = (dv, SnakeToCamel(f.Name));
                    if (!presenceByName.TryGetValue(f.Name, out var presence))
                        presenceByName[f.Name] = presence = new HashSet<string>();
                    presence.Add(distro);
                }
                presencePerDistro[distro] = thisPresence;
                fieldListPerDistro.Add((distro, thisFields));
            }

            string? conflicting = fieldOrder.FirstOrDefault(name =>
                fieldTypesPerDistro[name].Values.Any(t => t != fieldTypeByName[name]));
            if (conflicting != null)
            {
                var types = fieldTypesPerDistro[conflicting];
                string detail = string.Join(", ", types.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => $"{p.Key}={p.Value}"));
                throw new IRMergeError(IRMergeError.ErrorKind.ConflictingFieldType, $"{canonicalPackage}/{canonicalType}",
                    $"{canonicalPackage}/{canonicalType}: field '{conflicting}' has conflicting types across distros: {detail}",
                    conflicting, types);
            }

            var mergedOrder = MergeFieldOrder(fieldListPerDistro, fieldOrder, $"{canonicalPackage}/{kind.RawValue()}/{canonicalType}");

            var allDistros = new HashSet<string>(orderedDistros);
            var fields = mergedOrder.Select(name =>
            {
                var presence = presenceByName[name];
                var availability = presence.SetEquals(allDistros) ? FieldAvailability.All : FieldAvailability.Only(presence);
                var meta = latestFieldByName[name];
                return new FieldIR(name, meta.Camel, fieldTypeByName[name], meta.Default, availability);
            }).ToList();

            var constantsByName = new Dictionary<string, ConstantIR>();
            var constantOrder = new List<string>();
            foreach (var distro in orderedDistros)
            {
                foreach (var c in idls[distro].Constants)
                {
                    var dv = AtLine(c.SourceLine, () => ParseConstantValue(c.Value, c.Type, c.Name));
                    if (!constantsByName.ContainsKey(c.Name)) constantOrder.Add(c.Name);
                    constantsByName[c.Name] = new ConstantIR(c.Name, c.Type, dv);
                }
            }
            var constants = constantOrder.Select(n => constantsByName[n]).ToList();

            return new MessageIR(canonicalPackage, canonicalType, kind, fields, constants,
                new Dictionary<string, string?>(), presencePerDistro);
        }

        /// <summary>One field order that every distro's own order is a subsequence of.</summary>
        internal static List<string> MergeFieldOrder(
            List<(string Distro, List<string> Fields)> lists, List<string> firstSeen, string typeName)
        {
            var merged = TopologicalOrder(lists, firstSeen);
            if (merged.Count != firstSeen.Count) throw ReorderError(lists, firstSeen, typeName);
            foreach (var list in lists)
            {
                var present = new HashSet<string>(list.Fields);
                var projected = merged.Where(present.Contains).ToList();
                if (!projected.SequenceEqual(list.Fields))
                {
                    string field = list.Fields.Zip(projected).FirstOrDefault(p => p.First != p.Second).First ?? list.Fields[0];
                    throw new FieldOrderError(typeName, list.Distro, field, $"the merged field order does not match {list.Distro}");
                }
            }
            return merged;
        }

        private static List<string> TopologicalOrder(IEnumerable<(string Distro, List<string> Fields)> lists, List<string> firstSeen)
        {
            var rank = new Dictionary<string, int>();
            for (int i = 0; i < firstSeen.Count; i++) rank[firstSeen[i]] = i;
            var successors = new Dictionary<string, HashSet<string>>();
            var predecessorCount = firstSeen.ToDictionary(f => f, _ => 0);
            foreach (var list in lists)
            {
                for (int i = 0; i + 1 < list.Fields.Count; i++)
                {
                    string a = list.Fields[i], b = list.Fields[i + 1];
                    if (!successors.TryGetValue(a, out var set)) successors[a] = set = new HashSet<string>();
                    if (set.Add(b)) predecessorCount[b] = predecessorCount.TryGetValue(b, out int c) ? c + 1 : 1;
                }
            }
            var merged = new List<string>();
            var ready = new HashSet<string>(firstSeen.Where(f => predecessorCount[f] == 0));
            while (ready.Count > 0)
            {
                string next = ready.OrderBy(r => rank[r]).First();
                ready.Remove(next);
                merged.Add(next);
                if (successors.TryGetValue(next, out var succ))
                {
                    foreach (var s in succ)
                    {
                        predecessorCount[s]--;
                        if (predecessorCount[s] == 0) ready.Add(s);
                    }
                }
            }
            return merged;
        }

        private static FieldOrderError ReorderError(List<(string Distro, List<string> Fields)> lists, List<string> firstSeen, string typeName)
        {
            for (int i = 0; i < lists.Count; i++)
            {
                var earlier = lists[i];
                var position = new Dictionary<string, int>();
                for (int k = 0; k < earlier.Fields.Count; k++) position[earlier.Fields[k]] = k;
                foreach (var later in lists.Skip(i + 1))
                {
                    var shared = later.Fields.Where(position.ContainsKey).ToList();
                    for (int k = 0; k + 1 < shared.Count; k++)
                    {
                        string a = shared[k], b = shared[k + 1];
                        if (position[a] > position[b])
                            return new FieldOrderError(typeName, later.Distro, a,
                                $"fields '{b}', '{a}' are in a different order in {later.Distro} than in {earlier.Distro}");
                    }
                }
            }
            var merged = TopologicalOrder(lists, firstSeen);
            string names = string.Join(", ", firstSeen.Where(f => !merged.Contains(f)).Select(f => $"'{f}'"));
            for (int end = 0; end < lists.Count; end++)
            {
                var prefix = lists.Take(end + 1).ToList();
                var fields = new HashSet<string>(prefix.SelectMany(l => l.Fields));
                var fitting = new HashSet<string>(TopologicalOrder(prefix, firstSeen.Where(fields.Contains).ToList()));
                string? field = lists[end].Fields.FirstOrDefault(f => !fitting.Contains(f));
                if (field != null)
                    return new FieldOrderError(typeName, lists[end].Distro, field,
                        $"fields {names} cannot be put in one order that matches every distribution");
            }
            throw new InvalidOperationException("IRBuilder.ReorderError: every distro's field order fits");
        }
    }

    /// <summary>Fields of one type that no single order fits in every distribution.</summary>
    internal sealed class FieldOrderError : Exception
    {
        public string TypeName { get; }
        public string Distro { get; }
        public string Field { get; }
        public string Detail { get; }

        public FieldOrderError(string typeName, string distro, string field, string detail) : base($"{typeName}: {detail}")
        {
            TypeName = typeName;
            Distro = distro;
            Field = field;
            Detail = detail;
        }
    }
}
