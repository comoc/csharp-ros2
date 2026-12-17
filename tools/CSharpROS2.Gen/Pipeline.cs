// Port of swift-ros2-rosidl SwiftROS2Gen/Pipeline.swift (Apache-2.0), emitting C#.
// The hash verification mode (--verify-hashes against a Docker rosidl oracle) is not ported.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace CSharpROS2.Gen
{
    /// <summary>A ROS 2 package directory the generator processes, for one distro.</summary>
    public sealed record PackageInput(string Name, string Directory, string Distro = "jazzy")
    {
        /// <summary>Parses <c>&lt;package&gt;=&lt;path&gt;@&lt;distro&gt;</c>; the distro starts after the last '@'.</summary>
        public static PackageInput Parse(string raw, string option)
        {
            int eq = raw.IndexOf('=');
            if (eq < 0 || eq == 0 && raw.Length == 1)
                throw new FormatException($"malformed {option} '{raw}' (expected '<package>=<path>@<distro>')");
            string name = raw.Substring(0, eq);
            string location = raw.Substring(eq + 1);
            int at = location.LastIndexOf('@');
            if (at < 0 || at == location.Length - 1)
                throw new FormatException($"malformed {option} '{raw}' (missing '@<distro>')");
            string path = location.Substring(0, at);
            string distro = location.Substring(at + 1);
            if (path.Length == 0) throw new FormatException($"malformed {option} '{raw}' (missing '<path>')");
            if (!IRBuilder.DistroOrder.Contains(distro))
                throw new FormatException(DistroAllowList.UnknownDistroMessage(distro, option, raw));
            return new PackageInput(name, path, distro);
        }
    }

    /// <summary>The comma-separated list of distributions <c>--distros</c> takes.</summary>
    public static class DistroAllowList
    {
        public static List<string> Parse(string raw, string option)
        {
            var items = raw.Split(',').ToList();
            foreach (var item in items)
            {
                if (item.Length == 0)
                    throw new FormatException($"empty distro in {option} '{raw}' (known distros: {KnownDistros})");
                if (!IRBuilder.DistroOrder.Contains(item))
                    throw new FormatException(UnknownDistroMessage(item, option, raw));
            }
            return items;
        }

        internal static string KnownDistros => string.Join(", ", IRBuilder.DistroOrder);

        internal static string UnknownDistroMessage(string distro, string option, string value) =>
            $"unknown distro '{distro}' in {option} '{value}' (known distros: {KnownDistros})";
    }

    /// <summary>Errors that stop generation.</summary>
    public sealed class GeneratorError : Exception
    {
        public GeneratorError(string message) : base(message) { }

        public static GeneratorError PackageDirectoryMissing(string path) => new($"package directory missing: {path}");

        public static GeneratorError Parse(ParseError error) => new(error.Message);

        public static GeneratorError Parse(string file, int line, string message) => new($"{file}:{line}: {message}");

        public static GeneratorError UnresolvedNestedType(string package, string typeName) =>
            new($"unresolved nested type '{package}/{typeName}' — pass --input or --dependency for '{package}' on the same CLI invocation");

        public static GeneratorError ConflictingPackageRoles(string name) =>
            new($"package '{name}' is passed both as --input and as --dependency");
    }

    /// <summary>A single C# source file produced by the generator.</summary>
    public sealed record GeneratedFile(string RelativePath, string Contents);

    /// <summary>Orchestrates parsing, IR building, hashing and emission.</summary>
    public static class Pipeline
    {
        /// <summary>
        /// Types that emit as nested-only (no type info, not an <c>IRos2Message</c>): embedded as fields
        /// inside other messages and never advertised at the topic level.
        /// </summary>
        public static readonly IReadOnlyCollection<string> DefaultNestedOnlyTypes = new HashSet<string>
        {
            "unique_identifier_msgs/msg/UUID",
            "action_msgs/msg/GoalInfo",
            "action_msgs/msg/GoalStatus",
        };

        public sealed record PackageRun(PackageInput Input, IReadOnlySet<string>? TypesAllowList = null, bool Emit = true)
        {
            /// <summary>A dependency-only run ignores the type allow-list.</summary>
            internal PackageRun ParseRun => Emit ? this : this with { TypesAllowList = null };
        }

        internal static T BuildIR<T>(string file, Func<T> body)
        {
            try
            {
                return body();
            }
            catch (IRBuildError error)
            {
                throw GeneratorError.Parse(file, error.Line ?? 1, error.Message);
            }
        }

        internal static T ParseCall<T>(Func<T> body)
        {
            try
            {
                return body();
            }
            catch (ParseError error)
            {
                throw GeneratorError.Parse(error);
            }
        }

        /// <summary><c>std_msgs</c> → <c>StdMsgs</c>, <c>tf2_msgs</c> → <c>Tf2Msgs</c>.</summary>
        public static string Pascal(string snake) => string.Concat(
            snake.Split('_', StringSplitOptions.RemoveEmptyEntries)
                .Select(p => p.Substring(0, 1).ToUpperInvariant() + p.Substring(1).ToLowerInvariant()));

        /// <summary>The <c>// Source:</c> label of a generated file.</summary>
        internal static string SourceLabel(string package, string typeName, MessageKind kind) =>
            $"{package}/{kind.RawValue()}/{typeName}.{kind.RawValue()}";

        // MARK: - Collect

        internal sealed record CollectedIR(MessageIR IR, string SourceLabel, string TopLevelTypeName, IReadOnlySet<string> Distros);

        internal sealed record ParsedService(string Package, string TypeName);

        internal sealed record ParsedAction(string Package, string TypeName, ActionIR ActionIR);

        internal sealed class Collected
        {
            public List<CollectedIR> UnresolvedIRs { get; } = new();
            public List<ParsedService> Services { get; } = new();
            public List<ParsedAction> Actions { get; } = new();
            public Dictionary<string, MessageIR> Registry { get; } = new();
            public HashSet<string> DependencyPackages { get; } = new();
        }

        internal static Collected Collect(IReadOnlyList<PackageRun> runs)
        {
            var c = new Collected();
            var runsByPackage = new Dictionary<string, List<PackageRun>>();
            var packageOrder = new List<string>();
            foreach (var run in runs.Select(r => r.ParseRun))
            {
                if (!runsByPackage.TryGetValue(run.Input.Name, out var list))
                {
                    runsByPackage[run.Input.Name] = list = new List<PackageRun>();
                    packageOrder.Add(run.Input.Name);
                }
                list.Add(run);
            }
            foreach (var pair in runsByPackage.OrderBy(p => p.Key, StringComparer.Ordinal))
                if (pair.Value.Select(r => r.Emit).Distinct().Count() > 1)
                    throw GeneratorError.ConflictingPackageRoles(pair.Key);
            foreach (var run in runs.Where(r => !r.Emit)) c.DependencyPackages.Add(run.Input.Name);

            foreach (var pkg in packageOrder)
            {
                var pkgRuns = runsByPackage[pkg];
                foreach (var message in MergeAcrossDistros(pkgRuns, MessageKind.Msg))
                    c.UnresolvedIRs.Add(new CollectedIR(message.Parts[0], message.SourceLabel, message.TypeName, message.Distros));
                foreach (var service in MergeAcrossDistros(pkgRuns, MessageKind.Srv))
                {
                    foreach (var half in service.Parts)
                        c.UnresolvedIRs.Add(new CollectedIR(half, service.SourceLabel, service.TypeName, service.Distros));
                    c.Services.Add(new ParsedService(service.Package, service.TypeName));
                }
                foreach (var action in MergeAcrossDistros(pkgRuns, MessageKind.Action))
                {
                    var actionIR = IRBuilder.Action(action.Package, action.TypeName, action.Parts[0], action.Parts[1], action.Parts[2]);
                    foreach (var ir in actionIR.Parts.Concat(actionIR.Wrappers))
                        c.UnresolvedIRs.Add(new CollectedIR(ir, action.SourceLabel, action.TypeName, action.Distros));
                    c.Actions.Add(new ParsedAction(action.Package, action.TypeName, actionIR));
                }
            }
            foreach (var entry in c.UnresolvedIRs) c.Registry[entry.IR.RosTypeName] = entry.IR;
            ValidateAllReferencesResolved(c.Registry);
            foreach (var svc in c.Services)
                ServiceDescription.Register(svc.Package, MessageKind.Srv, svc.TypeName, c.Registry);
            foreach (var act in c.Actions)
                ServiceDescription.Register(act.ActionIR, c.Registry);
            return c;
        }

        private static void ValidateAllReferencesResolved(Dictionary<string, MessageIR> registry)
        {
            foreach (var ir in registry.Values)
            {
                foreach (var field in ir.Fields)
                {
                    var target = field.Type.NestedTarget();
                    if (target == null) continue;
                    if (!MessageKinds.All.Any(k => registry.ContainsKey($"{target.Package}/{k.RawValue()}/{target.TypeName}")))
                        throw GeneratorError.UnresolvedNestedType(target.Package, target.TypeName);
                }
            }
        }

        // MARK: - Generate

        /// <summary>
        /// Multi-package generation: every input is parsed first, then hashed and emitted, so cross-package
        /// references resolve regardless of order. Runs sharing a package name are different distros of it
        /// and are merged into distro-conditional types.
        /// </summary>
        public static List<GeneratedFile> GenerateMulti(IReadOnlyList<PackageRun> runs, bool emitTypeLists = false)
        {
            var c = Collect(runs);
            var emitter = new CSharpEmitter(c.Registry);
            var messageTypesByPackage = new Dictionary<string, List<(string RosName, string ClassRef)>>();

            // Every type gets the hash of every modern distribution, projected onto it.
            var hashesByRosName = new Dictionary<string, Dictionary<string, string?>>();
            foreach (var entry in c.UnresolvedIRs)
                hashesByRosName[entry.IR.RosTypeName] = IRBuilder.ModernDistros.ToDictionary(
                    d => d, d => (string?)Rihs01.Hash(entry.IR, d, c.Registry));

            var results = new List<GeneratedFile>();
            foreach (var entry in c.UnresolvedIRs)
            {
                var ir = entry.IR;
                if (c.DependencyPackages.Contains(ir.Package)) continue;
                if (ir.Kind == MessageKind.Action) continue;
                var hashed = ir.With(perDistroHashes: hashesByRosName[ir.RosTypeName]);
                bool isNested = DefaultNestedOnlyTypes.Contains(ir.RosTypeName);
                string code = emitter.EmitMessageFile(hashed, entry.SourceLabel, isNested);
                if (ir.Kind == MessageKind.Msg && !isNested)
                {
                    if (!messageTypesByPackage.TryGetValue(ir.Package, out var list))
                        messageTypesByPackage[ir.Package] = list = new();
                    list.Add((ir.RosTypeName, emitter.ClassRef(ir.Package, ir.TypeName)));
                }
                results.Add(new GeneratedFile(RelativePath(ir.Package, ir.Kind, ir.TypeName), code));
            }

            foreach (var svc in c.Services.Where(s => !c.DependencyPackages.Contains(s.Package)))
            {
                string reqKey = $"{svc.Package}/srv/{svc.TypeName}_Request";
                string resKey = $"{svc.Package}/srv/{svc.TypeName}_Response";
                var serviceIR = ServiceDescription.ServiceIR(svc.Package, MessageKind.Srv, svc.TypeName);
                var hashesByDistro = IRBuilder.ModernDistros.ToDictionary(d => d, d => new ServiceHashes(
                    hashesByRosName.TryGetValue(reqKey, out var rq) ? rq[d] : null,
                    hashesByRosName.TryGetValue(resKey, out var rs) ? rs[d] : null,
                    Rihs01.Hash(serviceIR, d, c.Registry)));
                string code = emitter.EmitServiceFile(svc.Package, svc.TypeName, hashesByDistro,
                    SourceLabel(svc.Package, svc.TypeName, MessageKind.Srv));
                results.Add(new GeneratedFile(RelativePath(svc.Package, MessageKind.Srv, svc.TypeName), code));
            }

            foreach (var act in c.Actions.Where(a => !c.DependencyPackages.Contains(a.Package)))
            {
                var actionIR = act.ActionIR;
                foreach (var distro in IRBuilder.ModernDistros)
                    IRBuilder.PopulateActionHashes(actionIR, distro, c.Registry);
                string code = emitter.EmitActionFile(actionIR, SourceLabel(act.Package, act.TypeName, MessageKind.Action));
                results.Add(new GeneratedFile(RelativePath(act.Package, MessageKind.Action, act.TypeName), code));
            }

            if (emitTypeLists)
            {
                foreach (var pair in messageTypesByPackage.OrderBy(p => p.Key, StringComparer.Ordinal))
                    results.Add(TypeListFile(pair.Key,
                        pair.Value.OrderBy(t => t.RosName, StringComparer.Ordinal).Select(t => t.ClassRef).ToList()));
            }
            return results;
        }

        /// <summary><c>&lt;Package&gt;/&lt;Msg|Srv|Action&gt;/&lt;Type&gt;.cs</c>.</summary>
        internal static string RelativePath(string package, MessageKind kind, string typeName) =>
            $"{Pascal(package)}/{CSharpEmitter.KindNamespace(kind)}/{typeName}.cs";

        /// <summary><c>&lt;Package&gt;/&lt;Package&gt;MessageTypes.cs</c>: the package's message types, sorted by ROS name.</summary>
        internal static GeneratedFile TypeListFile(string package, IReadOnlyList<string> classRefs)
        {
            string pascal = Pascal(package);
            string className = $"{pascal}MessageTypes";
            var o = new CodeWriter();
            o.Line(CSharpEmitter.Banner);
            o.Line($"// Source: {package}/msg");
            o.Line();
            o.Line($"namespace {pascal}");
            o.Line("{");
            o.Line($"    /// <summary>The message types of the ROS package <c>{package}</c>.</summary>");
            o.Line($"    public static class {className}");
            o.Line("    {");
            o.Line($"        /// <summary>Every message type of <c>{package}/msg</c>, sorted by ROS type name.</summary>");
            o.Line("        public static readonly global::System.Collections.Generic.IReadOnlyList<global::System.Type> All = new global::System.Type[]");
            o.Line("        {");
            foreach (var cls in classRefs) o.Line($"            typeof({cls}),");
            o.Line("        };");
            o.Line("    }");
            o.Line("}");
            return new GeneratedFile($"{pascal}/{className}.cs", o.ToString());
        }

        /// <summary>
        /// Oracle sample sources for every emitted message, service half and action Goal / Result /
        /// Feedback, plus sample factories for dependency types the emitted types reach.
        /// </summary>
        public static List<GeneratedFile> GenerateOracleSamples(IReadOnlyList<PackageRun> runs, string className, string ns)
        {
            var c = Collect(runs);
            var emitter = new CSharpEmitter(c.Registry);
            var sampleEmitter = new OracleSampleEmitter(emitter);
            var methodsByFile = new SortedDictionary<string, List<string>>(StringComparer.Ordinal);
            var samples = new List<(string RosName, MessageIR IR, IReadOnlySet<string> Distros)>();
            var distrosByRosName = c.UnresolvedIRs.ToDictionary(e => e.IR.RosTypeName, e => e.Distros);
            var dependencyIRs = c.UnresolvedIRs.Where(e => c.DependencyPackages.Contains(e.IR.Package))
                .ToDictionary(e => e.IR.RosTypeName, e => e.IR);
            var reached = new List<string>();

            void Add(MessageIR ir, string file)
            {
                if (!methodsByFile.TryGetValue(file, out var list)) methodsByFile[file] = list = new List<string>();
                list.Add(sampleEmitter.EmitFactory(ir));
                foreach (var field in ir.Fields)
                {
                    var target = field.Type.NestedTarget();
                    if (target == null) continue;
                    string key = Rihs01.CanonicalNestedTypeName(target.Package, target.TypeName, c.Registry);
                    if (dependencyIRs.ContainsKey(key)) reached.Add(key);
                }
            }

            foreach (var entry in c.UnresolvedIRs.Where(e => e.IR.Kind != MessageKind.Action && !c.DependencyPackages.Contains(e.IR.Package)))
            {
                Add(entry.IR, $"{className}+{Pascal(entry.IR.Package)}.cs");
                samples.Add((entry.IR.RosTypeName, entry.IR, entry.Distros));
            }
            foreach (var act in c.Actions.Where(a => !c.DependencyPackages.Contains(a.Package)))
            {
                var distros = distrosByRosName.TryGetValue(act.ActionIR.Goal.RosTypeName, out var d) ? d : new HashSet<string>();
                foreach (var part in act.ActionIR.Parts)
                {
                    Add(part, $"{className}+{Pascal(act.Package)}.cs");
                    samples.Add((part.RosTypeName, part, distros));
                }
            }
            var added = new HashSet<string>();
            while (reached.Count > 0)
            {
                string name = reached[^1];
                reached.RemoveAt(reached.Count - 1);
                if (!added.Add(name) || !dependencyIRs.TryGetValue(name, out var ir)) continue;
                Add(ir, $"{className}_Dependencies.cs");
            }

            var files = new List<GeneratedFile>();
            foreach (var pair in methodsByFile)
            {
                var o = new CodeWriter();
                o.Line(CSharpEmitter.Banner);
                o.Line();
                o.Line($"namespace {ns}");
                o.Line("{");
                o.Line($"    internal static partial class {className}");
                o.Line("    {");
                o.Raw(string.Join("\n", pair.Value.Select(m => CSharpEmitter.Reindent(m, "        "))));
                o.Line("    }");
                o.Line("}");
                files.Add(new GeneratedFile(pair.Key, o.ToString()));
            }

            string Literal(IEnumerable<string> distros)
            {
                var set = distros.ToHashSet();
                var known = IRBuilder.DistroOrder.Where(set.Contains).ToList();
                var ordered = known.Concat(set.Except(known).OrderBy(x => x, StringComparer.Ordinal));
                return "new[] { " + string.Join(", ", ordered.Select(x => $"\"{x}\"")) + " }";
            }
            var emittedDistros = runs.Where(r => r.Emit).Select(r => r.Input.Distro).ToHashSet();
            string rollingStandIn = IRBuilder.SchemaDistro("rolling",
                emittedDistros.Intersect(IRBuilder.DistroOrder.Where(x => x != "rolling")).ToList());
            var r = new CodeWriter();
            r.Line(CSharpEmitter.Banner);
            r.Line();
            r.Line($"namespace {ns}");
            r.Line("{");
            r.Line($"    internal static partial class {className}");
            r.Line("    {");
            r.Line("        /// <summary>Every distribution this run read IDL for.</summary>");
            r.Line($"        public static readonly string[] Distributions = {Literal(emittedDistros)};");
            r.Line();
            r.Line("        /// <summary>The distribution whose samples Rolling has when no Rolling IDL was read.</summary>");
            r.Line($"        public const string RollingStandIn = \"{rollingStandIn}\";");
            r.Line();
            r.Line("        /// <summary>Every type, in ROS-name order.</summary>");
            r.Line("        public static readonly OracleType[] Types =");
            r.Line("        {");
            foreach (var s in samples.OrderBy(s => s.RosName, StringComparer.Ordinal))
            {
                string cls = emitter.ClassRef(s.IR.Package, s.IR.TypeName);
                r.Line($"            new OracleType(\"{s.RosName}\", {Literal(s.Distros)}, () => {OracleSampleEmitter.MethodName(cls)}(), () => new {cls}()),");
            }
            r.Line("        };");
            r.Line("    }");
            r.Line("}");
            files.Add(new GeneratedFile($"{className}.cs", r.ToString()));
            return files;
        }

        // MARK: - Merging across distributions

        private sealed record InterfaceSource(string Path, List<IdlFile> Idl, List<MessageIR> IR)
        {
            public bool SameParts(InterfaceSource other) =>
                Idl.Count == other.Idl.Count && Idl.Zip(other.Idl).All(p => p.First.SameDeclarations(p.Second));
        }

        internal sealed record InterfaceType(
            string Package, string TypeName, MessageKind Kind, IReadOnlySet<string> Distros, List<MessageIR> Parts)
        {
            public string SourceLabel => Pipeline.SourceLabel(Package, TypeName, Kind);
        }

        private static (string Type, string[] Parts) MergeErrorNames(MessageKind kind) => kind switch
        {
            MessageKind.Msg => ("message", new[] { "" }),
            MessageKind.Srv => ("service", new[] { "request", "response" }),
            _ => ("action", new[] { "goal", "result", "feedback" }),
        };

        /// <summary>The IDL files of <paramref name="kind"/> of a run whose type passes the allow-list, sorted by file name.</summary>
        private static List<(string TypeName, string Path, string Contents)> IdlSources(
            PackageRun run, MessageKind kind, IReadOnlySet<string>? allowList)
        {
            string packageDirectory = run.Input.Directory;
            if (!System.IO.Directory.Exists(packageDirectory)) throw GeneratorError.PackageDirectoryMissing(packageDirectory);
            string directory = Path.Combine(packageDirectory, kind.RawValue());
            if (!System.IO.Directory.Exists(directory)) return new();
            return System.IO.Directory.GetFiles(directory, "*." + kind.RawValue())
                .Where(f => !Path.GetFileName(f).StartsWith(".", StringComparison.Ordinal)
                    && Path.GetExtension(f) == "." + kind.RawValue())
                .OrderBy(f => Path.GetFileName(f), StringComparer.Ordinal)
                .Select(f => (TypeName: Path.GetFileNameWithoutExtension(f), Path: f))
                .Where(f => allowList == null || allowList.Contains(f.TypeName))
                .Select(f => (f.TypeName, f.Path, File.ReadAllText(f.Path)))
                .ToList();
        }

        private static List<(string TypeName, InterfaceSource Source)> InterfaceSources(
            PackageRun run, MessageKind kind, IReadOnlySet<string>? allowList)
        {
            string package = run.Input.Name;
            return IdlSources(run, kind, allowList).Select(file =>
            {
                var idl = ParseCall(() => kind switch
                {
                    MessageKind.Msg => new List<IdlFile> { Parser.ParseMessage(file.Contents, file.Path, package, file.TypeName) },
                    MessageKind.Srv => Parser.ParseService(file.Contents, file.Path, package, file.TypeName) is var s
                        ? new List<IdlFile> { s.Request, s.Response } : null!,
                    _ => Parser.ParseAction(file.Contents, file.Path, package, file.TypeName) is var a
                        ? new List<IdlFile> { a.Goal, a.Result, a.Feedback } : null!,
                });
                var ir = BuildIR(file.Path, () => idl.Select(i => IRBuilder.Build(i, kind)).ToList());
                return (file.TypeName, new InterfaceSource(file.Path, idl, ir));
            }).ToList();
        }

        internal static List<InterfaceType> MergeAcrossDistros(List<PackageRun> runs, MessageKind kind)
        {
            HashSet<string>? allowList = null;
            foreach (var run in runs)
                if (run.TypesAllowList != null) (allowList ??= new HashSet<string>()).UnionWith(run.TypesAllowList);
            var sourcesByName = new Dictionary<string, Dictionary<string, InterfaceSource>>();
            var order = new List<string>();
            foreach (var run in runs)
            {
                foreach (var (name, source) in InterfaceSources(run, kind, allowList))
                {
                    if (!sourcesByName.TryGetValue(name, out var byDistro))
                    {
                        sourcesByName[name] = byDistro = new Dictionary<string, InterfaceSource>();
                        order.Add(name);
                    }
                    byDistro[run.Input.Distro] = source;
                }
            }
            return order.Select(n => Merge(n, kind, sourcesByName[n])).ToList();
        }

        private static InterfaceType Merge(string typeName, MessageKind kind, Dictionary<string, InterfaceSource> sources)
        {
            string oldestDistro = IRBuilder.OldestDistro(sources.Keys);
            var oldest = sources[oldestDistro];
            string package = oldest.Idl[0].Package;
            InterfaceType Type(List<MessageIR> parts) =>
                new InterfaceType(package, typeName, kind, sources.Keys.ToHashSet(), parts);
            if (sources.Values.All(s => s.SameParts(oldest))) return Type(oldest.IR);

            string label = SourceLabel(package, typeName, kind);
            var names = MergeErrorNames(kind);
            GeneratorError Failure(int part, string detail, string? distro, int line)
            {
                string name = names.Parts[part];
                return GeneratorError.Parse(distro == null ? label : sources[distro].Path, line,
                    $"{names.Type} '{typeName}' cannot be merged across distributions: {(name.Length == 0 ? "" : name + " ")}{detail}");
            }
            int LineOf(string field, int part, string distro) =>
                sources[distro].Idl[part].Fields.FirstOrDefault(f => f.Name == field)?.SourceLine ?? 1;

            var parts = new List<MessageIR>();
            for (int part = 0; part < oldest.Idl.Count; part++)
            {
                try
                {
                    int p = part;
                    parts.Add(BuildIR(label, () => IRBuilder.Merge(sources.ToDictionary(s => s.Key, s => s.Value.Idl[p]), kind)));
                }
                catch (IRMergeError error)
                {
                    if (error.Kind != IRMergeError.ErrorKind.ConflictingFieldType) throw Failure(part, error.Message, null, 1);
                    var groups = new List<(FieldType Type, List<string> Distros)>();
                    foreach (var distro in IRBuilder.DistroOrder)
                    {
                        if (!error.PerDistroTypes!.TryGetValue(distro, out var t)) continue;
                        int i = groups.FindIndex(g => g.Type == t);
                        if (i >= 0) groups[i].Distros.Add(distro);
                        else groups.Add((t, new List<string> { distro }));
                    }
                    string changed = groups.Count > 1 ? groups[1].Distros[0] : groups[0].Distros[0];
                    var types = groups.Select(g => $"{g.Type.IdlName()} in [{string.Join(", ", g.Distros)}]");
                    throw Failure(part, $"field '{error.FieldName}' changes type: {string.Join(", ", types)}", changed,
                        LineOf(error.FieldName!, part, changed));
                }
                catch (FieldOrderError error)
                {
                    throw Failure(part, error.Detail, error.Distro, LineOf(error.Field, part, error.Distro));
                }
            }
            for (int part = 0; part < parts.Count; part++)
            {
                var gap = DistroGap(parts[part], sources.Keys.ToHashSet());
                if (gap == null) continue;
                var g = gap.Value;
                string back = g.PresentIn.First(d => IRBuilder.DistroIndex(d) > IRBuilder.DistroIndex(g.MissingFrom[0]));
                throw Failure(part,
                    $"field '{g.Field}' exists in [{string.Join(", ", g.PresentIn)}] but not in [{string.Join(", ", g.MissingFrom)}] between them — a field must exist in one contiguous run of distributions",
                    back, LineOf(g.Field, part, back));
            }
            return Type(parts);
        }

        /// <summary>The first field missing from a read distribution between two that have it.</summary>
        internal static (string Field, List<string> PresentIn, List<string> MissingFrom)? DistroGap(MessageIR ir, IReadOnlySet<string> readDistros)
        {
            var ordered = IRBuilder.DistroOrder.Where(readDistros.Contains).ToList();
            foreach (var field in ir.Fields)
            {
                var present = field.Availability.OnlyIn;
                if (present == null) continue;
                int first = ordered.FindIndex(present.Contains);
                int last = ordered.FindLastIndex(present.Contains);
                if (first < 0) continue;
                var gap = ordered.Skip(first).Take(last - first + 1).Where(d => !present.Contains(d)).ToList();
                if (gap.Count > 0) return (field.Ros2Name, ordered.Where(present.Contains).ToList(), gap);
            }
            return null;
        }
    }
}
