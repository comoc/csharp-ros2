// Port of swift-ros2-rosidl Sources/swift-ros2-gen/SwiftROS2GenCommand.swift (Apache-2.0).
//
// csharp-ros2-gen --input <pkg>=<dir>@<distro> [--input ...] [--dependency <pkg>=<dir>@<distro> ...]
//                 --output <dir> [--types A,B] [--emit-type-lists] [--dry-run]
//                 [--emit-oracle-samples <dir> --oracle-class <Name> --oracle-namespace <Ns>]
//
// The same package passed for several distros is merged into one distro-conditional type.
// --verify-hashes (checking hashes against a Docker rosidl oracle) is not ported.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;

namespace CSharpROS2.Gen
{
    internal static class Program
    {
        private static int Main(string[] args)
        {
            try
            {
                return Run(args);
            }
            catch (Exception e) when (e is GeneratorError || e is FormatException || e is ArgumentException)
            {
                Console.Error.WriteLine($"error: {e.Message}");
                return 1;
            }
        }

        private static int Run(string[] args)
        {
            var inputs = new List<string>();
            var dependencies = new List<string>();
            string output = "";
            string? types = null;
            bool dryRun = false, emitTypeLists = false;
            string? oracleDir = null;
            string oracleClass = "OracleSamples";
            string oracleNamespace = "CSharpROS2.OracleCorpus";

            for (int i = 0; i < args.Length; i++)
            {
                string Value() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"missing value for {args[i]}");
                switch (args[i])
                {
                    case "--input": inputs.Add(Value()); break;
                    case "--dependency": dependencies.Add(Value()); break;
                    case "--output": output = Value(); break;
                    case "--types": types = Value(); break;
                    case "--dry-run": dryRun = true; break;
                    case "--emit-type-lists": emitTypeLists = true; break;
                    case "--emit-oracle-samples": oracleDir = Value(); break;
                    case "--oracle-class": oracleClass = Value(); break;
                    case "--oracle-namespace": oracleNamespace = Value(); break;
                    case "-h":
                    case "--help":
                        Console.WriteLine("usage: csharp-ros2-gen --input <pkg>=<dir>@<distro> ... --output <dir> "
                            + "[--dependency <pkg>=<dir>@<distro>] [--types A,B] [--emit-type-lists] [--dry-run] "
                            + "[--emit-oracle-samples <dir> --oracle-class <Name> --oracle-namespace <Ns>]");
                        return 0;
                    default: throw new ArgumentException($"unknown option '{args[i]}'");
                }
            }
            if (output.Length == 0) throw new ArgumentException("--output is required");

            IReadOnlySet<string>? allowList = types?.Split(',', StringSplitOptions.RemoveEmptyEntries).ToHashSet();
            var runs = new List<Pipeline.PackageRun>();
            foreach (var raw in inputs)
                runs.Add(new Pipeline.PackageRun(PackageInput.Parse(raw, "--input"), allowList));
            foreach (var raw in dependencies)
                runs.Add(new Pipeline.PackageRun(PackageInput.Parse(raw, "--dependency"), null, Emit: false));

            var files = Pipeline.GenerateMulti(runs, emitTypeLists);
            var samples = oracleDir != null
                ? Pipeline.GenerateOracleSamples(runs, oracleClass, oracleNamespace)
                : new List<GeneratedFile>();
            Write(files, output, dryRun);
            if (oracleDir != null) Write(samples, oracleDir, dryRun);
            return 0;
        }

        private static void Write(IEnumerable<GeneratedFile> files, string root, bool dryRun)
        {
            var utf8 = new UTF8Encoding(false);
            foreach (var file in files)
            {
                string absolute = Path.GetFullPath(Path.Combine(root, file.RelativePath));
                if (dryRun)
                {
                    Console.WriteLine($"WRITE {absolute} ({utf8.GetByteCount(file.Contents)} bytes)");
                    continue;
                }
                Directory.CreateDirectory(Path.GetDirectoryName(absolute)!);
                File.WriteAllText(absolute, file.Contents, utf8);
            }
        }
    }
}
