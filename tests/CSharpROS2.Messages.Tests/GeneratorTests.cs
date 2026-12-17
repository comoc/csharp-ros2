// Tests of csharp-ros2-gen (tools/CSharpROS2.Gen), after swift-ros2-rosidl Tests/SwiftROS2GenTests
// (ParserTests, PackageInputParsingTests, DistroAllowListParsingTests, MergeErrorTests) and a check that
// the committed generated fixture sources are what the generator writes now.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using CSharpROS2.Gen;
using Xunit;

namespace CSharpROS2.Messages.Tests
{
    public class GeneratorTests
    {
        private static string RepoRoot()
        {
            var dir = new DirectoryInfo(AppContext.BaseDirectory);
            while (dir != null && !File.Exists(Path.Combine(dir.FullName, "CSharpROS2.slnx"))) dir = dir.Parent;
            return dir?.FullName ?? throw new InvalidOperationException("repository root not found");
        }

        [Fact]
        public void ParserRejectsWString()
        {
            var e = Assert.Throws<ParseError>(() => Parser.ParseMessage("int32 a\nwstring b\n", "W.msg", "pkg", "W"));
            Assert.Equal(2, e.Line);
            Assert.Contains("wstring is not supported yet", e.Message);
        }

        [Fact]
        public void ParserReadsBoundsDefaultsAndConstants()
        {
            var idl = Parser.ParseMessage("uint8 OK=0\nstring<=5 name \"x\"\nfloat64[3] v [1.0, 2.0, 3.0]\nint32[<=2] s\n", "M.msg", "pkg", "M");
            Assert.Single(idl.Constants);
            Assert.Equal(new[] { "name", "v", "s" }, idl.Fields.Select(f => f.Name));
            var ir = IRBuilder.Build(idl);
            Assert.Equal("pkg/msg/M", ir.RosTypeName);
            Assert.IsType<FieldType.BoundedString>(ir.Fields[0].Type);
            Assert.IsType<FieldType.Array>(ir.Fields[1].Type);
            Assert.Equal(2, Assert.IsType<FieldType.Sequence>(ir.Fields[2].Type).UpperBound);
        }

        [Fact]
        public void PackageInputSplitsAtTheFirstEqualsAndTheLastAt()
        {
            var input = PackageInput.Parse("std_msgs=/tmp/a=b@c/std_msgs@kilted", "--input");
            Assert.Equal("std_msgs", input.Name);
            Assert.Equal("/tmp/a=b@c/std_msgs", input.Directory);
            Assert.Equal("kilted", input.Distro);
            Assert.Throws<FormatException>(() => PackageInput.Parse("std_msgs=/tmp/x", "--input"));
            var e = Assert.Throws<FormatException>(() => PackageInput.Parse("std_msgs=/tmp/x@iron", "--input"));
            Assert.Contains("unknown distro 'iron'", e.Message);
        }

        [Fact]
        public void DistroAllowListRejectsUnknownAndEmptyNames()
        {
            Assert.Equal(new[] { "jazzy", "lyrical" }, DistroAllowList.Parse("jazzy,lyrical", "--distros"));
            Assert.Throws<FormatException>(() => DistroAllowList.Parse("jazzy,,lyrical", "--distros"));
            Assert.Throws<FormatException>(() => DistroAllowList.Parse("foxy", "--distros"));
        }

        [Fact]
        public void FieldChangingTypeAcrossDistributionsIsAMergeError()
        {
            string root = Path.Combine(Path.GetTempPath(), "csharp-ros2-gen-" + Guid.NewGuid().ToString("N"));
            try
            {
                var runs = new List<Pipeline.PackageRun>();
                foreach (var (distro, body) in new[] { ("jazzy", "int32 a\n"), ("kilted", "float64 a\n") })
                {
                    string dir = Path.Combine(root, distro, "fixture_msgs");
                    Directory.CreateDirectory(Path.Combine(dir, "msg"));
                    File.WriteAllText(Path.Combine(dir, "msg", "Changing.msg"), body);
                    runs.Add(new Pipeline.PackageRun(new PackageInput("fixture_msgs", dir, distro)));
                }
                var e = Assert.Throws<GeneratorError>(() => Pipeline.GenerateMulti(runs));
                Assert.Contains("message 'Changing' cannot be merged across distributions: field 'a' changes type", e.Message);
            }
            finally
            {
                if (Directory.Exists(root)) Directory.Delete(root, recursive: true);
            }
        }

        /// <summary>The committed fixture sources are what the generator writes from the committed fixture IDL.</summary>
        [Fact]
        public void CommittedFixturesAreUpToDate()
        {
            string root = RepoRoot();
            string idl = Path.Combine(root, "tests", "CSharpROS2.TestFixtures", "FixtureIDL");
            var allow = new HashSet<string> { "Grow", "BoundedStrings" };
            var runs = new[] { "humble", "jazzy", "kilted", "lyrical" }
                .Select(d => new Pipeline.PackageRun(new PackageInput("fixture_msgs", Path.Combine(idl, "fixture_msgs-" + d), d), allow))
                .ToList();
            var files = Pipeline.GenerateMulti(runs);
            Assert.Equal(2, files.Count);
            foreach (var file in files)
            {
                string committed = File.ReadAllText(Path.Combine(root, "tests", "CSharpROS2.TestFixtures", "Generated", file.RelativePath));
                Assert.Equal(committed, file.Contents);
            }
        }
    }
}
