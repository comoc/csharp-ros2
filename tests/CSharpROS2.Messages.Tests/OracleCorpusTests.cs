using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Messages.Tests.Oracle;
using Xunit;

namespace CSharpROS2.Messages.Tests
{
    /// <summary>
    /// The generated C# types must write the exact bytes the Swift generator's types wrote for the same
    /// sample values (OracleCorpus/, dumped by the Swift RosidlOracleCorpus and CommonInterfacesOracleCorpus),
    /// for every schema distribution, and read them back to the same bytes.
    /// </summary>
    public class OracleCorpusTests
    {
        private static readonly string[] Schemas = { "all", "humble", "jazzy", "kilted", "lyrical", "rolling" };

        private sealed class Corpus
        {
            public Corpus(string directory, OracleType[] types, string[] distributions, string rollingStandIn)
            {
                Directory = directory;
                Types = types;
                Distributions = distributions;
                RollingStandIn = rollingStandIn;
            }

            public string Directory { get; }
            public OracleType[] Types { get; }
            public string[] Distributions { get; }
            public string RollingStandIn { get; }

            public IEnumerable<OracleType> For(string schema) =>
                OracleType.For(Types, Distributions, RollingStandIn, schema == "all" ? null : schema);
        }

        private static readonly Dictionary<string, Corpus> Corpora = new Dictionary<string, Corpus>
        {
            ["Rosidl"] = new Corpus("Rosidl", RosidlOracleSamples.Types, RosidlOracleSamples.Distributions, RosidlOracleSamples.RollingStandIn),
            ["CommonInterfaces"] = new Corpus("CommonInterfaces", CommonInterfacesOracleSamples.Types,
                CommonInterfacesOracleSamples.Distributions, CommonInterfacesOracleSamples.RollingStandIn),
        };

        private static string SchemaDirectory(string corpus, string schema) =>
            Path.Combine(AppContext.BaseDirectory, "OracleCorpus", corpus, schema);

        public static IEnumerable<object[]> Cases()
        {
            foreach (var corpus in Corpora)
                foreach (var schema in Schemas)
                    foreach (var type in corpus.Value.For(schema))
                        yield return new object[] { corpus.Key, schema, type.RosName };
        }

        public static IEnumerable<object[]> CorpusSchemas()
        {
            foreach (var corpus in Corpora.Keys)
                foreach (var schema in Schemas)
                    yield return new object[] { corpus, schema };
        }

        private static Ros2Distro? Distro(string schema)
        {
            if (schema == "all") return null;
            Assert.True(Ros2DistroExtensions.TryParse(schema, out var distro), schema);
            return distro;
        }

        private static byte[] Encode(ICdrSerializable value, Ros2Distro? distro)
        {
            var encoder = distro.HasValue ? new CdrEncoder(distro.Value) : new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void EncodesTheSwiftBytesAndReadsThemBack(string corpus, string schema, string rosName)
        {
            var type = Corpora[corpus].Types.Single(t => t.RosName == rosName);
            var distro = Distro(schema);
            byte[] expected = File.ReadAllBytes(Path.Combine(SchemaDirectory(corpus, schema), rosName + ".cdr"));

            byte[] actual = Encode(type.Sample(), distro);
            Assert.Equal(Convert.ToHexString(expected), Convert.ToHexString(actual));

            var decoder = distro.HasValue ? new CdrDecoder(expected, distro.Value) : new CdrDecoder(expected);
            var decoded = type.Create();
            decoded.Decode(decoder);
            Assert.Equal(0, decoder.RemainingBytes);
            Assert.Equal(Convert.ToHexString(expected), Convert.ToHexString(Encode(decoded, distro)));
        }

        /// <summary>The C# types of a schema are exactly the ones the Swift corpus has files for.</summary>
        [Theory]
        [MemberData(nameof(CorpusSchemas))]
        public void CoversEverySwiftSample(string corpus, string schema)
        {
            string root = SchemaDirectory(corpus, schema);
            var files = Directory.GetFiles(root, "*.cdr", SearchOption.AllDirectories)
                .Select(f => Path.GetRelativePath(root, f).Replace('\\', '/'))
                .Select(f => f.Substring(0, f.Length - ".cdr".Length))
                .OrderBy(f => f, StringComparer.Ordinal)
                .ToList();
            var types = Corpora[corpus].For(schema).Select(t => t.RosName).OrderBy(n => n, StringComparer.Ordinal).ToList();
            Assert.Equal(files, types);
        }
    }
}
