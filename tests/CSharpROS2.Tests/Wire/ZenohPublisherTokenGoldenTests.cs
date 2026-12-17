// Port of swift-ros2 Tests/SwiftROS2WireTests/ZenohPublisherTokenGoldenTests.swift
// MP liveliness tokens captured from rmw_zenoh_cpp on live hosts, read against what
// `ros2 topic info -v` printed for the same publishers.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Wire
{
    public class ZenohPublisherTokenGoldenTests
    {
        [Fact]
        public void HumbleTokens() => CheckGolden("humble", 7);

        [Fact]
        public void JazzyTokens() => CheckGolden("jazzy", 7);

        [Fact]
        public void LyricalTokens() => CheckGolden("lyrical", 7);

        /// Every token of the fixture is parsed: the `MP` ones must give exactly the `expect` lines,
        /// every other one (services, the node) must be skipped.
        private static void CheckGolden(string distro, int expectedPublishers)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Wire", "Fixtures", $"rmw_zenoh_mp_tokens_{distro}.txt");
            Assert.True(File.Exists(path), path);
            var tokens = new List<string>();
            var expected = new List<ZenohPublisherTokenInfo>();
            var rows = File.ReadAllText(path, Encoding.UTF8).Split('\n')
                .Where(r => r.Length > 0 && !r.StartsWith("#", StringComparison.Ordinal));
            foreach (var row in rows)
            {
                var fields = row.Split('\t');
                switch (fields[0])
                {
                    case "token":
                        tokens.Add(fields[1]);
                        break;
                    case "expect":
                        Assert.Equal(7, fields.Length);
                        expected.Add(new ZenohPublisherTokenInfo(
                            fields[1], fields[2],
                            fields[3] == "reliable" ? QoSPolicy.ReliabilityKind.Reliable : QoSPolicy.ReliabilityKind.BestEffort,
                            fields[4] == "transientLocal" ? QoSPolicy.DurabilityKind.TransientLocal : QoSPolicy.DurabilityKind.Volatile,
                            fields[5], fields[6]));
                        break;
                    default:
                        Assert.Fail($"unexpected fixture row: {row}");
                        break;
                }
            }
            Assert.Equal(expectedPublishers, expected.Count);

            var parsed = tokens.Select(ZenohWireCodec.ParsePublisherToken).Where(i => i != null).Select(i => i!).ToList();
            Assert.Equal(tokens.Count(t => t.Contains("/MP/")), parsed.Count);
            Assert.Equal(
                expected.OrderBy(i => i.TopicName, StringComparer.Ordinal).ToList(),
                parsed.OrderBy(i => i.TopicName, StringComparer.Ordinal).ToList());
        }
    }
}
