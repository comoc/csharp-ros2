using System;
using System.Collections.Generic;
using CSharpROS2.Messages;

namespace CSharpROS2.Messages.Tests.Oracle
{
    /// <summary>
    /// One generated type of the oracle corpus (C# counterpart of the Swift <c>OracleType</c>): its ROS name,
    /// the distributions it exists in, its sample value and a factory for a value to decode into.
    /// </summary>
    internal sealed class OracleType
    {
        public OracleType(string rosName, string[] distributions, Func<ICdrSerializable> sample, Func<ICdrSerializable> create)
        {
            RosName = rosName;
            Distributions = new HashSet<string>(distributions);
            Sample = sample;
            Create = create;
        }

        public string RosName { get; }

        public IReadOnlySet<string> Distributions { get; }

        public Func<ICdrSerializable> Sample { get; }

        public Func<ICdrSerializable> Create { get; }

        /// <summary>The types the Swift corpus wrote for <paramref name="distro"/> (null: every type, Jazzy schema).</summary>
        public static IEnumerable<OracleType> For(OracleType[] types, string[] distributions, string rollingStandIn, string? distro)
        {
            if (distro == null) return types;
            string source = distro == "rolling" && Array.IndexOf(distributions, "rolling") < 0 ? rollingStandIn : distro;
            var result = new List<OracleType>();
            foreach (var t in types)
                if (t.Distributions.Contains(source)) result.Add(t);
            return result;
        }
    }
}
