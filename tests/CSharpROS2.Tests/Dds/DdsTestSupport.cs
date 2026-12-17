// Test helpers for the real-CycloneDDS tests (Tests/SwiftROS2DDSTests).

using System;
using System.Collections.Generic;
using System.Threading;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    /// <summary>
    /// The tests that drive the real CycloneDDS bridge run one at a time, as XCTest runs them: the bridge
    /// keeps one process-wide domain record that several of them check.
    /// </summary>
    [CollectionDefinition(Name, DisableParallelization = true)]
    public sealed class CycloneDDSCollection
    {
        public const string Name = "CycloneDDS";
    }

    internal static class DdsTestSupport
    {
        internal const string StringType = "std_msgs::msg::dds_::String_";

        /// <summary>
        /// Swift's <c>DDSBridgeQoSConfig()</c>. A parameterless <c>new</c> of the struct skips the optional
        /// arguments and leaves a history depth of 0, which CycloneDDS rejects.
        /// </summary>
        internal static readonly DDSBridgeQoSConfig DefaultQoS =
            new DDSBridgeQoSConfig(DDSBridgeQoSConfig.ReliabilityKind.BestEffort);

        internal static readonly DDSBridgeDiscoveryConfig Multicast =
            new DDSBridgeDiscoveryConfig(DDSBridgeDiscoveryMode.Multicast);

        /// <summary>Runs <paramref name="body"/> on its own thread and waits up to five seconds for it.</summary>
        internal static bool RunDetached(Action body)
        {
            using var done = new ManualResetEventSlim(false);
            var thread = new Thread(() =>
            {
                try
                {
                    body();
                }
                finally
                {
                    done.Set();
                }
            }) { IsBackground = true };
            thread.Start();
            return done.Wait(TimeSpan.FromSeconds(5));
        }
    }

    /// <summary>A thread-safe list of received samples.</summary>
    internal sealed class ReceivedSamples
    {
        private readonly object _lock = new object();
        private readonly List<byte[]> _samples = new List<byte[]>();

        internal void Append(byte[] data)
        {
            lock (_lock) _samples.Add(data);
        }

        internal List<byte[]> All
        {
            get
            {
                lock (_lock) return new List<byte[]>(_samples);
            }
        }
    }

    internal sealed class ForeignWriterHandle : IDDSWriterHandle
    {
        public bool IsActive => false;
    }

    internal sealed class ForeignReaderHandle : IDDSReaderHandle
    {
        public bool IsActive => false;
    }
}
