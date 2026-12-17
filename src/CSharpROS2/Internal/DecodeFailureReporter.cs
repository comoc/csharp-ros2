// Port of swift-ros2 Sources/SwiftROS2/Internal/DecodeFailureReporter.swift
// Counts and logs the messages a subscription could not decode.

using System;
using System.Diagnostics;

namespace CSharpROS2.Internal
{
    /// <summary>
    /// Counts the messages one subscription failed to decode and logs them, rate-limited. The first
    /// failure is logged right away; after that at most one line per interval, carrying the number of
    /// failures it stands for. The counter always counts every failure. Thread-safe.
    /// </summary>
    internal sealed class DecodeFailureReporter
    {
        /// <summary>The shortest time between two log lines of one subscription.</summary>
        public static readonly TimeSpan DefaultInterval = TimeSpan.FromSeconds(10);

        /// <summary>The default sink: <see cref="Trace"/> (attach a listener to see it).</summary>
        public static readonly Action<string> LogToSystem = line => Trace.TraceError("csharp-ros2: " + line);

        private static readonly Stopwatch s_clock = Stopwatch.StartNew();

        private readonly string _topic;
        private readonly string _typeName;
        private readonly ulong _intervalNs;
        private readonly Func<ulong> _now;
        private readonly Action<string> _emit;

        private readonly object _lock = new object();
        private int _total;
        private int _unreported;
        private ulong? _lastReportNs;

        public DecodeFailureReporter(string topic, string typeName, TimeSpan? interval = null,
            Func<ulong>? now = null, Action<string>? emit = null)
        {
            _topic = topic;
            _typeName = typeName;
            var seconds = Math.Max(0, (interval ?? DefaultInterval).TotalSeconds);
            _intervalNs = (ulong)(seconds * 1_000_000_000);
            _now = now ?? MonotonicNowNs;
            _emit = emit ?? LogToSystem;
        }

        private static ulong MonotonicNowNs() =>
            (ulong)(s_clock.ElapsedTicks * (1_000_000_000.0 / Stopwatch.Frequency));

        /// <summary>The number of messages that failed to decode, including the ones not logged.</summary>
        public int Count
        {
            get { lock (_lock) return _total; }
        }

        /// <summary>Record one decode failure and log it unless one was logged less than the interval ago.</summary>
        public void Record(Exception error)
        {
            var time = _now();
            bool due;
            int failures, totalSoFar;
            lock (_lock)
            {
                _total += 1;
                _unreported += 1;
                due = _lastReportNs == null || unchecked(time - _lastReportNs.Value) >= _intervalNs;
                failures = _unreported;
                totalSoFar = _total;
                if (due)
                {
                    _lastReportNs = time;
                    _unreported = 0;
                }
            }

            if (!due) return;
            var line = $"Dropped a message on {_topic} ({_typeName}) that failed to decode: {error.Message}";
            if (failures > 1)
                line += $" ({failures} failures since the last report, {totalSoFar} in total)";
            _emit(line);
        }
    }
}
