// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/ZenohHistoryGate.swift
// Orders a transient-local subscription's history before its live samples.

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport.Internal
{
    /// <summary>
    /// Delivers the samples a transient-local subscription fetches from the publishers' caches before
    /// the live samples it receives meanwhile, without duplicates (identified by the attachment's GID and
    /// sequence number). Thread-safe.
    /// </summary>
    internal sealed class ZenohHistoryGate
    {
        private enum Phase { Fetching, Flushing, Live, Closed }

        /// <summary>Live samples held while the query runs; older ones are dropped beyond this.</summary>
        internal const int MaxHeldLiveSamples = 1000;

        private readonly Action<ZenohSample> _deliver;
        private readonly object _lock = new object();
        private Phase _phase = Phase.Fetching;
        private List<ZenohSample> _history = new List<ZenohSample>();
        private List<ZenohSample> _held = new List<ZenohSample>();

        public ZenohHistoryGate(Action<ZenohSample> deliver) => _deliver = deliver;

        /// <summary>A sample from the live subscription.</summary>
        public void ReceiveLive(ZenohSample sample)
        {
            lock (_lock)
            {
                if (_phase == Phase.Closed) return;
                if (_phase != Phase.Live)
                {
                    _held.Add(sample);
                    if (_held.Count > MaxHeldLiveSamples)
                        _held.RemoveRange(0, _held.Count - MaxHeldLiveSamples);
                    return;
                }
            }
            _deliver(sample);
        }

        /// <summary>A reply to the history query. Replies after <see cref="Finish"/> are dropped.</summary>
        public void ReceiveHistory(ZenohSample sample)
        {
            lock (_lock)
            {
                if (_phase != Phase.Fetching) return;
                _history.Add(sample);
            }
        }

        /// <summary>The history query is over (all replies delivered, timed out, or failed).</summary>
        public void Finish()
        {
            List<ZenohSample> fetched;
            lock (_lock)
            {
                if (_phase != Phase.Fetching) return;
                _phase = Phase.Flushing;
                fetched = Ordered(_history);
                _history = new List<ZenohSample>();
            }

            var seen = new HashSet<(string, long)>();
            foreach (var sample in fetched)
            {
                var id = IdOf(sample);
                if (id != null && !seen.Add(id.Value)) continue;
                _deliver(sample);
            }

            // Live samples keep arriving while the held ones are delivered: drain until none is
            // left, then let them through.
            while (true)
            {
                List<ZenohSample> batch;
                lock (_lock)
                {
                    if (_phase == Phase.Closed) return;
                    if (_held.Count == 0)
                    {
                        _phase = Phase.Live;
                        return;
                    }
                    batch = _held;
                    _held = new List<ZenohSample>();
                }
                foreach (var sample in batch)
                {
                    var id = IdOf(sample);
                    if (id != null && seen.Contains(id.Value)) continue;
                    _deliver(sample);
                }
            }
        }

        /// <summary>Stop delivering: the subscription is closed. History still in flight is dropped.</summary>
        public void Close()
        {
            lock (_lock)
            {
                _phase = Phase.Closed;
                _history = new List<ZenohSample>();
                _held = new List<ZenohSample>();
            }
        }

        private static (string, long)? IdOf(ZenohSample sample)
        {
            if (sample.Attachment == null) return null;
            var fields = ZenohAttachmentFields.Parse(sample.Attachment);
            if (fields == null) return null;
            return (Convert.ToBase64String(fields.Gid), fields.Seq);
        }

        /// <summary>
        /// Oldest first by source timestamp, then sequence number; arrival order when a sample has no
        /// rmw_zenoh attachment to order by.
        /// </summary>
        private static List<ZenohSample> Ordered(List<ZenohSample> samples)
        {
            var keyed = samples.Select(s => (Sample: s, Fields: s.Attachment == null ? null : ZenohAttachmentFields.Parse(s.Attachment)))
                .ToList();
            if (keyed.Any(k => k.Fields == null)) return samples;
            return keyed.Select((k, i) => (k.Sample, k.Fields!, Index: i))
                .OrderBy(t => t.Item2.TsNsec)
                .ThenBy(t => t.Item2.Seq)
                .ThenBy(t => t.Index)
                .Select(t => t.Sample)
                .ToList();
        }
    }
}
