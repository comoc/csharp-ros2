// Port of swift-ros2 Sources/SwiftROS2/Parameters/ParameterStore.swift
// Per-node parameter storage: declare / get / set / list / describe with validation.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using BuiltinInterfaces.Msg;
using RclInterfaces.Msg;

namespace CSharpROS2
{
    internal sealed class ParameterEntry
    {
        public Ros2ParameterValue Value;
        public Ros2ParameterDescriptor Descriptor;

        public ParameterEntry(Ros2ParameterValue value, Ros2ParameterDescriptor descriptor)
        {
            Value = value;
            Descriptor = descriptor;
        }
    }

    /// <summary>
    /// Per-node parameter storage (a Swift actor → every operation runs under one lock, callbacks included,
    /// so they never overlap). Callbacks run on the calling thread.
    /// </summary>
    internal sealed class ParameterStore
    {
        private readonly object _lock = new object();
        private readonly Dictionary<string, ParameterEntry> _entries = new Dictionary<string, ParameterEntry>();
        private bool _servicesStarted;

        // Callback registries, keyed by a monotonic id, in registration order.
        private readonly List<(ulong Id, Action<List<Ros2Parameter>> Fn)> _preSetCallbacks =
            new List<(ulong, Action<List<Ros2Parameter>>)>();
        private readonly List<(ulong Id, Func<IReadOnlyList<Ros2Parameter>, Ros2SetParametersResult> Fn)> _onSetCallbacks =
            new List<(ulong, Func<IReadOnlyList<Ros2Parameter>, Ros2SetParametersResult>)>();
        private readonly List<(ulong Id, Action<IReadOnlyList<Ros2Parameter>> Fn)> _postSetCallbacks =
            new List<(ulong, Action<IReadOnlyList<Ros2Parameter>>)>();
        private ulong _nextCallbackId = 1;

        private Action<ParameterEvent>? _eventEmitter;

        public Ros2ParameterValue Declare(string name, Ros2ParameterValue value, Ros2ParameterDescriptor descriptor)
        {
            lock (_lock)
            {
                if (_entries.ContainsKey(name)) throw Ros2ParameterException.AlreadyDeclared(name);
                // The same rules that gate Set apply at declare time; readOnly is skipped: declare IS the one
                // legal write to a read-only parameter.
                var reason = Validate(name, value, descriptor, allowWriteToReadOnly: true);
                if (reason != null) throw Ros2ParameterException.InvalidValue(name, reason);
                _entries[name] = new ParameterEntry(value, descriptor.Clone());
                EmitNew(new[] { new Ros2Parameter(name, value) });
                return value;
            }
        }

        public void Undeclare(string name)
        {
            lock (_lock)
            {
                if (!_entries.TryGetValue(name, out var removed)) throw Ros2ParameterException.NotDeclared(name);
                _entries.Remove(name);
                EmitDeleted(new[] { new Ros2Parameter(name, removed.Value) });
            }
        }

        public bool Has(string name)
        {
            lock (_lock) return _entries.ContainsKey(name);
        }

        public Ros2Parameter Get(string name)
        {
            lock (_lock)
            {
                if (!_entries.TryGetValue(name, out var e)) throw Ros2ParameterException.NotDeclared(name);
                return new Ros2Parameter(name, e.Value);
            }
        }

        public Ros2ParameterDescriptor Describe(string name)
        {
            lock (_lock)
            {
                if (!_entries.TryGetValue(name, out var e)) throw Ros2ParameterException.NotDeclared(name);
                return e.Descriptor.Clone();
            }
        }

        public Ros2ListParametersResult List(IReadOnlyList<string> prefixes, ulong depth)
        {
            lock (_lock)
            {
                var allNames = _entries.Keys.OrderBy(n => n, StringComparer.Ordinal).ToList();
                List<string> matched;
                if (prefixes.Count == 0)
                {
                    matched = allNames.Where(n => PassesDepth(n, "", depth)).ToList();
                }
                else
                {
                    matched = allNames.Where(name => prefixes.Any(p =>
                        (name == p || name.StartsWith(p + ".", StringComparison.Ordinal)) && PassesDepth(name, p, depth))).ToList();
                }
                return new Ros2ListParametersResult(matched, CollectPrefixes(matched));
            }
        }

        private static bool PassesDepth(string name, string prefix, ulong depth)
        {
            if (depth == 0) return true;
            string suffix;
            if (prefix.Length == 0) suffix = name;
            else if (name == prefix) return true;
            else suffix = name.Substring(prefix.Length + 1); // skip "<prefix>."
            ulong separators = (ulong)suffix.Count(c => c == '.');
            return separators < depth;
        }

        private static List<string> CollectPrefixes(List<string> names)
        {
            var seen = new HashSet<string>();
            foreach (var name in names)
            {
                var parts = name.Split('.').ToList();
                // every proper ancestor (drop the last segment, then the next, ...)
                while (parts.Count > 1)
                {
                    parts.RemoveAt(parts.Count - 1);
                    seen.Add(string.Join(".", parts));
                }
            }
            return seen.OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        public Ros2SetParametersResult Set(Ros2Parameter p)
        {
            var results = SetMany(new[] { p });
            return results.Count > 0 ? results[0] : Ros2SetParametersResult.Failure("no result");
        }

        public IReadOnlyList<Ros2SetParametersResult> SetMany(IReadOnlyList<Ros2Parameter> ps)
        {
            lock (_lock)
            {
                // Pre-set runs once on the full proposed list and may mutate it; the possibly-grown list is
                // what is then iterated, so pre-set injections are not lost.
                var batch = ps.ToList();
                foreach (var cb in _preSetCallbacks.ToList()) cb.Fn(batch);

                // Per-item descriptor validation; failures don't short-circuit the batch.
                var results = Enumerable.Repeat(Ros2SetParametersResult.Success(), batch.Count).ToArray();
                var passingIndices = new List<int>();
                for (int i = 0; i < batch.Count; i++)
                {
                    var p = batch[i];
                    if (!_entries.TryGetValue(p.Name, out var entry))
                    {
                        results[i] = Ros2SetParametersResult.Failure($"parameter '{p.Name}' is not declared");
                        continue;
                    }
                    var reason = Validate(p.Name, p.Value, entry.Descriptor, allowWriteToReadOnly: false);
                    if (reason != null)
                    {
                        results[i] = Ros2SetParametersResult.Failure(reason);
                        continue;
                    }
                    passingIndices.Add(i);
                }

                if (passingIndices.Count == 0) return results;

                // On-set runs once on the items that cleared validation. A veto marks every passing slot as
                // failed and skips the writes.
                var candidates = passingIndices.Select(i => batch[i]).ToList();
                foreach (var cb in _onSetCallbacks.ToList())
                {
                    var r = cb.Fn(candidates);
                    if (!r.Successful)
                    {
                        foreach (var i in passingIndices) results[i] = r;
                        return results;
                    }
                }

                // Apply the writes for every passing item.
                var applied = new List<Ros2Parameter>();
                foreach (var i in passingIndices)
                {
                    var p = batch[i];
                    if (!_entries.TryGetValue(p.Name, out var entry)) continue;
                    entry.Value = p.Value;
                    applied.Add(p);
                }
                if (applied.Count > 0)
                {
                    foreach (var cb in _postSetCallbacks.ToList()) cb.Fn(applied);
                    EmitChanged(applied);
                }
                return results;
            }
        }

        public Ros2SetParametersResult SetAtomically(IReadOnlyList<Ros2Parameter> ps)
        {
            lock (_lock)
            {
                var batch = ps.ToList();
                foreach (var cb in _preSetCallbacks.ToList()) cb.Fn(batch);
                // Validate every item first; any failure aborts the batch with the offending reason.
                foreach (var p in batch)
                {
                    if (!_entries.TryGetValue(p.Name, out var entry))
                        return Ros2SetParametersResult.Failure($"parameter '{p.Name}' is not declared");
                    var reason = Validate(p.Name, p.Value, entry.Descriptor, allowWriteToReadOnly: false);
                    if (reason != null) return Ros2SetParametersResult.Failure(reason);
                }
                // On-set chain: first failure short-circuits the whole batch.
                foreach (var cb in _onSetCallbacks.ToList())
                {
                    var r = cb.Fn(batch);
                    if (!r.Successful) return r;
                }
                // Snapshot for safe rollback (defensive: validation passed for every item).
                var snapshot = _entries.ToDictionary(kv => kv.Key, kv => kv.Value.Value);
                foreach (var p in batch)
                {
                    if (!_entries.TryGetValue(p.Name, out var entry))
                    {
                        foreach (var kv in snapshot)
                            if (_entries.TryGetValue(kv.Key, out var e)) e.Value = kv.Value;
                        return Ros2SetParametersResult.Failure($"parameter '{p.Name}' disappeared mid-batch");
                    }
                    entry.Value = p.Value;
                }
                foreach (var cb in _postSetCallbacks.ToList()) cb.Fn(batch);
                EmitChanged(batch);
                return Ros2SetParametersResult.Success();
            }
        }

        /// <summary>
        /// Null if the value is acceptable, otherwise a human-readable reason. The steps are NOT enforced
        /// (advisory metadata, as in rclcpp).
        /// </summary>
        private static string? Validate(string name, Ros2ParameterValue value, Ros2ParameterDescriptor descriptor,
            bool allowWriteToReadOnly)
        {
            if (descriptor.ReadOnly && !allowWriteToReadOnly) return $"parameter '{name}' is read-only";
            var valueType = value.Type;
            if (!descriptor.DynamicTyping && descriptor.Type != Ros2ParameterType.NotSet && valueType != descriptor.Type
                && valueType != Ros2ParameterType.NotSet)
            {
                return $"parameter '{name}' expects {SwiftCase(descriptor.Type)}, got {SwiftCase(valueType)}";
            }
            if (value.Type == Ros2ParameterType.Integer && descriptor.IntegerRange is ClosedRange<long> ir)
            {
                var v = value.IntegerValue;
                if (v < ir.LowerBound || v > ir.UpperBound)
                    return $"parameter '{name}' value {v} out of range {ir}";
            }
            if (value.Type == Ros2ParameterType.Double && descriptor.FloatingPointRange is ClosedRange<double> fr)
            {
                var v = value.DoubleValue;
                if (v < fr.LowerBound || v > fr.UpperBound)
                    return $"parameter '{name}' value {SwiftDouble(v)} out of range {SwiftDouble(fr.LowerBound)}...{SwiftDouble(fr.UpperBound)}";
            }
            return null;
        }

        /// <summary>The Swift case name (<c>integer</c>, <c>byteArray</c>, …) the reasons spell.</summary>
        private static string SwiftCase(Ros2ParameterType t)
        {
            var s = t.ToString();
            return char.ToLowerInvariant(s[0]) + s.Substring(1);
        }

        private static string SwiftDouble(double v)
        {
            var s = v.ToString("R", CultureInfo.InvariantCulture);
            return s.Contains(".") || s.Contains("E") || s.Contains("N") || s.Contains("I") ? s : s + ".0";
        }

        /// <summary>Non-throwing accessor used by the parameter-service handlers.</summary>
        public (Ros2ParameterValue Value, Ros2ParameterDescriptor Descriptor)? Entry(string name)
        {
            lock (_lock)
            {
                if (!_entries.TryGetValue(name, out var e)) return null;
                return (e.Value, e.Descriptor.Clone());
            }
        }

        /// <summary>One-shot latch: true the first time, false afterwards (until <see cref="ResetServicesStarted"/>).</summary>
        public bool MarkServicesStarted()
        {
            lock (_lock)
            {
                if (_servicesStarted) return false;
                _servicesStarted = true;
                return true;
            }
        }

        /// <summary>Release the latch so a future start can re-claim it (after a failed registration).</summary>
        public void ResetServicesStarted()
        {
            lock (_lock) _servicesStarted = false;
        }

        public Ros2ParameterCallbackHandle RegisterPreSet(Action<List<Ros2Parameter>> cb)
        {
            lock (_lock)
            {
                var id = _nextCallbackId++;
                _preSetCallbacks.Add((id, cb));
                return new Ros2ParameterCallbackHandle(id);
            }
        }

        public Ros2ParameterCallbackHandle RegisterOnSet(Func<IReadOnlyList<Ros2Parameter>, Ros2SetParametersResult> cb)
        {
            lock (_lock)
            {
                var id = _nextCallbackId++;
                _onSetCallbacks.Add((id, cb));
                return new Ros2ParameterCallbackHandle(id);
            }
        }

        public Ros2ParameterCallbackHandle RegisterPostSet(Action<IReadOnlyList<Ros2Parameter>> cb)
        {
            lock (_lock)
            {
                var id = _nextCallbackId++;
                _postSetCallbacks.Add((id, cb));
                return new Ros2ParameterCallbackHandle(id);
            }
        }

        /// <summary>True if a callback with that handle was found and removed. Idempotent.</summary>
        public bool UnregisterCallback(Ros2ParameterCallbackHandle handle)
        {
            lock (_lock)
            {
                int idx = _preSetCallbacks.FindIndex(c => c.Id == handle.Id);
                if (idx >= 0)
                {
                    _preSetCallbacks.RemoveAt(idx);
                    return true;
                }
                idx = _onSetCallbacks.FindIndex(c => c.Id == handle.Id);
                if (idx >= 0)
                {
                    _onSetCallbacks.RemoveAt(idx);
                    return true;
                }
                idx = _postSetCallbacks.FindIndex(c => c.Id == handle.Id);
                if (idx >= 0)
                {
                    _postSetCallbacks.RemoveAt(idx);
                    return true;
                }
                return false;
            }
        }

        public void SetEventEmitter(Action<ParameterEvent>? emitter)
        {
            lock (_lock) _eventEmitter = emitter;
        }

        /// <summary>
        /// Build a <c>ParameterEvent</c> and fan it out via the installed emitter. The node field is filled by
        /// the emitter on the node side. Called with the lock held.
        /// </summary>
        private void Emit(IReadOnlyList<Ros2Parameter>? @new = null, IReadOnlyList<Ros2Parameter>? changed = null,
            IReadOnlyList<Ros2Parameter>? deleted = null)
        {
            var emitter = _eventEmitter;
            if (emitter == null) return;
            @new ??= Array.Empty<Ros2Parameter>();
            changed ??= Array.Empty<Ros2Parameter>();
            deleted ??= Array.Empty<Ros2Parameter>();
            if (@new.Count == 0 && changed.Count == 0 && deleted.Count == 0) return;
            var evt = new ParameterEvent
            {
                Stamp = NowAsTime(),
                Node = "",
                NewParameters = @new.Select(p => p.ToWire()).ToArray(),
                ChangedParameters = changed.Select(p => p.ToWire()).ToArray(),
                DeletedParameters = deleted.Select(p => p.ToWire()).ToArray(),
            };
            emitter(evt);
        }

        private void EmitChanged(IReadOnlyList<Ros2Parameter> ps) => Emit(changed: ps);
        private void EmitNew(IReadOnlyList<Ros2Parameter> ps) => Emit(@new: ps);
        private void EmitDeleted(IReadOnlyList<Ros2Parameter> ps) => Emit(deleted: ps);

        /// <summary>The current time, clamped (rather than overflowing) past 2038 for the int32 <c>sec</c>.</summary>
        private static Time NowAsTime()
        {
            double sec = (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
            double clamped = Math.Min(Math.Max(sec, int.MinValue), int.MaxValue);
            int secInt = (int)clamped;
            double frac = clamped - secInt;
            uint nanos = (uint)Math.Min(Math.Max(frac * 1_000_000_000, 0.0), 999_999_999.0);
            return new Time { Sec = secInt, Nanosec = nanos };
        }
    }
}
