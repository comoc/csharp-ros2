// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/SleepDurationGuard.swift
// A "no timeout" stand-in such as TimeSpan.MaxValue starts no timeout task: callers treat a
// duration at or above the threshold as "wait forever".

using System;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport.Internal
{
    internal static class SleepDurationGuard
    {
        /// <summary>The largest duration this module sleeps for: 100 years.</summary>
        internal static readonly TimeSpan MaxSafeSleepDuration = TimeSpan.FromDays(365 * 100);

        /// <summary>Whether <paramref name="duration"/> is a real timeout (not "wait forever").</summary>
        internal static bool IsSafeSleepDuration(TimeSpan duration) => duration < MaxSafeSleepDuration;

        /// <summary>
        /// <see cref="Task.Delay(TimeSpan, CancellationToken)"/> for any duration: Task.Delay itself
        /// refuses more than <c>int.MaxValue</c> milliseconds, so longer sleeps run in chunks.
        /// Negative durations return at once.
        /// </summary>
        internal static async Task DelayAsync(TimeSpan duration, CancellationToken cancellationToken = default)
        {
            var maxChunk = TimeSpan.FromMilliseconds(int.MaxValue - 1);
            var remaining = duration;
            while (remaining > TimeSpan.Zero)
            {
                var chunk = remaining > maxChunk ? maxChunk : remaining;
                await Task.Delay(chunk, cancellationToken).ConfigureAwait(false);
                remaining -= chunk;
            }
            cancellationToken.ThrowIfCancellationRequested();
        }
    }
}
