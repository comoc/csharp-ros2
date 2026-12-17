// Test helpers for the native Zenoh tests (Swift: SwiftROS2TestSupport waitUntil / eventually and
// the ZENOH_ROUTER skip guards).

using System;
using System.Diagnostics;
using System.Threading.Tasks;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    /// <summary>A fact that runs only with <c>ZENOH_ROUTER</c> set (e.g. <c>tcp/192.168.1.85:7447</c>).</summary>
    public sealed class ZenohRouterFactAttribute : FactAttribute
    {
        public ZenohRouterFactAttribute()
        {
            if (string.IsNullOrEmpty(ZenohTestSupport.Router))
                Skip = "Set ZENOH_ROUTER to run this test (for example tcp/192.168.1.85:7447)";
        }
    }

    internal static class ZenohTestSupport
    {
        public static string? Router => Environment.GetEnvironmentVariable("ZENOH_ROUTER");

        /// <summary>Polls <paramref name="condition"/> until it holds; fails with <paramref name="message"/> after the timeout.</summary>
        public static async Task WaitUntil(string message, Func<bool> condition, double timeoutSeconds = 10)
        {
            var sw = Stopwatch.StartNew();
            while (sw.Elapsed < TimeSpan.FromSeconds(timeoutSeconds))
            {
                if (condition()) return;
                await Task.Delay(20);
            }
            Assert.True(condition(), message);
        }

        /// <summary>Runs <paramref name="attempt"/> every <paramref name="interval"/> until it returns true or the timeout passes.</summary>
        public static async Task<bool> Eventually(TimeSpan interval, Func<bool> attempt, double timeoutSeconds = 20)
        {
            var sw = Stopwatch.StartNew();
            while (sw.Elapsed < TimeSpan.FromSeconds(timeoutSeconds))
            {
                if (attempt()) return true;
                await Task.Delay(interval);
            }
            return attempt();
        }
    }
}
