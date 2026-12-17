// Shared helpers for the umbrella (public API) tests.

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Api
{
    internal static class ApiTestSupport
    {
        /// <summary>The bound on every await that could hang.</summary>
        public static readonly TimeSpan DefaultTimeout = TimeSpan.FromSeconds(10);

        public static readonly TransportConfig Zenoh = TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId: 0);

        public static readonly Ros2NodeOptions NoParams = new Ros2NodeOptions(startParameterServices: false);

        public static Task<Ros2Context> MakeContext(ITransportSession session, Ros2Distro distro = Ros2Distro.Jazzy) =>
            Ros2Context.CreateAsync(Zenoh, session, distro);

        /// <summary>Awaits <paramref name="task"/>, failing after <see cref="DefaultTimeout"/> (or <paramref name="timeout"/>).</summary>
        public static async Task<T> WithTimeout<T>(this Task<T> task, TimeSpan? timeout = null)
        {
            var done = await Task.WhenAny(task, Task.Delay(timeout ?? DefaultTimeout)).ConfigureAwait(false);
            if (done != task) throw new TimeoutException("operation did not complete in time");
            return await task.ConfigureAwait(false);
        }

        public static async Task WithTimeout(this Task task, TimeSpan? timeout = null)
        {
            var done = await Task.WhenAny(task, Task.Delay(timeout ?? DefaultTimeout)).ConfigureAwait(false);
            if (done != task) throw new TimeoutException("operation did not complete in time");
            await task.ConfigureAwait(false);
        }

        /// <summary>Reads up to <paramref name="count"/> elements, bounded by <see cref="DefaultTimeout"/>.</summary>
        public static async Task<List<T>> Take<T>(this IAsyncEnumerable<T> stream, int count, TimeSpan? timeout = null)
        {
            var list = new List<T>();
            using var cts = new CancellationTokenSource(timeout ?? DefaultTimeout);
            try
            {
                await foreach (var item in stream.WithCancellation(cts.Token).ConfigureAwait(false))
                {
                    list.Add(item);
                    if (list.Count >= count) break;
                }
            }
            catch (OperationCanceledException) { }
            return list;
        }

        /// <summary>Polls <paramref name="condition"/> until it holds or the timeout passes.</summary>
        public static async Task<bool> Eventually(Func<bool> condition, TimeSpan? timeout = null)
        {
            var deadline = DateTime.UtcNow + (timeout ?? DefaultTimeout);
            while (DateTime.UtcNow < deadline)
            {
                if (condition()) return true;
                await Task.Delay(5).ConfigureAwait(false);
            }
            return condition();
        }
    }
}
