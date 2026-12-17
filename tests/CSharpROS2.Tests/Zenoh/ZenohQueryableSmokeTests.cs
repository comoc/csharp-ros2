// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohQueryableSmokeTests.swift
// Exercises DeclareQueryable + Get against a live Zenoh router. Requires ZENOH_ROUTER.

using System;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Native.Zenoh;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohQueryableSmokeTests
    {
        [ZenohRouterFact]
        public async Task DeclareReplyUndeclare()
        {
            var router = ZenohTestSupport.Router!;
            // The queryable and the get live on two sessions: the get reaches the queryable through the router.
            using var z = new ZenohClient();
            z.Open(router);
            using var asker = new ZenohClient();
            asker.Open(router);

            var queryable = z.DeclareQueryable("swift_srv_smoke/echo", query =>
            {
                try
                {
                    query.Reply(new byte[] { 0x01, 0x02 }, null);
                }
                catch
                {
                }
            });

            // The router learns about the new queryable asynchronously; keep asking until the reply arrives.
            var replied = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            using var cts = new CancellationTokenSource();
            var asking = Task.Run(async () =>
            {
                while (!cts.IsCancellationRequested)
                {
                    asker.Get("swift_srv_smoke/echo", null, null, 1000, reply =>
                    {
                        if (reply.IsSuccess && reply.Sample!.Payload.AsSpan().SequenceEqual(new byte[] { 0x01, 0x02 }))
                            replied.TrySetResult(true);
                    }, () => { });
                    try
                    {
                        await Task.Delay(500, cts.Token);
                    }
                    catch (OperationCanceledException)
                    {
                    }
                }
            });
            var finished = await Task.WhenAny(replied.Task, Task.Delay(TimeSpan.FromSeconds(20)));
            cts.Cancel();
            await asking;
            Assert.True(finished == replied.Task, "no reply within 20 s");
            queryable.Close();
        }
    }
}
