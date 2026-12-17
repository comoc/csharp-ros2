// Port of swift-ros2 Tests/SwiftROS2Tests/TeardownOffCooperativePoolTests.swift
//
// Adapted: Swift checks that the blocking transport closes of ROS2Context.shutdown(), ROS2Node.destroy()
// and ROS2ParameterClient.close() leave its cooperative thread pool free. Here the closes must run on the
// context's TeardownQueue thread, not on a .NET thread-pool thread, so the thread pool stays free while
// they block; the ordering and completion guarantees are checked as in Swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using ExampleInterfaces.Action;
using StdSrvs.Srv;
using Xunit;
using static CSharpROS2.Tests.Api.ApiTestSupport;
using StringMsg = StdMsgs.Msg.String;

namespace CSharpROS2.Tests.Api
{
    public class TeardownQueueTests
    {
        /// <summary>More concurrent teardowns than the thread pool starts with.</summary>
        private static int SaturatingCount => Environment.ProcessorCount + 2;

        private static readonly TransportConfig Config = TransportConfig.Zenoh("tcp/mock:7447");

        private static readonly string[] ParameterClientCloses =
        {
            "client.close /remote/get_parameters",
            "client.close /remote/set_parameters",
            "client.close /remote/set_parameters_atomically",
            "client.close /remote/list_parameters",
            "client.close /remote/describe_parameters",
            "client.close /remote/get_parameter_types",
        };

        // MARK: - The thread pool stays free

        [Fact]
        public void ShutdownsBlockedInCloseLeaveTheThreadPoolFree()
        {
            var count = SaturatingCount;
            var gate = new TeardownGate();
            try
            {
                var contexts = Enumerable.Range(0, count)
                    .Select(_ => MakeContextWithPublisher(gate, new[] { GatedTeardownSession.Step.Publisher })).ToList();
                var finished = new CompletionCounter();
                foreach (var (ctx, _) in contexts)
                {
                    Task.Run(async () =>
                    {
                        await ctx.ShutdownAsync();
                        finished.Increment();
                    });
                }
                Assert.True(gate.WaitForArrivals(count, TimeSpan.FromSeconds(5)),
                    $"only {gate.Arrivals} of {count} shutdowns reached the blocked close");
                AssertThreadPoolRuns();

                gate.Open();
                AssertFinished(finished, count, "not every shutdown returned once its close was released");
                foreach (var (ctx, session) in contexts)
                {
                    Assert.Equal(new[] { "publisher.close /t/a", "unregister n", "session.close" }, session.Log.Events);
                    AssertRanOnTeardownQueue(session, ctx);
                }
            }
            finally
            {
                gate.Open();
            }
        }

        /// <summary>Closing a publisher waits for a matched-subscriptions handler call that is running.</summary>
        [Fact]
        public void DestroysWaitingForAMatchedSubscriptionsHandlerRunOnTheTeardownQueue()
        {
            // The blocked handlers occupy thread-pool threads themselves (see below), so a saturating count would only
            // measure the pool's thread injection; a few contexts are enough to check the wait and the thread.
            const int count = 3;
            var gate = new TeardownGate();
            try
            {
                var setups = new List<(Ros2Node, GatedTeardownSession)>();
                for (int i = 0; i < count; i++)
                {
                    var session = new GatedTeardownSession();
                    var (node, publisher) = BlockingWait(async () =>
                    {
                        var ctx = await Ros2Context.CreateAsync(Config, session);
                        var n = await ctx.CreateNodeAsync("n", "/t", NoParams);
                        return (n, await n.CreatePublisherAsync<StringMsg>("a"));
                    });
                    // The first call reports true; the change to false blocks in the handler.
                    publisher.OnMatchedSubscriptionsChanged(matched =>
                    {
                        if (!matched) gate.Pass();
                    });
                    session.Entities.First().Matched = false;
                    setups.Add((node, session));
                }
                Assert.True(gate.WaitForArrivals(count, TimeSpan.FromSeconds(5)),
                    $"only {gate.Arrivals} of {count} handlers are running");

                var finished = new CompletionCounter();
                foreach (var (node, _) in setups)
                {
                    Task.Run(async () =>
                    {
                        await node.DestroyAsync();
                        finished.Increment();
                    });
                }
                // Give the destroys time to reach the wait for the running handler.
                Thread.Sleep(300);
                // Swift checks here that the cooperative pool still runs. In C# the blocked handler calls themselves
                // hold thread-pool threads (MatchedSubscriptionsMonitor polls from a System.Threading.Timer), so a
                // pool check would measure the handlers, not the destroys. The destroys' wait for the handler is
                // checked to run on the TeardownQueue thread below instead (AssertRanOnTeardownQueue).
                Assert.Equal(0, finished.Count);

                gate.Open();
                AssertFinished(finished, count, "not every destroy returned once the handler returned");
                foreach (var (node, session) in setups)
                {
                    Assert.Equal(new[] { "publisher.close /t/a", "unregister n" }, session.Log.Events);
                    AssertRanOnTeardownQueue(session, node.Context);
                }
            }
            finally
            {
                gate.Open();
            }
        }

        [Fact]
        public void ParameterClientClosesBlockedInCloseLeaveTheThreadPoolFree()
        {
            var count = SaturatingCount;
            var gate = new TeardownGate();
            try
            {
                var setups = new List<(Ros2ParameterClient, GatedTeardownSession, Ros2Context)>();
                for (int i = 0; i < count; i++)
                {
                    var session = new GatedTeardownSession(gate: gate, gated: new[] { GatedTeardownSession.Step.Client });
                    var (ctx, client) = BlockingWait(async () =>
                    {
                        var c = await Ros2Context.CreateAsync(Config, session);
                        var node = await c.CreateNodeAsync("n", "/t", NoParams);
                        return (c, await node.CreateParameterClientAsync("/remote"));
                    });
                    setups.Add((client, session, ctx));
                }

                var finished = new CompletionCounter();
                foreach (var (client, _, _) in setups)
                {
                    Task.Run(async () =>
                    {
                        await client.CloseAsync();
                        finished.Increment();
                    });
                }
                Assert.True(gate.WaitForArrivals(count, TimeSpan.FromSeconds(5)),
                    $"only {gate.Arrivals} of {count} parameter-client closes reached the blocked close");
                AssertThreadPoolRuns();

                gate.Open();
                AssertFinished(finished, count, "not every parameter-client close returned once released");
                foreach (var (_, session, ctx) in setups)
                {
                    Assert.Equal(ParameterClientCloses, session.Log.Events);
                    AssertRanOnTeardownQueue(session, ctx);
                }
            }
            finally
            {
                gate.Open();
            }
        }

        // MARK: - Completion and ordering

        [Fact]
        public void ShutdownReturnsOnlyAfterABlockedCloseHasFinished()
        {
            var gate = new TeardownGate();
            try
            {
                var (ctx, session) = MakeContextWithPublisher(gate, new[] { GatedTeardownSession.Step.Publisher });
                var finished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await ctx.ShutdownAsync();
                    finished.Increment();
                });
                Assert.True(gate.WaitForArrivals(1, TimeSpan.FromSeconds(5)), "shutdown never reached the close");
                AssertStillRunning(finished, "ShutdownAsync() returned while a close was still running");
                Assert.Empty(session.Log.Events);

                gate.Open();
                AssertFinished(finished, 1, "shutdown did not return once its close was released");
                Assert.Equal(new[] { "publisher.close /t/a", "unregister n", "session.close" }, session.Log.Events);
            }
            finally
            {
                gate.Open();
            }
        }

        [Fact]
        public async Task ShutdownClosesEveryEntityThenUnregistersEachNodeThenClosesTheSession()
        {
            var session = new GatedTeardownSession();
            var ctx = await Ros2Context.CreateAsync(Config, session);
            foreach (var name in new[] { "first", "second" })
            {
                var node = await ctx.CreateNodeAsync(name, "/t", NoParams);
                // Created in reverse of the close order, which must not depend on it.
                await node.CreateActionClientAsync(Fibonacci.Descriptor, $"{name}_act_cli");
                await node.CreateActionServerAsync(Fibonacci.Descriptor, $"{name}_act", new AcceptingHandler());
                await node.CreateClientAsync(Trigger.Descriptor, $"{name}_cli");
                await node.CreateServiceAsync(Trigger.Descriptor, $"{name}_srv",
                    (Trigger_Request _) => new Trigger_Response { Success = true, Message = "" });
                await node.CreateSubscriptionAsync<StringMsg>($"{name}_sub");
                await node.CreatePublisherAsync<StringMsg>($"{name}_pub");
            }

            await ctx.ShutdownAsync().WithTimeout();

            Assert.Equal(new[]
            {
                "publisher.close /t/first_pub", "subscriber.close /t/first_sub",
                "service.close /t/first_srv", "client.close /t/first_cli",
                "actionServer.close /t/first_act", "actionClient.close /t/first_act_cli",
                "unregister first",
                "publisher.close /t/second_pub", "subscriber.close /t/second_sub",
                "service.close /t/second_srv", "client.close /t/second_cli",
                "actionServer.close /t/second_act", "actionClient.close /t/second_act_cli",
                "unregister second",
                "session.close",
            }, session.Log.Events);
            AssertRanOnTeardownQueue(session, ctx);
        }

        [Fact]
        public async Task DestroyReturnsAfterItsEntitiesAreClosedAndTheNodeIsUnregistered()
        {
            var session = new GatedTeardownSession();
            var ctx = await Ros2Context.CreateAsync(Config, session);
            var node = await ctx.CreateNodeAsync("n", "/t", NoParams);
            await node.CreateSubscriptionAsync<StringMsg>("b");
            await node.CreatePublisherAsync<StringMsg>("a");

            await node.DestroyAsync().WithTimeout();

            Assert.Equal(new[] { "publisher.close /t/a", "subscriber.close /t/b", "unregister n" }, session.Log.Events);
            Assert.True(session.IsConnected, "destroying a node must not close the session");
            await ctx.ShutdownAsync().WithTimeout();
            Assert.Equal("session.close", session.Log.Events.Last());
        }

        /// <summary>A node's destroy runs after an earlier teardown of the same context, even a stuck one.</summary>
        [Fact]
        public void DestroyWaitsBehindAStuckTeardownOfTheSameContext()
        {
            var gate = new TeardownGate();
            try
            {
                var session = new GatedTeardownSession(gate: gate, gated: new[] { GatedTeardownSession.Step.Service });
                var (stuckNode, otherNode) = BlockingWait(async () =>
                {
                    var ctx = await Ros2Context.CreateAsync(Config, session);
                    var stuck = await ctx.CreateNodeAsync("stuck", "/t", NoParams);
                    await stuck.CreateServiceAsync(Trigger.Descriptor, "srv",
                        (Trigger_Request _) => new Trigger_Response { Success = true, Message = "" });
                    var other = await ctx.CreateNodeAsync("other", "/t", NoParams);
                    await other.CreatePublisherAsync<StringMsg>("pub");
                    return (stuck, other);
                });

                var stuckFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await stuckNode.DestroyAsync();
                    stuckFinished.Increment();
                });
                Assert.True(gate.WaitForArrivals(1, TimeSpan.FromSeconds(5)), "the first destroy never reached the close");
                var otherFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await otherNode.DestroyAsync();
                    otherFinished.Increment();
                });
                AssertStillRunning(otherFinished, "a destroy did not wait for an earlier, stuck teardown of the same context");
                Assert.Empty(session.Log.Events);

                gate.Open();
                AssertFinished(stuckFinished, 1, "the stuck destroy did not return once released");
                AssertFinished(otherFinished, 1, "the queued destroy did not return");
                Assert.Equal(new[] { "service.close /t/srv", "unregister stuck", "publisher.close /t/pub", "unregister other" },
                    session.Log.Events);
            }
            finally
            {
                gate.Open();
            }
        }

        /// <summary>A shutdown takes the context's nodes when it runs, so a node created while it is queued is closed too.</summary>
        [Fact]
        public void ANodeCreatedWhileAShutdownIsQueuedIsClosedByIt()
        {
            var gate = new TeardownGate();
            try
            {
                var session = new GatedTeardownSession(gate: gate, gated: new[] { GatedTeardownSession.Step.Client });
                var (ctx, parameterClient) = BlockingWait(async () =>
                {
                    var c = await Ros2Context.CreateAsync(Config, session);
                    var node = await c.CreateNodeAsync("first", "/t", NoParams);
                    return (c, await node.CreateParameterClientAsync("/remote"));
                });

                // The parameter-client close blocks in its first client close and holds the queue.
                var closeFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await parameterClient.CloseAsync();
                    closeFinished.Increment();
                });
                Assert.True(gate.WaitForArrivals(1, TimeSpan.FromSeconds(5)), "the parameter-client close never reached the close");
                var shutdownFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await ctx.ShutdownAsync();
                    shutdownFinished.Increment();
                });
                // Let the shutdown queue up behind the blocked close, then create a node.
                Thread.Sleep(300);
                BlockingWait(async () =>
                {
                    var late = await ctx.CreateNodeAsync("late", "/t", NoParams);
                    await late.CreatePublisherAsync<StringMsg>("late_pub");
                    return 0;
                });
                Assert.Equal(0, shutdownFinished.Count);

                gate.Open();
                AssertFinished(closeFinished, 1, "the parameter-client close did not return once released");
                AssertFinished(shutdownFinished, 1, "the queued shutdown did not return");
                Assert.Equal(ParameterClientCloses.Concat(new[]
                {
                    "unregister first", "publisher.close /t/late_pub", "unregister late", "session.close",
                }), session.Log.Events);
            }
            finally
            {
                gate.Open();
            }
        }

        /// <summary>Two shutdowns of one context both return only after the first one's closes have finished.</summary>
        [Fact]
        public void ConcurrentShutdownsOfOneContextKeepTheOrder()
        {
            var gate = new TeardownGate();
            try
            {
                var (ctx, session) = MakeContextWithPublisher(gate, new[] { GatedTeardownSession.Step.Publisher });
                var first = new CompletionCounter();
                Task.Run(async () =>
                {
                    await ctx.ShutdownAsync();
                    first.Increment();
                });
                Assert.True(gate.WaitForArrivals(1, TimeSpan.FromSeconds(5)), "the first shutdown never reached the close");
                var second = new CompletionCounter();
                Task.Run(async () =>
                {
                    await ctx.ShutdownAsync();
                    second.Increment();
                });
                AssertStillRunning(second, "the second shutdown returned while the first one's close was still running");

                gate.Open();
                AssertFinished(first, 1, "the first shutdown did not return");
                AssertFinished(second, 1, "the second shutdown did not return");
                Assert.Equal(new[] { "publisher.close /t/a", "unregister n", "session.close", "session.close" }, session.Log.Events);
            }
            finally
            {
                gate.Open();
            }
        }

        [Fact]
        public void AContextBlockedInCloseDoesNotDelayAnotherContextsShutdown()
        {
            var gate = new TeardownGate();
            try
            {
                var (stuck, stuckSession) = MakeContextWithPublisher(gate, new[] { GatedTeardownSession.Step.Publisher });
                var (other, otherSession) = MakeContextWithPublisher(null, Array.Empty<GatedTeardownSession.Step>());

                var stuckFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await stuck.ShutdownAsync();
                    stuckFinished.Increment();
                });
                Assert.True(gate.WaitForArrivals(1, TimeSpan.FromSeconds(5)), "the stuck shutdown never reached the close");

                var otherFinished = new CompletionCounter();
                Task.Run(async () =>
                {
                    await other.ShutdownAsync();
                    otherFinished.Increment();
                });
                Assert.True(otherFinished.WaitFor(1, TimeSpan.FromSeconds(10)),
                    "a context's shutdown waited for another context's blocked close");
                Assert.Equal(new[] { "publisher.close /t/a", "unregister n", "session.close" }, otherSession.Log.Events);
                Assert.Empty(stuckSession.Log.Events);

                gate.Open();
                AssertFinished(stuckFinished, 1, "the stuck shutdown did not return once released");
                Assert.Equal(new[] { "publisher.close /t/a", "unregister n", "session.close" }, stuckSession.Log.Events);
            }
            finally
            {
                gate.Open();
            }
        }

        [Fact]
        public async Task EachContextHasItsOwnTeardownQueue()
        {
            var first = await Ros2Context.CreateAsync(Config, new GatedTeardownSession());
            var second = await Ros2Context.CreateAsync(Config, new GatedTeardownSession());
            Assert.NotSame(first.TeardownQueue, second.TeardownQueue);
            Assert.NotEqual(first.TeardownQueue.Label, second.TeardownQueue.Label);
        }

        /// <summary>The check behind AssertOnQueue (debug only) sees its own queue and only its own queue.</summary>
        [Fact]
        public async Task TeardownQueueKnowsWhetherItRunsTheCaller()
        {
            var queue = new TeardownQueue("test");
            var other = new TeardownQueue("test");
            Assert.False(queue.IsCurrent);

            (bool Own, bool Other, bool Pool)? seen = null;
            await queue.RunAsync(() =>
            {
                seen = (queue.IsCurrent, other.IsCurrent, Thread.CurrentThread.IsThreadPoolThread);
                queue.AssertOnQueue();
            }).WithTimeout();
            Assert.True(seen?.Own, "a block of the queue must see the queue as current");
            Assert.False(seen?.Other, "a block of one queue must not see another queue as current");
            Assert.False(seen?.Pool, "a block of the queue must not run on a thread-pool thread");
        }

        /// <summary>No regression for closes that do not block: shutdown completes at once and closes everything.</summary>
        [Fact]
        public async Task ShutdownOfAContextWhoseClosesDoNotBlockClosesEverything()
        {
            var session = new MockTransportSession();
            session.InstallEchoServiceTransport();
            var ctx = await Ros2Context.CreateAsync(Config, session);
            var node = await ctx.CreateNodeAsync("n", "/t");
            await node.CreatePublisherAsync<StringMsg>("a");
            await node.CreateSubscriptionAsync<StringMsg>("b");

            var started = DateTime.UtcNow;
            await ctx.ShutdownAsync().WithTimeout();

            Assert.True(DateTime.UtcNow - started < TimeSpan.FromSeconds(1), "a non-blocking shutdown took too long");
            Assert.Equal(1, session.ClosedCount);
            Assert.False(ctx.IsConnected);
            Assert.Equal(new[] { "n" }, session.UnregisteredNodes.Select(n => n.Name));
            Assert.All(session.Publishers, p => Assert.False(p.IsActive));
            Assert.All(session.Subscribers, s => Assert.False(s.IsActive));
        }

        /// <summary>A node whose parameter services fail to register is destroyed before CreateNodeAsync rethrows.</summary>
        [Fact]
        public async Task CreateNodeFailureDestroysThePartialNodeBeforeThrowing()
        {
            var session = new GatedTeardownSession();
            session.FailServiceCreation(2);
            var ctx = await Ros2Context.CreateAsync(Config, session);
            await Assert.ThrowsAnyAsync<Exception>(() => ctx.CreateNodeAsync("n", "/t").WithTimeout());
            Assert.Equal(new[] { "service.close /t/n/get_parameters", "service.close /t/n/set_parameters", "unregister n" },
                session.Log.Events);
        }

        [Fact]
        public async Task ParameterClientCloseReturnsAfterEveryClientIsClosed()
        {
            var session = new GatedTeardownSession();
            var ctx = await Ros2Context.CreateAsync(Config, session);
            var node = await ctx.CreateNodeAsync("n", "/t", NoParams);
            var client = await node.CreateParameterClientAsync("/remote");

            await client.CloseAsync().WithTimeout();
            Assert.Equal(ParameterClientCloses, session.Log.Events);

            await client.CloseAsync().WithTimeout();
            Assert.Equal(ParameterClientCloses, session.Log.Events);
        }

        // MARK: - Helpers

        /// <summary>A context on a GatedTeardownSession with node /t/n and publisher /t/a.</summary>
        private static (Ros2Context, GatedTeardownSession) MakeContextWithPublisher(TeardownGate? gate,
            IEnumerable<GatedTeardownSession.Step> gated)
        {
            var session = new GatedTeardownSession(gate: gate, gated: gated);
            var ctx = BlockingWait(async () =>
            {
                var c = await Ros2Context.CreateAsync(Config, session);
                var node = await c.CreateNodeAsync("n", "/t", NoParams);
                await node.CreatePublisherAsync<StringMsg>("a");
                return c;
            });
            return (ctx, session);
        }

        /// <summary>Every teardown step ran on the context's TeardownQueue thread, none on a thread-pool thread.</summary>
        private static void AssertRanOnTeardownQueue(GatedTeardownSession session, Ros2Context ctx)
        {
            List<(string Event, Thread Thread)> threads;
            lock (session.Threads) threads = session.Threads.ToList();
            Assert.NotEmpty(threads);
            foreach (var (e, t) in threads)
            {
                Assert.False(t.IsThreadPoolThread, $"{e} ran on a thread-pool thread");
                Assert.Equal(ctx.TeardownQueue.Label, t.Name);
            }
        }

        /// <summary>Asserts that a new, unrelated thread-pool task runs within 1 s.</summary>
        private static void AssertThreadPoolRuns()
        {
            using var ran = new SemaphoreSlim(0);
            Task.Run(() => ran.Release());
            Assert.True(ran.Wait(TimeSpan.FromSeconds(1)),
                "an unrelated task did not run within 1 s: the thread pool is blocked");
        }

        private static void AssertFinished(CompletionCounter counter, int target, string message) =>
            Assert.True(counter.WaitFor(target, TimeSpan.FromSeconds(10)), $"{message} ({counter.Count} of {target} returned)");

        private static void AssertStillRunning(CompletionCounter counter, string message) =>
            Assert.False(counter.WaitFor(1, TimeSpan.FromMilliseconds(300)), message);

        /// <summary>Runs <paramref name="body"/> on the thread pool and blocks the test thread until it returns.</summary>
        private static T BlockingWait<T>(Func<Task<T>> body)
        {
            var task = Task.Run(body);
            if (!task.Wait(TimeSpan.FromSeconds(10))) throw new TimeoutException("blocking wait timed out");
            return task.GetAwaiter().GetResult();
        }
    }
}
