// Port of swift-ros2 Tests/SwiftROS2ZenohTests/ZenohReplyAfterCloseTests.swift
// A reply made after its queryable was closed must throw, not reach the C bridge: undeclaring a
// queryable frees every query it still holds. Requires ZENOH_ROUTER. (Swift skips a test when no
// query reaches the queryable; xUnit 2 cannot skip at run time, so those tests return early.)

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Native.Zenoh;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Zenoh
{
    public class ZenohReplyAfterCloseTests
    {
        private static (ZenohClient Server, ZenohClient Asker) OpenPair()
        {
            var server = new ZenohClient();
            server.Open(ZenohTestSupport.Router!);
            var asker = new ZenohClient();
            asker.Open(ZenohTestSupport.Router!);
            return (server, asker);
        }

        private static void Ask(ZenohClient asker, string keyExpr)
        {
            try
            {
                asker.Get(keyExpr, null, null, 1000, _ => { }, () => { });
            }
            catch
            {
            }
        }

        /// <summary>Declares a queryable whose handler keeps the query without replying, and asks until one is held.</summary>
        private static async Task<(IZenohQueryableHandle Queryable, IZenohQueryHandle Query)?> HoldQuery(
            ZenohClient server, ZenohClient asker, string keyExpr)
        {
            var held = new List<IZenohQueryHandle>();
            var queryable = server.DeclareQueryable(keyExpr, q =>
            {
                lock (held) held.Add(q);
            });
            var arrived = await ZenohTestSupport.Eventually(TimeSpan.FromMilliseconds(200), () =>
            {
                lock (held)
                {
                    if (held.Count > 0) return true;
                }
                Ask(asker, keyExpr);
                return false;
            });
            if (!arrived)
            {
                ZenohTransportSessionTestHelpers.TryIgnore(queryable.Close);
                return null;
            }
            lock (held) return (queryable, held[0]);
        }

        [ZenohRouterFact]
        public async Task ReplyAfterQueryableCloseThrows()
        {
            var (server, asker) = OpenPair();
            using (server)
            using (asker)
            {
                if (!(await HoldQuery(server, asker, "swift_reply_after_close/queryable") is { } held)) return;
                held.Queryable.Close();
                Assert.Throws<ZenohException>(() => held.Query.Reply(new byte[] { 0x01 }, null));
            }
        }

        [ZenohRouterFact]
        public async Task ReplyErrorAfterQueryableCloseThrows()
        {
            var (server, asker) = OpenPair();
            using (server)
            using (asker)
            {
                if (!(await HoldQuery(server, asker, "swift_reply_after_close/queryable_err") is { } held)) return;
                held.Queryable.Close();
                Assert.Throws<ZenohException>(() => held.Query.ReplyError("late"));
            }
        }

        /// <summary>Closing the session closes its queryables first, so a held query is invalid afterwards too.</summary>
        [ZenohRouterFact]
        public async Task ReplyAfterSessionCloseThrows()
        {
            var (server, asker) = OpenPair();
            using (asker)
            {
                if (!(await HoldQuery(server, asker, "swift_reply_after_close/session") is { } held))
                {
                    server.Dispose();
                    return;
                }
                server.Close();
                Assert.Throws<ZenohException>(() => held.Query.Reply(new byte[] { 0x01 }, null));
            }
        }

        /// <summary>A query answered before the close stays consumed, and the close does not touch it again.</summary>
        [ZenohRouterFact]
        public async Task CloseAfterReplyIsClean()
        {
            var (server, asker) = OpenPair();
            using (server)
            using (asker)
            {
                if (!(await HoldQuery(server, asker, "swift_reply_after_close/replied") is { } held)) return;
                held.Query.Reply(new byte[] { 0x01 }, null);
                Assert.Equal(0, ((ZenohQueryable)held.Queryable).OutstandingQueryCount);
                held.Queryable.Close();
                Assert.Throws<ZenohException>(() => held.Query.Reply(new byte[] { 0x02 }, null));
            }
        }

        /// <summary>A handle nobody replied to and nobody holds any more leaves the list; the close still frees it.</summary>
        [ZenohRouterFact]
        public async Task CloseAfterHandleWasReleased()
        {
            var (server, asker) = OpenPair();
            using (server)
            using (asker)
            {
                const string keyExpr = "swift_reply_after_close/released";
                int seen = 0;
                var queryable = (ZenohQueryable)server.DeclareQueryable(keyExpr, _ => Interlocked.Increment(ref seen));
                var arrived = await ZenohTestSupport.Eventually(TimeSpan.FromMilliseconds(200), () =>
                {
                    if (Volatile.Read(ref seen) > 0) return true;
                    Ask(asker, keyExpr);
                    return false;
                });
                if (!arrived) return;
                // Managed handles are collected by the GC rather than released at once (Swift's ARC).
                GC.Collect();
                GC.WaitForPendingFinalizers();
                GC.Collect();
                Assert.Equal(0, queryable.OutstandingQueryCount);
                queryable.Close();
            }
        }

        /// <summary>
        /// The reply and the close run on two threads at once: the reply either goes out or throws, and
        /// nothing is freed under a reply in progress.
        /// </summary>
        [ZenohRouterFact]
        public async Task ReplyRacingQueryableClose()
        {
            var (server, asker) = OpenPair();
            using (server)
            using (asker)
            {
                for (int round = 0; round < 20; round++)
                {
                    if (!(await HoldQuery(server, asker, $"swift_reply_after_close/race/{round}") is { } held)) return;
                    using var start = new ManualResetEventSlim(false);
                    var reply = Task.Run(() =>
                    {
                        start.Wait();
                        try
                        {
                            held.Query.Reply(Enumerable.Repeat((byte)0x5A, 64).ToArray(), new byte[] { 0x01 });
                        }
                        catch
                        {
                        }
                    });
                    var close = Task.Run(() =>
                    {
                        start.Wait();
                        ZenohTransportSessionTestHelpers.TryIgnore(held.Queryable.Close);
                    });
                    start.Set();
                    await Task.WhenAll(reply, close);
                    Assert.Throws<ZenohException>(() => held.Query.Reply(new byte[] { 0x01 }, null));
                }
            }
        }
    }

    internal static class ZenohTransportSessionTestHelpers
    {
        public static void TryIgnore(Action action)
        {
            try
            {
                action();
            }
            catch
            {
            }
        }
    }
}
