// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohTopicGraphTests.swift
// The wire Zenoh topic graph: the MP liveliness query, the session's own tokens, the
// deadline, single flight and the stalled-query budget.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohTopicGraphTests
    {
        private const string RemoteChatter =
            "@ros2_lv/0/aa11/0/10/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/RIHS01_00/::,7:,:,:,,";

        private const string RemoteMap =
            "@ros2_lv/0/bb22/3/12/MP/%/%gt/map_server/%gt%map/nav_msgs::msg::dds_::OccupancyGrid_/:1:,1:,:,:,,";

        /// <summary>Short limits, so the stalled-query tests take about a second.</summary>
        private static ZenohGraphLimits ShortLimits =>
            new ZenohGraphLimits(TimeSpan.FromMilliseconds(150), TimeSpan.FromMilliseconds(500), 3);

        private static TransportConfig Config(int domainId = 0, Ros2Distro? wireMode = Ros2Distro.Jazzy) =>
            TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId, wireMode, TimeSpan.FromSeconds(1));

        private static async Task<(ZenohTransportSession Session, MockZenohClient Client)> OpenSession(
            MockZenohClient? client = null, int domainId = 0)
        {
            client ??= new MockZenohClient();
            var session = new ZenohTransportSession(client);
            await session.OpenAsync(Config(domainId));
            return (session, client);
        }

        private static ITransportPublisher Publisher(ZenohTransportSession session, string topic = "/gt/chatter",
            TransportQoS? qos = null) =>
            session.CreatePublisher(topic, "std_msgs/msg/String", null, qos ?? TransportQoS.Default, "pub_node", "/gt");

        private static GraphPublisherEndpoint OwnChatter(
            TransportReliability reliability = TransportReliability.Reliable,
            TransportDurability durability = TransportDurability.Volatile) =>
            new GraphPublisherEndpoint("/gt/chatter", "std_msgs/msg/String", reliability, durability, "pub_node", "/gt");

        /// <summary>Asserts that <paramref name="body"/> throws SessionUnhealthy; returns how long it took.</summary>
        private static async Task<TimeSpan> AssertSessionUnhealthy(Func<Task> body)
        {
            var sw = Stopwatch.StartNew();
            var e = await Assert.ThrowsAsync<TransportException>(body);
            Assert.Equal(TransportErrorKind.SessionUnhealthy, e.Kind);
            return sw.Elapsed;
        }

        private static async Task WaitUntil(Func<bool> condition, int timeoutMs = 2000)
        {
            var sw = Stopwatch.StartNew();
            while (!condition() && sw.ElapsedMilliseconds < timeoutMs) await Task.Delay(5);
            Assert.True(condition(), "condition not met in time");
        }

        private static void CloseQuietly(ZenohTransportSession session)
        {
            try
            {
                session.Close();
            }
            catch
            {
            }
        }

        // MARK: - Query and parsing

        [Fact]
        public async Task QueriesTheMPTokensOfTheDomainAndParsesThem()
        {
            var (session, client) = await OpenSession(domainId: 7);
            try
            {
                client.RemoteLivelinessTokens = new List<string>
                {
                    RemoteChatter.Replace("@ros2_lv/0/", "@ros2_lv/7/"),
                    RemoteMap.Replace("@ros2_lv/0/", "@ros2_lv/7/"),
                    // Not publishers, or not parseable: skipped.
                    "@ros2_lv/7/cc/1/2/MS/%/%/n/%chatter/std_msgs::msg::dds_::String_/::,10:,:,:,,",
                    "@ros2_lv/7/cc/1/2/MP/%/%/n/%chatter/std_msgs::msg::dds_::String_/garbage",
                    // Another domain: not matched by the query.
                    RemoteChatter,
                };

                var endpoints = await session.PublisherEndpointsAsync();

                Assert.Equal(new[] { "@ros2_lv/7/*/*/*/MP/**" }, client.LivelinessGets);
                var expected = new HashSet<GraphPublisherEndpoint>
                {
                    new GraphPublisherEndpoint("/chatter", "std_msgs/msg/String", TransportReliability.Reliable,
                        TransportDurability.Volatile, "talker", "/"),
                    new GraphPublisherEndpoint("/gt/map", "nav_msgs/msg/OccupancyGrid", TransportReliability.Reliable,
                        TransportDurability.TransientLocal, "map_server", "/gt"),
                };
                Assert.True(expected.SetEquals(endpoints), string.Join(", ", endpoints));
                Assert.Equal(2, endpoints.Count);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task ThrowingGetMapsToSessionUnhealthy()
        {
            var (session, client) = await OpenSession();
            try
            {
                // The mock fires onFinish before it throws, as the C bridge does.
                client.LivelinessGetShouldThrow = new ZenohException(ZenohErrorKind.InternalError, "boom");
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                client.LivelinessGetShouldThrow = new ZenohException(ZenohErrorKind.SessionDisconnected, "lost");
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.True(session.IsConnected);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task NotConnectedWhenTheClientIsUnhealthyOrTheSessionClosed()
        {
            var (session, client) = await OpenSession();
            client.HealthOverride = false;
            var e = await Assert.ThrowsAsync<TransportException>(() => session.PublisherEndpointsAsync());
            Assert.Equal(TransportErrorKind.NotConnected, e.Kind);
            client.HealthOverride = null;
            session.Close();
            e = await Assert.ThrowsAsync<TransportException>(() => session.PublisherEndpointsAsync());
            Assert.Equal(TransportErrorKind.NotConnected, e.Kind);
            Assert.Empty(client.LivelinessGets);
        }

        [Fact]
        public async Task ConcurrentCallsMakeOneQuery()
        {
            var (session, client) = await OpenSession();
            try
            {
                client.LivelinessGetHolds = true;

                var first = session.PublisherEndpointsAsync();
                var second = session.PublisherEndpointsAsync();
                await WaitUntil(() => client.HeldLivelinessQueries.Count == 1);
                // Give the second call time to arrive while the first query is in flight.
                await Task.Delay(100);
                Assert.Single(client.LivelinessGets);

                var query = client.HeldLivelinessQueries.First();
                query.Reply(new ZenohSample(RemoteChatter, Array.Empty<byte>(), null));
                query.Finish();
                var a = await first;
                var b = await second;
                Assert.Equal(new[] { "/chatter" }, a.Select(x => x.TopicName));
                Assert.Equal(a, b);
                Assert.Single(client.LivelinessGets);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        // MARK: - Own tokens

        [Fact]
        public async Task OwnPublisherIsListedOnceWhetherOrNotTheRouterEchoesIt()
        {
            foreach (var echoes in new[] { true, false })
            {
                var client = new MockZenohClient { LivelinessEchoesOwnTokens = echoes };
                var (session, _) = await OpenSession(client);
                Publisher(session);
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new[] { OwnChatter() }, endpoints);
                session.Close();
            }
        }

        [Fact]
        public async Task ClosedPublisherLeavesTheOwnTokenSet()
        {
            var client = new MockZenohClient { LivelinessEchoesOwnTokens = false };
            var (session, _) = await OpenSession(client);
            try
            {
                var latched = Publisher(session, "/gt/latched",
                    new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal,
                        TransportHistory.KeepLast(1)));
                var plain = Publisher(session);

                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new[] { "/gt/chatter", "/gt/latched" }, endpoints.Select(e => e.TopicName).OrderBy(t => t, StringComparer.Ordinal));
                Assert.Equal(TransportDurability.TransientLocal, endpoints.First(e => e.TopicName == "/gt/latched").Durability);

                latched.Close();
                endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new[] { OwnChatter() }, endpoints);

                plain.Close();
                endpoints = await session.PublisherEndpointsAsync();
                Assert.Empty(endpoints);
                // The token itself was undeclared too.
                Assert.Equal(new[] { 1, 1 }, client.LivelinessHandles.Select(h => h.CloseCount));
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task ClosedActionServerTokensLeaveTheOwnTokenSet()
        {
            var client = new MockZenohClient { LivelinessEchoesOwnTokens = false };
            var (session, _) = await OpenSession(client);
            try
            {
                var server = session.CreateActionServer("/fibonacci", "example_interfaces/action/Fibonacci",
                    new ActionRoleTypeHashes(null, null, null, null, null, null, null, null),
                    TransportQoS.Default,
                    new TransportActionServerHandlers(
                        (_, __) => Task.FromResult((true, 0, 0u)),
                        _ => Task.FromResult(Array.Empty<byte>()),
                        _ => Task.FromResult(new GetResultAck(4, Array.Empty<byte>()))));

                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(
                    new[]
                    {
                        "/fibonacci/_action/feedback example_interfaces/action/Fibonacci_FeedbackMessage volatile",
                        "/fibonacci/_action/status action_msgs/msg/GoalStatusArray transientLocal",
                    },
                    endpoints.OrderBy(e => e.TopicName, StringComparer.Ordinal).Select(e =>
                        $"{e.TopicName} {e.TypeName} {(e.Durability == TransportDurability.Volatile ? "volatile" : "transientLocal")}"));

                server.Close();
                var after = await session.PublisherEndpointsAsync();
                Assert.Empty(after);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        /// <summary>Remote nodes do not see a publisher whose token failed, so neither does the graph.</summary>
        [Fact]
        public async Task PublisherWhoseDeclarationFailedIsNotListed()
        {
            var client = new MockZenohClient { LivelinessEchoesOwnTokens = false };
            var (session, _) = await OpenSession(client);
            try
            {
                client.DeclareLivelinessTokenShouldThrow = new ZenohException(ZenohErrorKind.InternalError, "boom");
                Publisher(session);
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Empty(endpoints);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task OwnTokenSetIsEmptyAfterClose()
        {
            var client = new MockZenohClient { LivelinessEchoesOwnTokens = false };
            var (session, _) = await OpenSession(client);
            Publisher(session);
            session.Close();
            await session.OpenAsync(Config(wireMode: null));
            try
            {
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Empty(endpoints);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        /// <summary>A publisher token declared while the session closes is not listed after a reopen.</summary>
        [Fact]
        public async Task TokenDeclaredWhileClosingIsNotListedAfterReopen()
        {
            var client = new MockZenohClient { LivelinessEchoesOwnTokens = false };
            var (session, _) = await OpenSession(client);
            // Close() runs between the declaration and the token joining the own-token set.
            client.OnDeclareLivelinessToken = keyExpr =>
            {
                if (!keyExpr.Contains("/MP/")) return;
                client.OnDeclareLivelinessToken = null;
                CloseQuietly(session);
            };
            try
            {
                Publisher(session);
            }
            catch
            {
            }
            Assert.Null(client.OnDeclareLivelinessToken);

            await session.OpenAsync(Config(wireMode: null));
            try
            {
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Empty(endpoints);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        // MARK: - Deadline, single flight, stalled budget

        [Fact]
        public async Task UnansweredQueryThrowsAtTheDeadlineAndALateFinalIsHarmless()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.GraphLimits = ShortLimits;
                client.LivelinessGetHolds = true;

                var elapsed = await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.True(elapsed >= TimeSpan.FromMilliseconds(140), elapsed.ToString());
                Assert.True(elapsed < TimeSpan.FromSeconds(1), elapsed.ToString());

                // A reply and the final after the deadline: no second resume, nothing returned.
                await WaitUntil(() => client.HeldLivelinessQueries.Count == 1);
                var query = client.HeldLivelinessQueries.First();
                query.Reply(new ZenohSample(RemoteChatter, Array.Empty<byte>(), null));
                query.Finish();
                query.Finish();

                // The query has its final, so the next call starts a new one.
                client.LivelinessGetHolds = false;
                client.RemoteLivelinessTokens = new List<string> { RemoteChatter };
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new[] { "/chatter" }, endpoints.Select(e => e.TopicName));
                Assert.Equal(2, client.LivelinessGets.Count);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task CallWhileATimedOutQueryIsPendingThrowsAtOnceThenANewQueryStartsAfterTheAbandonTime()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.GraphLimits = ShortLimits;
                client.LivelinessGetHolds = true;

                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                var firstReturned = Stopwatch.StartNew();

                var atOnce = await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.True(atOnce < TimeSpan.FromMilliseconds(100), atOnce.ToString());
                Assert.Single(client.LivelinessGets);

                var rest = ShortLimits.AbandonAfter - firstReturned.Elapsed;
                if (rest > TimeSpan.Zero) await Task.Delay(rest + TimeSpan.FromMilliseconds(10));
                client.LivelinessGetHolds = false;
                client.RemoteLivelinessTokens = new List<string> { RemoteChatter };
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Equal(new[] { "/chatter" }, endpoints.Select(e => e.TopicName));
                Assert.Equal(2, client.LivelinessGets.Count);
                Assert.True(session.IsConnected);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task LateFinalOfAnAbandonedQueryLowersTheCount()
        {
            var (session, client) = await OpenSession();
            try
            {
                session.GraphLimits = new ZenohGraphLimits(TimeSpan.FromMilliseconds(150),
                    TimeSpan.FromMilliseconds(400), 2);
                client.LivelinessGetHolds = true;

                // q1 times out and is abandoned by the call that starts q2.
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                await Task.Delay(450);
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.Equal(2, client.LivelinessGets.Count);

                // q1's final arrives: one abandoned query fewer.
                client.HeldLivelinessQueries[0].Finish();

                // Abandoning q2 now leaves one abandoned query, below the cap of 2: q3 starts.
                await Task.Delay(450);
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.Equal(3, client.LivelinessGets.Count);
                Assert.True(session.IsConnected);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        [Fact]
        public async Task ThirdAbandonedQueryMarksTheSessionGraphStalled()
        {
            var (session, client) = await OpenSession();
            session.GraphLimits = ShortLimits;
            var pub = Publisher(session);
            client.LivelinessGetHolds = true;

            // q1, q2 and q3 each time out; each later call abandons the one before.
            for (int expectedGets = 1; expectedGets <= 3; expectedGets++)
            {
                await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
                Assert.Equal(expectedGets, client.LivelinessGets.Count);
                Assert.True(session.IsConnected);
                await Task.Delay(550);
            }

            // Abandoning q3 reaches the cap: the call throws at once and starts nothing.
            var atOnce = await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
            Assert.True(atOnce < TimeSpan.FromMilliseconds(100), atOnce.ToString());
            Assert.Equal(3, client.LivelinessGets.Count);
            Assert.False(session.IsConnected);

            // Sticky: later calls throw at once, and late finals do not clear the mark.
            await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
            foreach (var query in client.HeldLivelinessQueries) query.Finish();
            await Task.Delay(50);
            Assert.False(session.IsConnected);
            await AssertSessionUnhealthy(() => session.PublisherEndpointsAsync());
            Assert.Equal(3, client.LivelinessGets.Count);

            // Publishing and creating entities keep working on a graph-stalled session.
            pub.Publish(new byte[] { 0, 1, 0, 0 }, 1, 1);
            Assert.Single(client.Puts);
            Publisher(session, "/gt/other");

            // Close() resets the mark.
            session.Close();
            await session.OpenAsync(Config(wireMode: null));
            try
            {
                Assert.True(session.IsConnected);
                client.LivelinessGetHolds = false;
                var endpoints = await session.PublisherEndpointsAsync();
                Assert.Empty(endpoints);
            }
            finally
            {
                CloseQuietly(session);
            }
        }

        /// <summary>Closing the session fails a call that is waiting with NotConnected.</summary>
        [Fact]
        public async Task CloseFailsAWaitingCall()
        {
            var (session, client) = await OpenSession();
            client.LivelinessGetHolds = true;
            var call = session.PublisherEndpointsAsync();
            await WaitUntil(() => client.HeldLivelinessQueries.Count == 1);
            session.Close();
            var e = await Assert.ThrowsAsync<TransportException>(() => call);
            Assert.Equal(TransportErrorKind.NotConnected, e.Kind);
        }
    }
}
