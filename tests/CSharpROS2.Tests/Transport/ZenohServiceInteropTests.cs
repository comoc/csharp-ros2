// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohServiceInteropTests.swift
// The wire Zenoh services and actions as rmw_zenoh_cpp keys, announces and answers them.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohServiceInteropTests
    {
        private const string TriggerServiceHash = "RIHS01_eeff2cd6fa5ad9d27cdf4dec64818317839b62f212a91e6b5304b634b2062c5f";
        private const string TriggerRequestHash = "RIHS01_aaa";

        private static readonly string Qos = new QoSPolicy(
            QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.Volatile,
            QoSPolicy.HistoryPolicyKind.KeepLast, 10).ToKeyExpr();

        /// <summary>
        /// Swift's <c>TransportQoS()</c> (reliable, volatile, keep-last 10). In C#, <c>new TransportQoS()</c>
        /// on the struct is the zeroed default (keep-last 0), so the optional-parameter ctor is called explicitly.
        /// </summary>
        private static readonly TransportQoS DefaultQoS = new TransportQoS(TransportReliability.Reliable);

        private static string[] Split(string token) => token.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries);

        private static async Task<ZenohTransportSession> OpenSession(MockZenohClient mock, Ros2Distro distro = Ros2Distro.Lyrical)
        {
            var session = new ZenohTransportSession(mock);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId: 123, wireMode: distro));
            return session;
        }

        private static ITransportService MakeTriggerServer(ZenohTransportSession session,
            string? serviceTypeHash = TriggerServiceHash, string? node = "swift_node", string name = "/e2e/trigger") =>
            session.CreateServiceServer(name, "std_srvs/srv/Trigger", TriggerRequestHash, "RIHS01_bbb", serviceTypeHash,
                DefaultQoS, node, "/e2e", _ => Task.FromResult(new byte[] { 0, 1, 0, 0, 1 }));

        // MARK: - Service server

        [Fact]
        public async Task ServerKeyAndTokenMatchRmwZenoh()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                MakeTriggerServer(session);

                Assert.Equal(new[] { $"123/e2e/trigger/std_srvs::srv::dds_::Trigger_/{TriggerServiceHash}" },
                    mock.QueryableDeclarations.Select(q => q.Key));
                Assert.Single(mock.DeclaredLivelinessTokens);
                var parts = Split(mock.DeclaredLivelinessTokens[0]);
                Assert.Equal("@ros2_lv", parts[0]);
                Assert.Equal("123", parts[1]);
                Assert.Equal("mock-session-id", parts[2]);
                Assert.Equal("SS", parts[5]);
                Assert.Equal(new[]
                {
                    "%", "%e2e", "swift_node", "%e2e%trigger", "std_srvs::srv::dds_::Trigger_", TriggerServiceHash, Qos,
                }, parts.Skip(6));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task HumbleServerUsesPlaceholderHash()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock, Ros2Distro.Humble);
            try
            {
                MakeTriggerServer(session, serviceTypeHash: null);
                Assert.Equal(new[] { "123/e2e/trigger/std_srvs::srv::dds_::Trigger_/TypeHashNotSupported" },
                    mock.QueryableDeclarations.Select(q => q.Key));
                Assert.EndsWith(
                    $"/SS/%/%e2e/swift_node/%e2e%trigger/std_srvs::srv::dds_::Trigger_/TypeHashNotSupported/{Qos}",
                    mock.DeclaredLivelinessTokens[0]);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerWithoutServiceHashFallsBackToRequestKey()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                MakeTriggerServer(session, serviceTypeHash: null);
                Assert.Equal(new[] { $"123/e2e/trigger/std_srvs::srv::dds_::Trigger_Request_/{TriggerRequestHash}" },
                    mock.QueryableDeclarations.Select(q => q.Key));
                Assert.Contains($"/%e2e%trigger/std_srvs::srv::dds_::Trigger_Request_/{TriggerRequestHash}/",
                    mock.DeclaredLivelinessTokens[0]);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public void FallbackIsLoggedOncePerType()
        {
            var log = new ZenohServiceHashFallbackLog();
            Assert.True(log.ReportOnce("pkg/srv/A"));
            Assert.False(log.ReportOnce("pkg/srv/A"));
            Assert.True(log.ReportOnce("pkg/srv/B"));
        }

        [Fact]
        public void ServiceNamingResolution()
        {
            const string service = "std_srvs::srv::dds_::Trigger_";
            const string request = "std_srvs::srv::dds_::Trigger_Request_";
            Assert.Equal(new ZenohServiceNaming(service, "S", false),
                ZenohServiceNaming.Resolve(Ros2Distro.Jazzy, service, "S", request, "R"));
            Assert.Equal(new ZenohServiceNaming(request, "R", true),
                ZenohServiceNaming.Resolve(Ros2Distro.Jazzy, service, null, request, "R"));
            Assert.Equal(new ZenohServiceNaming(service, null, false),
                ZenohServiceNaming.Resolve(Ros2Distro.Jazzy, service, null, request, null));
            Assert.Equal(new ZenohServiceNaming(service, null, false),
                ZenohServiceNaming.Resolve(Ros2Distro.Humble, service, null, request, "R"));
        }

        [Fact]
        public async Task ServerReplyEchoesRequestSequenceAndGid()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                MakeTriggerServer(session);
                var gid = Enumerable.Range(1, 16).Select(i => (byte)i).ToArray();
                var request = new ZenohWireCodec(Ros2Distro.Lyrical).BuildAttachment(42, 1000, gid);
                mock.DeliverQueryToQueryable(mock.QueryableDeclarations[0].Key, new byte[] { 0, 1, 0, 0 }, request);
                await mock.AwaitQueryReplyAsync(TimeSpan.FromSeconds(1));

                var reply = mock.DeliveredQueries.Last().ReplyAttachment;
                Assert.NotNull(reply);
                Assert.Equal(33, reply!.Length);
                Assert.Equal(request.Take(8), reply.Take(8)); // sequence number
                Assert.Equal(request.Skip(16), reply.Skip(16)); // GID
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerReplyWithoutRequestAttachmentHasNone()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                MakeTriggerServer(session);
                mock.DeliverQueryToQueryable(mock.QueryableDeclarations[0].Key, new byte[] { 0, 1, 0, 0 }, null);
                await mock.AwaitQueryReplyAsync(TimeSpan.FromSeconds(1));
                Assert.NotNull(mock.LastQueryReplyPayload);
                Assert.Null(mock.DeliveredQueries.Last().ReplyAttachment);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ServerCloseDropsToken()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var server = MakeTriggerServer(session);
                server.Close();
                Assert.Equal(new[] { 1 }, mock.LivelinessHandles.Select(h => h.CloseCount));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        // MARK: - Node identity

        [Fact]
        public async Task EntitiesOfOneNodeShareTheNodeId()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                MakeTriggerServer(session, name: "/e2e/a");
                MakeTriggerServer(session, name: "/e2e/b");
                MakeTriggerServer(session, node: "other_node", name: "/e2e/c");

                var ids = mock.DeclaredLivelinessTokens.Select(t =>
                {
                    var parts = Split(t);
                    return (Node: parts[3], Entity: parts[4]);
                }).ToList();
                Assert.Equal(ids[0].Node, ids[1].Node);
                Assert.NotEqual(ids[0].Node, ids[2].Node);
                Assert.Equal(3, ids.Select(i => i.Entity).Distinct().Count());
                Assert.Contains("/SS/%/%e2e/other_node/", mock.DeclaredLivelinessTokens[2]);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public void NodeNamespaceIsNormalized()
        {
            Assert.Equal("/", ZenohNodeIdentity.NormalizedNamespace(null));
            Assert.Equal("/", ZenohNodeIdentity.NormalizedNamespace(""));
            Assert.Equal("/", ZenohNodeIdentity.NormalizedNamespace("/"));
            Assert.Equal("/e2e", ZenohNodeIdentity.NormalizedNamespace("e2e/"));
            Assert.Equal("/a/b", ZenohNodeIdentity.NormalizedNamespace("/a/b"));
        }

        // MARK: - Service client

        [Fact]
        public async Task ClientSendsAttachmentAndDeclaresToken()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var client = session.CreateServiceClient("/e2e/trigger", "std_srvs/srv/Trigger", TriggerRequestHash, null,
                    TriggerServiceHash, DefaultQoS, "swift_node", "/e2e");
                Assert.Contains(
                    $"/SC/%/%e2e/swift_node/%e2e%trigger/std_srvs::srv::dds_::Trigger_/{TriggerServiceHash}/",
                    mock.DeclaredLivelinessTokens[0]);

                mock.ScriptGetReply(new byte[] { 0, 1, 0, 0 }, false);
                mock.ScriptGetReply(new byte[] { 0, 1, 0, 0 }, false);
                await client.CallAsync(new byte[] { 0, 1, 0, 0 }, TimeSpan.FromSeconds(1));
                await client.CallAsync(new byte[] { 0, 1, 0, 0 }, TimeSpan.FromSeconds(1));

                var gets = mock.Gets;
                Assert.Equal(2, gets.Count);
                Assert.Equal(gets[0].Key, gets[1].Key);
                Assert.Equal($"123/e2e/trigger/std_srvs::srv::dds_::Trigger_/{TriggerServiceHash}", gets[0].Key);
                var first = gets[0].Attachment!;
                var second = gets[1].Attachment!;
                Assert.Equal(33, first.Length);
                Assert.Equal(new byte[] { 1, 0, 0, 0, 0, 0, 0, 0 }, first.Take(8));
                Assert.Equal(new byte[] { 2, 0, 0, 0, 0, 0, 0, 0 }, second.Take(8));
                Assert.Equal(first.Skip(16), second.Skip(16));
                // The GID rmw_zenoh_cpp derives from the client's SC token.
                Assert.Equal(ZenohWireCodec.EntityGid(mock.DeclaredLivelinessTokens[0]), first.Skip(17));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ClientsGetDistinctGids()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                for (int i = 0; i < 2; i++)
                {
                    var client = session.CreateServiceClient("/e2e/trigger", "std_srvs/srv/Trigger", null, null, DefaultQoS);
                    mock.ScriptGetReply(new byte[] { 0, 1, 0, 0 }, false);
                    await client.CallAsync(new byte[] { 0, 1, 0, 0 }, TimeSpan.FromSeconds(1));
                }
                var gets = mock.Gets;
                Assert.NotEqual(gets[0].Attachment!.Skip(17).ToArray(), gets[1].Attachment!.Skip(17).ToArray());
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task WaitForServiceQueriesServerTokens()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var client = session.CreateServiceClient("/e2e/trigger", "std_srvs/srv/Trigger", TriggerRequestHash, null,
                    TriggerServiceHash, DefaultQoS, "swift_node", "/e2e");
                var e = await Assert.ThrowsAsync<TransportException>(
                    () => client.WaitForServiceAsync(TimeSpan.FromMilliseconds(250)));
                Assert.Equal(TransportErrorKind.ConnectionTimeout, e.Kind);
                Assert.Equal("@ros2_lv/123/*/*/*/SS/*/*/*/%e2e%trigger/std_srvs::srv::dds_::Trigger_/**",
                    mock.LivelinessGets.First());
                Assert.Empty(mock.Gets); // discovery must not send requests without an attachment

                // An rclpy server on another node of another session.
                mock.RemoteLivelinessTokens = new List<string>
                {
                    "@ros2_lv/123/0a1b/3/12/SS/%/%e2e/host_node/%e2e%trigger/std_srvs::srv::dds_::Trigger_/"
                    + $"{TriggerServiceHash}/::,10:,:,:,,",
                };
                await client.WaitForServiceAsync(TimeSpan.FromSeconds(1));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task WaitForServiceFindsServerOfTheSameSession()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var client = session.CreateServiceClient("/e2e/trigger", "std_srvs/srv/Trigger", TriggerRequestHash, null,
                    TriggerServiceHash, DefaultQoS, "c", "/");
                MakeTriggerServer(session);
                await client.WaitForServiceAsync(TimeSpan.FromSeconds(1));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        // MARK: - Actions

        private static ActionRoleTypeHashes FibonacciHashes() => new ActionRoleTypeHashes(
            "RIHS01_sgreq", null, "RIHS01_cgreq", null, "RIHS01_grreq", null, "RIHS01_fb", "RIHS01_st",
            "RIHS01_sg", "RIHS01_cg", "RIHS01_gr");

        private static ZenohTransportActionServerImpl MakeActionServer(ZenohTransportSession session,
            ActionRoleTypeHashes hashes) =>
            (ZenohTransportActionServerImpl)session.CreateActionServer("/e2e/fibonacci",
                "example_interfaces/action/Fibonacci", hashes, DefaultQoS, "swift_node", "/e2e",
                new TransportActionServerHandlers(
                    (_, _) => Task.FromResult((true, 1, 2u)),
                    _ => Task.FromResult(new byte[] { 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }),
                    _ => Task.FromResult(new GetResultAck(4, new byte[] { 0, 1, 0, 0 }))));

        [Fact]
        public async Task ActionServerKeysAndTokensMatchRmwZenoh()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var server = MakeActionServer(session, FibonacciHashes());
                const string b = "123/e2e/fibonacci/_action";
                Assert.Equal(new[]
                {
                    $"{b}/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_sg",
                    $"{b}/cancel_goal/action_msgs::srv::dds_::CancelGoal_/RIHS01_cg",
                    $"{b}/get_result/example_interfaces::action::dds_::Fibonacci_GetResult_/RIHS01_gr",
                }, mock.QueryableDeclarations.Select(q => q.Key));
                Assert.Equal($"{b}/feedback/example_interfaces::action::dds_::Fibonacci_FeedbackMessage_/RIHS01_fb",
                    server.FeedbackKeyExpr);
                Assert.Equal($"{b}/status/action_msgs::msg::dds_::GoalStatusArray_/RIHS01_st", server.StatusKeyExpr);

                var tails = mock.DeclaredLivelinessTokens.Select(t =>
                {
                    var parts = Split(t);
                    Assert.Equal(new[] { "%", "%e2e", "swift_node" }, parts.Skip(6).Take(3));
                    return string.Join("/", new[] { parts[5] }.Concat(parts.Skip(9)));
                }).ToList();
                var statusQoS = new QoSPolicy(QoSPolicy.ReliabilityKind.Reliable, QoSPolicy.DurabilityKind.TransientLocal,
                    QoSPolicy.HistoryPolicyKind.KeepLast, 1).ToKeyExpr();
                const string m = "%e2e%fibonacci%_action";
                Assert.Equal(new[]
                {
                    $"SS/{m}%send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_sg/{Qos}",
                    $"SS/{m}%cancel_goal/action_msgs::srv::dds_::CancelGoal_/RIHS01_cg/{Qos}",
                    $"SS/{m}%get_result/example_interfaces::action::dds_::Fibonacci_GetResult_/RIHS01_gr/{Qos}",
                    $"MP/{m}%feedback/example_interfaces::action::dds_::Fibonacci_FeedbackMessage_/RIHS01_fb/{Qos}",
                    $"MP/{m}%status/action_msgs::msg::dds_::GoalStatusArray_/RIHS01_st/{statusQoS}",
                }, tails);
                Assert.DoesNotContain(mock.DeclaredLivelinessTokens, t => t.Contains("/SA/") || t.Contains("/CA/"));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task HumbleActionKeysUsePlaceholder()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock, Ros2Distro.Humble);
            try
            {
                var none = new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);
                var server = MakeActionServer(session, none);
                Assert.Equal(
                    "123/e2e/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/TypeHashNotSupported",
                    mock.QueryableDeclarations[0].Key);
                Assert.Equal(
                    "123/e2e/fibonacci/_action/status/action_msgs::msg::dds_::GoalStatusArray_/TypeHashNotSupported",
                    server.StatusKeyExpr);
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ActionWithoutServiceHashesFallsBackToRequestKeys()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var legacy = new ActionRoleTypeHashes("RIHS01_sgreq", null, "RIHS01_cgreq", null, "RIHS01_grreq", null,
                    "RIHS01_fb", "RIHS01_st");
                MakeActionServer(session, legacy);
                Assert.Equal(new[]
                {
                    "123/e2e/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_Request_/RIHS01_sgreq",
                    "123/e2e/fibonacci/_action/cancel_goal/action_msgs::srv::dds_::CancelGoal_Request_/RIHS01_cgreq",
                    "123/e2e/fibonacci/_action/get_result/example_interfaces::action::dds_::Fibonacci_GetResult_Request_/RIHS01_grreq",
                }, mock.QueryableDeclarations.Select(q => q.Key));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ActionServerRepliesEchoAttachments()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var server = MakeActionServer(session, FibonacciHashes());
                var request = new ZenohWireCodec(Ros2Distro.Lyrical).BuildAttachment(9, 5,
                    Enumerable.Repeat((byte)0x42, 16).ToArray());
                var goalFrame = new byte[] { 0, 1, 0, 0 }.Concat(Enumerable.Repeat((byte)0xAA, 16))
                    .Concat(new byte[] { 5, 0, 0, 0 }).ToArray();
                var resultFrame = new byte[] { 0, 1, 0, 0 }.Concat(Enumerable.Repeat((byte)0xAA, 16)).ToArray();
                foreach (var (key, frame) in new[] { (server.SendGoalKeyExpr, goalFrame), (server.GetResultKeyExpr, resultFrame) })
                {
                    var replies = await mock.DeliverQueryAsync(key, frame, request);
                    Assert.Single(replies);
                    var reply = mock.DeliveredQueries.Last().ReplyAttachment;
                    Assert.NotNull(reply);
                    Assert.Equal(request.Take(8), reply!.Take(8));
                    Assert.Equal(request.Skip(16), reply.Skip(16));
                }
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }

        [Fact]
        public async Task ActionClientTokensAttachmentsAndDiscovery()
        {
            var mock = new MockZenohClient();
            var session = await OpenSession(mock);
            try
            {
                var client = session.CreateActionClient("/e2e/fibonacci", "example_interfaces/action/Fibonacci",
                    FibonacciHashes(), DefaultQoS, "swift_client", "/e2e");
                Assert.Equal(new[] { "SC", "SC", "SC", "MS", "MS" }, mock.DeclaredLivelinessTokens.Select(t => Split(t)[5]));

                var e = await Assert.ThrowsAsync<TransportException>(
                    () => client.WaitForActionServerAsync(TimeSpan.FromMilliseconds(250)));
                Assert.Equal(TransportErrorKind.ActionServerUnavailable, e.Kind);
                Assert.Empty(mock.Gets);

                // A server with only send_goal announced is not available yet.
                const string prefix = "@ros2_lv/123/0a1b/3";
                const string m = "%e2e%fibonacci%_action";
                mock.RemoteLivelinessTokens = new List<string>
                {
                    $"{prefix}/10/SS/%/%e2e/host/{m}%send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_sg/q",
                };
                e = await Assert.ThrowsAsync<TransportException>(
                    () => client.WaitForActionServerAsync(TimeSpan.FromMilliseconds(250)));
                Assert.Equal(TransportErrorKind.ActionServerUnavailable, e.Kind);
                mock.RemoteLivelinessTokens = mock.RemoteLivelinessTokens.Concat(new[]
                {
                    $"{prefix}/11/SS/%/%e2e/host/{m}%cancel_goal/action_msgs::srv::dds_::CancelGoal_/RIHS01_cg/q",
                    $"{prefix}/12/SS/%/%e2e/host/{m}%get_result/example_interfaces::action::dds_::Fibonacci_GetResult_/RIHS01_gr/q",
                }).ToList();
                await client.WaitForActionServerAsync(TimeSpan.FromSeconds(1));

                mock.ScriptGetReply(new byte[] { 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }, false);
                await client.SendGoalAsync(Enumerable.Repeat((byte)1, 16).ToArray(),
                    new byte[] { 0, 1, 0, 0, 5, 0, 0, 0 }, TimeSpan.FromSeconds(1));
                var get = mock.Gets.Last();
                Assert.Equal(
                    "123/e2e/fibonacci/_action/send_goal/example_interfaces::action::dds_::Fibonacci_SendGoal_/RIHS01_sg",
                    get.Key);
                Assert.Equal(33, get.Attachment!.Length);
                Assert.Equal(new byte[] { 1, 0, 0, 0, 0, 0, 0, 0 }, get.Attachment.Take(8));
                // Requests carry the GID of the send_goal client (its SC token).
                Assert.Equal(ZenohWireCodec.EntityGid(mock.DeclaredLivelinessTokens[0]), get.Attachment.Skip(17));
            }
            finally
            {
                ZenohTransportSession.TryIgnore(session.Close);
            }
        }
    }
}
