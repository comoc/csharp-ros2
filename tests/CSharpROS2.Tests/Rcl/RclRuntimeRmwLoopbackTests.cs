// Port of swift-ros2 Tests/SwiftROS2RCLTests/RclLinuxRuntimeRmwEndToEndTests.swift (at the
// transport-session level), plus same-process loopbacks of topics, services and actions over the
// real rcl stack. rmw_cyclonedds_cpp needs no router. The rmw_zenoh_cpp loopback runs only when
// CSROS2_TEST_ZENOH_ROUTER names a running rmw_zenohd (e.g. tcp/127.0.0.1:7447).

using System;
using System.Collections.Generic;
using System.Text;
using System.Threading.Tasks;
using CSharpROS2.Native.Rcl;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    [Collection(RclNativeCollection.Name)]
    public sealed class RclRuntimeRmwLoopbackTests
    {
        private static readonly TimeSpan Timeout = TimeSpan.FromSeconds(15);

        // Unused by rcl: it derives the hashes from the typesupport.
        private static readonly ActionRoleTypeHashes NoHashes =
            new ActionRoleTypeHashes(null, null, null, null, null, null, null, null);

        /// <summary>std_msgs/String CDR: header, length (incl. NUL), bytes, NUL, padding.</summary>
        private static byte[] StringCdr(string s)
        {
            var b = Encoding.UTF8.GetBytes(s);
            var buf = new List<byte> { 0, 1, 0, 0 };
            buf.AddRange(BitConverter.GetBytes((uint)(b.Length + 1)));
            buf.AddRange(b);
            buf.Add(0);
            while (buf.Count % 4 != 0) buf.Add(0);
            return buf.ToArray();
        }

        /// <summary>
        /// A DDS config must open an rcl-backed context (RMW_IMPLEMENTATION=rmw_cyclonedds_cpp,
        /// selected from the transport type) and publish; the env is restored on close.
        /// </summary>
        [RclLiveFact]
        public async Task TestDdsMulticastOpensRclBackedContextEndToEnd()
        {
            using (new EnvSnapshot("RMW_IMPLEMENTATION"))
            {
                var before = RclTestSupport.Env("RMW_IMPLEMENTATION");
                var session = new RclTransportSession(new RclClient());
                await session.OpenAsync(TransportConfig.DdsMulticast(87));
                try
                {
                    Assert.Equal(TransportType.Rcl, session.TransportType);
                    Assert.Equal("rcl-87", session.SessionId);
                    Assert.Equal("rmw_cyclonedds_cpp", RclTestSupport.Env("RMW_IMPLEMENTATION"));
                    session.RegisterNode("mz5_dds_smoke", "/");
                    var pub = session.CreatePublisher("/mz5_dds_smoke", "std_msgs/msg/String", null, TransportQoS.Default);
                    pub.Publish(StringCdr("mz5"), 0, 0);
                }
                finally
                {
                    session.Close();
                }
                Assert.Equal(before, RclTestSupport.Env("RMW_IMPLEMENTATION"));
            }
        }

        [RclLiveFact]
        public Task TestCycloneDdsTopicServiceActionLoopback() => RunLoopback(TransportConfig.Rcl(82), routeB: true);

        [RclLiveFact]
        public Task TestZenohTopicServiceActionLoopback()
        {
            var router = Environment.GetEnvironmentVariable("CSROS2_TEST_ZENOH_ROUTER");
            if (string.IsNullOrEmpty(router)) return Task.CompletedTask; // needs a running rmw_zenohd
            return RunLoopback(TransportConfig.Zenoh(router!, 83), routeB: false);
        }

        private static async Task RunLoopback(TransportConfig config, bool routeB)
        {
            var session = new RclTransportSession(new RclClient());
            await session.OpenAsync(config);
            try
            {
                session.RegisterNode("csharp_loopback", "/");

                // Topic (bundled type, route a).
                var got = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
                session.CreateSubscriber("/csharp_loopback", "std_msgs/msg/String", null, TransportQoS.Default,
                    (d, _) => got.TrySetResult(d));
                var pub = session.CreatePublisher("/csharp_loopback", "std_msgs/msg/String", null, TransportQoS.Default);
                var sample = StringCdr("hello");
                await PublishUntilReceived(pub, sample, got.Task);
                Assert.Equal(sample, got.Task.Result);
                Assert.True(pub.MatchedSubscriptions);

                if (routeB)
                {
                    // Unbundled type: the raw-CDR writer/reader on the sibling CycloneDDS participant.
                    var gotRaw = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
                    session.CreateSubscriber("/csharp_loopback_raw", "csharp_test_msgs/msg/Blob", "RIHS01_00",
                        TransportQoS.Default, (d, _) => gotRaw.TrySetResult(d));
                    var rawPub = session.CreatePublisher("/csharp_loopback_raw", "csharp_test_msgs/msg/Blob",
                        "RIHS01_00", TransportQoS.Default);
                    await PublishUntilReceived(rawPub, sample, gotRaw.Task);
                    Assert.Equal(sample, gotRaw.Task.Result);
                }

                // Service: example_interfaces/srv/AddTwoInts.
                session.CreateServiceServer("/csharp_add", "example_interfaces/srv/AddTwoInts", null, null,
                    TransportQoS.Default, req =>
                    {
                        var sum = BitConverter.ToInt64(req, 4) + BitConverter.ToInt64(req, 12);
                        var resp = new byte[12];
                        resp[1] = 1;
                        BitConverter.GetBytes(sum).CopyTo(resp, 4);
                        return Task.FromResult(resp);
                    });
                var cli = session.CreateServiceClient("/csharp_add", "example_interfaces/srv/AddTwoInts", null, null,
                    TransportQoS.Default);
                await cli.WaitForServiceAsync(Timeout);
                var request = new byte[20];
                request[1] = 1;
                BitConverter.GetBytes(40L).CopyTo(request, 4);
                BitConverter.GetBytes(2L).CopyTo(request, 12);
                var reply = await cli.CallAsync(request, Timeout);
                Assert.Equal(42L, BitConverter.ToInt64(reply, 4));

                await RunActionLoopback(session);
            }
            finally
            {
                session.Close();
            }
        }

        private static async Task PublishUntilReceived(ITransportPublisher pub, byte[] sample, Task received)
        {
            var deadline = DateTime.UtcNow + Timeout;
            while (!received.IsCompleted && DateTime.UtcNow < deadline)
            {
                pub.Publish(sample, 0, 0);
                await Task.WhenAny(received, Task.Delay(100));
            }
            Assert.True(received.IsCompleted, "no sample received");
        }

        /// <summary>example_interfaces/action/Fibonacci: accept, one feedback, succeed with a result.</summary>
        private static async Task RunActionLoopback(RclTransportSession session)
        {
            // [header | uint32 count | int32 * count]
            var sequence = new byte[] { 0, 1, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 };
            // The umbrella hands OnGetResult's ack a [header | status | result body] frame.
            var resultFrame = new byte[] { 0, 1, 0, 0, 4, 0, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 };
            var result = new TaskCompletionSource<GetResultAck>(TaskCreationOptions.RunContinuationsAsynchronously);
            ITransportActionServer? server = null;
            server = session.CreateActionServer("/csharp_fib", "example_interfaces/action/Fibonacci",
                NoHashes, TransportQoS.Default, new TransportActionServerHandlers(
                    (goalId, goal) =>
                    {
                        _ = Task.Run(async () =>
                        {
                            await Task.Delay(300);
                            server!.PublishStatus(new[] { new ActionStatusEntry(goalId, 1, 0, 2) });
                            server.PublishFeedback(goalId, sequence);
                            await Task.Delay(300);
                            result.TrySetResult(new GetResultAck(4, resultFrame));
                            server.PublishStatus(new[] { new ActionStatusEntry(goalId, 1, 0, 4) });
                        });
                        return Task.FromResult((true, 1, 0u));
                    },
                    cancel => Task.FromResult(new byte[] { 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }),
                    goalId => result.Task));
            var client = session.CreateActionClient("/csharp_fib", "example_interfaces/action/Fibonacci",
                NoHashes, TransportQoS.Default);
            await client.WaitForActionServerAsync(Timeout);

            var goalId = Guid.NewGuid().ToByteArray();
            var goalCdr = new byte[] { 0, 1, 0, 0, 5, 0, 0, 0 };
            var ack = await client.SendGoalAsync(goalId, goalCdr, Timeout);
            Assert.True(ack.Accepted);
            var res = await client.GetResultAsync(goalId, Timeout);
            Assert.Equal(4, res.Status);
            Assert.Equal(resultFrame, res.ResultCDR);
        }
    }
}
