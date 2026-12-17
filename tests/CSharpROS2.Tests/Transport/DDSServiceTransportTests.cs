// Port of swift-ros2 Tests/SwiftROS2TransportTests/DDSServiceTransportTests.swift
// DDS Service Server / Client end-to-end tests using MockDDSClient.

using System;
using System.Linq;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class DDSServiceTransportTests
    {
        private static async Task<(DDSTransportSession, MockDDSClient)> Open()
        {
            var client = new MockDDSClient();
            var session = new DDSTransportSession(client);
            await session.OpenAsync(TransportConfig.DdsMulticast(0));
            return (session, client);
        }

        private static ITransportClient EchoClient(DDSTransportSession session, string? reqHash = null,
            string? respHash = null) =>
            session.CreateServiceClient("/echo", "std_srvs/srv/Trigger", reqHash, respHash, TransportQoS.SensorData);

        [Fact]
        public async Task ServerEchoesRequest()
        {
            var (session, client) = await Open();
            byte[]? received = null;
            var server = session.CreateServiceServer("/echo", "std_srvs/srv/Trigger", null, null, TransportQoS.SensorData,
                req =>
                {
                    received = req;
                    return Task.FromResult(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xCC });
                });

            var id = new RMWRequestId(Enumerable.Repeat((byte)0xAB, 8).ToArray(), 7);
            var userCDR = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xDE };
            var wire = SampleIdentityPrefix.Encode(id, userCDR);

            client.Deliver("rq/echoRequest", wire, 1000);

            var written = await client.AwaitWriteAsync("rr/echoReply", TimeSpan.FromSeconds(5));
            Assert.NotNull(written);
            Assert.Equal(userCDR, received);

            var (parsedId, parsedBody) = SampleIdentityPrefix.Decode(written!);
            Assert.Equal(id, parsedId);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xCC }, parsedBody);
            server.Close();
        }

        [Fact]
        public async Task ClientWritesPrefixedRequestAndAwaitsReply()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);
            client.MarkPublicationsMatched("rq/echoRequest");

            var userRequest = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xDE };
            var response = svc.CallAsync(userRequest, TimeSpan.FromSeconds(30));

            var bytes = await client.AwaitWriteAsync("rq/echoRequest", TimeSpan.FromSeconds(5));
            Assert.NotNull(bytes);
            // [header (4) | guid (8) | seq (8) | body] — rmw_cyclonedds_cpp's cdds_request_header_t.
            Assert.Equal(4 + 16 + 1, bytes!.Length);
            var (id, parsedReq) = SampleIdentityPrefix.Decode(bytes);
            Assert.Equal(userRequest, parsedReq);
            Assert.Equal(8, id.WriterGuid.Length);
            Assert.Equal(1, id.SequenceNumber);

            var userReply = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xEE };
            client.Deliver("rr/echoReply", SampleIdentityPrefix.Encode(id, userReply), 0);

            Assert.Equal(userReply, await response);
            svc.Close();
        }

        /// <summary>A timeout too large for a timer is treated as "wait forever".</summary>
        [Fact]
        public async Task ClientWithHugeTimeoutDoesNotTrapAndWaitsForDelayedReply()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);
            client.MarkPublicationsMatched("rq/echoRequest");

            var userRequest = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xDE };
            var response = svc.CallAsync(userRequest, TimeSpan.MaxValue);

            var bytes = await client.AwaitWriteAsync("rq/echoRequest", TimeSpan.FromSeconds(5));
            Assert.NotNull(bytes);
            var (id, parsedReq) = SampleIdentityPrefix.Decode(bytes!);
            Assert.Equal(userRequest, parsedReq);

            _ = Task.Run(async () =>
            {
                await Task.Delay(200);
                client.Deliver("rr/echoReply", SampleIdentityPrefix.Encode(id, new byte[] { 0x00, 0x01, 0x00, 0x00, 0xEE }), 0);
            });

            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xEE }, await response);
            svc.Close();
        }

        /// <summary>
        /// C#-only regression: a service client reachable only through its reader callback must survive a GC
        /// (as when every caller is suspended in an await), or its pending reply is dropped and the call
        /// never finishes.
        /// </summary>
        [Fact]
        public async Task ClientSurvivesAGcWhileAwaiting()
        {
            var (client, clientRef, responseRef) = await StartCallHoldingOnlyTheMock();
            var bytes = await client.AwaitWriteAsync("rq/echoRequest", TimeSpan.FromSeconds(5));
            Assert.NotNull(bytes);
            var (id, _) = SampleIdentityPrefix.Decode(bytes!);
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            Assert.True(clientRef.TryGetTarget(out _), "the service client was collected while a call was pending");
            Assert.True(responseRef.TryGetTarget(out var response));
            client.Deliver("rr/echoReply", SampleIdentityPrefix.Encode(id, new byte[] { 0x00, 0x01, 0x00, 0x00, 0xEE }), 0);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xEE }, await response!);
        }

        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
        private static async Task<(MockDDSClient, WeakReference<ITransportClient>, WeakReference<Task<byte[]>>)>
            StartCallHoldingOnlyTheMock()
        {
            // Neither the session nor the service client outlives this frame: only the mock (as the native
            // side would) keeps the reader callback.
            var (session, client) = await Open();
            client.MarkPublicationsMatched("rq/echoRequest");
            var svc = EchoClient(session);
            var response = svc.CallAsync(new byte[] { 0x00, 0x01, 0x00, 0x00, 0xDE }, TimeSpan.MaxValue);
            return (client, new WeakReference<ITransportClient>(svc), new WeakReference<Task<byte[]>>(response));
        }

        [Fact]
        public async Task ClientTimesOut()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);
            client.MarkPublicationsMatched("rq/echoRequest");
            var e = await Assert.ThrowsAsync<TransportException>(() =>
                svc.CallAsync(new byte[] { 0x00, 0x01, 0x00, 0x00 }, TimeSpan.FromMilliseconds(50)));
            Assert.Equal(TransportErrorKind.RequestTimeout, e.Kind);
            svc.Close();
        }

        [Fact]
        public async Task ClientCancellationPropagates()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);
            client.MarkPublicationsMatched("rq/echoRequest");

            using var cts = new CancellationTokenSource();
            var task = svc.CallAsync(new byte[] { 0x00, 0x01, 0x00, 0x00 }, TimeSpan.FromSeconds(60), cts.Token);
            await Task.Delay(50);
            cts.Cancel();
            var e = await Assert.ThrowsAsync<TransportException>(() => task);
            Assert.Equal(TransportErrorKind.RequestCancelled, e.Kind);
            svc.Close();
        }

        /// <summary>waitForService must not return while only the request side has matched.</summary>
        [Fact]
        public async Task WaitForServiceWaitsForBothDirections()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);

            await AssertWaitTimesOut(svc); // nothing matched

            client.MarkPublicationsMatched("rq/echoRequest");
            await AssertWaitTimesOut(svc); // request side only

            client.MarkSubscriptionsMatched("rr/echoReply");
            await svc.WaitForServiceAsync(TimeSpan.FromSeconds(2));
            svc.Close();
        }

        [Fact]
        public async Task WaitForServiceTimesOutWithOnlyTheReplySideMatched()
        {
            var (session, client) = await Open();
            var svc = EchoClient(session);
            client.MarkSubscriptionsMatched("rr/echoReply");
            await AssertWaitTimesOut(svc);
            svc.Close();
        }

        /// <summary>
        /// The request writer and the reply reader carry the same rmw_cyclonedds_cpp <c>clientid</c> (ahead of
        /// the type hash). Two clients get different ids.
        /// </summary>
        [Fact]
        public async Task ClientEndpointsShareAClientIdAheadOfTheTypeHash()
        {
            var (session, client) = await Open();
            var a = EchoClient(session, "RIHS01_aa", "RIHS01_bb");
            var b = EchoClient(session);

            var writers = client.Writers.Where(w => w.Topic == "rq/echoRequest").Select(w => w.UserData!).ToList();
            var readers = client.Readers.Where(r => r.Topic == "rr/echoReply").Select(r => r.UserData!).ToList();
            Assert.Equal(2, writers.Count);
            Assert.Equal(2, readers.Count);

            var pattern = new Regex(@"^clientid=[0-9a-f]{2}(\.[0-9a-f]{1,2}){15};");
            foreach (var ud in writers.Concat(readers)) Assert.Matches(pattern, ud);
            var idA = writers[0].Split(';')[0];
            Assert.Equal($"{idA};typehash=RIHS01_aa;", writers[0]);
            Assert.Equal($"{idA};typehash=RIHS01_bb;", readers[0]);
            var idB = writers[1].Split(';')[0];
            Assert.Equal($"{idB};", writers[1]);
            Assert.Equal($"{idB};", readers[1]);
            Assert.NotEqual(idA, idB);

            // Servers keep the plain type-hash USER_DATA.
            var server = session.CreateServiceServer("/other", "std_srvs/srv/Trigger", "RIHS01_cc", null,
                TransportQoS.SensorData, Task.FromResult);
            Assert.Equal("typehash=RIHS01_cc;", client.Readers.First(r => r.Topic == "rq/otherRequest").UserData);

            a.Close();
            b.Close();
            server.Close();
        }

        [Fact]
        public void ClientServiceIDStringMatchesRmwCycloneDDSFormat()
        {
            var id = new byte[] { 0x01, 0x0f, 0x10, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xab };
            Assert.Equal("01.f.10.ff.0.0.0.0.0.0.0.0.0.0.0.ab", DDSClientServiceID.String(id));
            Assert.Equal(16, DDSClientServiceID.Make().Length);
        }

        private static async Task AssertWaitTimesOut(ITransportClient svc)
        {
            var e = await Assert.ThrowsAsync<TransportException>(() =>
                svc.WaitForServiceAsync(TimeSpan.FromMilliseconds(250)));
            Assert.Equal(TransportErrorKind.RequestTimeout, e.Kind);
        }
    }
}
