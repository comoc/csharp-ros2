// Port of swift-ros2 Tests/SwiftROS2TransportTests/RclTransportSessionServiceTests.swift

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Mocks.RclPolling;

namespace CSharpROS2.Tests.Transport
{
    public class RclTransportSessionServiceTests
    {
        private const string AddTwoInts = "example_interfaces/srv/AddTwoInts";
        private static readonly byte[] RequestId = Enumerable.Range(0, 24).Select(i => (byte)i).ToArray();
        private static readonly byte[] RequestCDR = { 0x00, 0x01, 0x00, 0x00, 0x11, 0x22 };
        private static readonly byte[] ResponseCDR = { 0x00, 0x01, 0x00, 0x00, 0x33, 0x44 };
        private static readonly Func<byte[], Task<byte[]>> EmptyHandler = _ => Task.FromResult(Array.Empty<byte>());

        private static async Task<RclTransportSession> OpenSession(MockRclClient? client = null, bool registerNode = true)
        {
            var s = new RclTransportSession(client ?? new MockRclClient());
            await s.OpenAsync(TransportConfig.Rcl(0));
            if (registerNode) s.RegisterNode("svc_node", "/ios");
            return s;
        }

        private static TransportException AssertTransportError(TransportErrorKind kind, Action action)
        {
            var e = Assert.Throws<TransportException>(action);
            Assert.Equal(kind, e.Kind);
            return e;
        }

        private static async Task AssertTransportErrorAsync(TransportErrorKind kind, Func<Task> action)
        {
            var e = await Assert.ThrowsAsync<TransportException>(action);
            Assert.Equal(kind, e.Kind);
        }

        // MARK: - Service server

        [Fact]
        public async Task CreateServiceServerRequiresNode()
        {
            var s = await OpenSession(registerNode: false);
            AssertTransportError(TransportErrorKind.SubscriberCreationFailed,
                () => s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default, EmptyHandler));
        }

        [Fact]
        public async Task CreateServiceServerRejectsEmptyNameAndType()
        {
            var s = await OpenSession();
            AssertTransportError(TransportErrorKind.InvalidConfiguration,
                () => s.CreateServiceServer("", AddTwoInts, null, null, TransportQoS.Default, EmptyHandler));
            AssertTransportError(TransportErrorKind.InvalidConfiguration,
                () => s.CreateServiceServer("/add_two_ints", "", null, null, TransportQoS.Default, EmptyHandler));
        }

        [Fact]
        public async Task CreateServiceServerAttachesToCurrentNodeAndPassesQoS()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var qos = new TransportQoS(TransportReliability.BestEffort, TransportDurability.TransientLocal,
                TransportHistory.KeepLast(5));
            var server = s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, qos, EmptyHandler);
            Assert.Single(client.ServicesCreated);
            Assert.Equal("/add_two_ints", client.ServicesCreated[0].ServiceName);
            Assert.Equal(AddTwoInts, client.ServicesCreated[0].SrvTypeName);
            Assert.Equal(qos, client.ServicesCreated[0].Qos);
            Assert.Same(client.NodeHandles[0], client.ServicesCreated[0].Node);
            Assert.Equal("/add_two_ints", server.Name);
            Assert.True(server.IsActive);
        }

        [Fact]
        public async Task ServiceServerDispatchesHandlerAndSendsResponse()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var receivedRequests = new List<byte[]>();
            s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default, req =>
            {
                lock (receivedRequests) receivedRequests.Add(req);
                return Task.FromResult(ResponseCDR);
            });
            var service = client.ServicesCreated[0];
            service.Fire(RequestCDR, RequestId);
            var responded = await Eventually(() => service.ResponsesSent.Count == 1);
            Assert.True(responded, "response was not sent within the timeout");
            lock (receivedRequests) Assert.Equal(new[] { RequestCDR }, receivedRequests);
            Assert.Equal(ResponseCDR, service.ResponsesSent[0].Data);
            // The opaque request-id blob must be echoed back unmodified.
            Assert.Equal(RequestId, service.ResponsesSent[0].RequestId);
        }

        [Fact]
        public async Task ServiceServerHandlerThrowsDropsResponse()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var handlerRan = false;
            s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default, _ =>
            {
                handlerRan = true;
                throw TransportException.ServiceHandlerFailed("boom");
            });
            var service = client.ServicesCreated[0];
            service.Fire(RequestCDR, RequestId);
            Assert.True(await Eventually(() => handlerRan));
            // A throwing handler drops the request: give a would-be response time to appear.
            await Task.Delay(100);
            Assert.Empty(service.ResponsesSent);
        }

        [Fact]
        public async Task ServiceServerCloseDestroysExactlyOnce()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var server = s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default, EmptyHandler);
            server.Close();
            server.Close(); // idempotent
            Assert.False(server.IsActive);
            Assert.Single(client.ServicesDestroyed);
            Assert.Equal("/add_two_ints", client.ServicesDestroyed[0].ServiceName);
        }

        [Fact]
        public async Task CreateServiceServerDuringCloseDestroysAndThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            client.OnCreateServiceServer = () =>
            {
                try { s.Close(); } catch { }
            };
            AssertTransportError(TransportErrorKind.NotConnected,
                () => s.CreateServiceServer("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default, EmptyHandler));
            Assert.Single(client.ServicesDestroyed);
        }

        [Fact]
        public async Task CreateServiceServerSurfacesUnsupportedTypeError()
        {
            var client = new MockRclClient
            {
                CreateServiceServerShouldThrow = TransportException.UnsupportedFeature(
                    "service type foo_msgs/srv/Bar has no bundled typesupport in the rcl backend"),
            };
            var s = await OpenSession(client);
            var e = AssertTransportError(TransportErrorKind.UnsupportedFeature,
                () => s.CreateServiceServer("/bar", "foo_msgs/srv/Bar", null, null, TransportQoS.Default, EmptyHandler));
            Assert.Contains("foo_msgs/srv/Bar", e.Detail);
        }

        // MARK: - Service client

        [Fact]
        public async Task CreateServiceClientAttachesToCurrentNodeAndPassesQoS()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile,
                TransportHistory.KeepLast(7));
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, qos);
            Assert.Single(client.ServiceClientsCreated);
            Assert.Equal("/add_two_ints", client.ServiceClientsCreated[0].ServiceName);
            Assert.Equal(AddTwoInts, client.ServiceClientsCreated[0].SrvTypeName);
            Assert.Equal(qos, client.ServiceClientsCreated[0].Qos);
            Assert.Same(client.NodeHandles[0], client.ServiceClientsCreated[0].Node);
            Assert.Equal("/add_two_ints", serviceClient.Name);
            Assert.True(serviceClient.IsActive);
        }

        [Fact]
        public async Task ClientCallCorrelatesInterleavedCalls()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            var reqA = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x0A };
            var reqB = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x0B };
            var respA = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xA0 };
            var respB = new byte[] { 0x00, 0x01, 0x00, 0x00, 0xB0 };

            var resultA = Task.Run(() => serviceClient.CallAsync(reqA, TimeSpan.FromSeconds(5)));
            var resultB = Task.Run(() => serviceClient.CallAsync(reqB, TimeSpan.FromSeconds(5)));

            var box = client.ServiceClientsCreated[0];
            Assert.True(await Eventually(() => box.SentRequests.Count == 2), "both requests should have been sent");
            // Sequence numbers are 1-based send order; map them by payload.
            var sent = box.SentRequests;
            long seqA = sent.FindIndex(r => r.SequenceEqual(reqA)) + 1;
            long seqB = sent.FindIndex(r => r.SequenceEqual(reqB)) + 1;
            // Resolve out of order on purpose.
            box.Fire(seqB, respB);
            box.Fire(seqA, respA);

            Assert.Equal(respA, await resultA);
            Assert.Equal(respB, await resultB);
        }

        [Fact]
        public async Task ClientCallIgnoresUnknownSequenceNumber()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            var result = serviceClient.CallAsync(RequestCDR, TimeSpan.FromSeconds(5));
            var box = client.ServiceClientsCreated[0];
            Assert.True(await Eventually(() => box.SentRequests.Count == 1));
            box.Fire(999, new byte[] { 0xFF }); // dropped silently
            box.Fire(1, ResponseCDR);
            Assert.Equal(ResponseCDR, await result);
        }

        [Fact]
        public async Task ClientCallSendFailureThrows()
        {
            var client = new MockRclClient { SendRequestShouldThrow = TransportException.PublishFailed("rcl_send_request failed") };
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.PublishFailed,
                () => serviceClient.CallAsync(RequestCDR, TimeSpan.FromSeconds(1)));
        }

        [Fact]
        public async Task ClientCallRejectsShortRequest()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.InvalidConfiguration,
                () => serviceClient.CallAsync(new byte[] { 0x00 }, TimeSpan.FromSeconds(1)));
        }

        [Fact]
        public async Task ClientCallTimesOutWithoutResponse()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.RequestTimeout,
                () => serviceClient.CallAsync(RequestCDR, TimeSpan.FromMilliseconds(100)));
        }

        [Fact]
        public async Task CloseDuringPendingCallResumesWithSessionClosed()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            var pendingCall = Task.Run(() => serviceClient.CallAsync(RequestCDR, TimeSpan.FromSeconds(30)));
            var box = client.ServiceClientsCreated[0];
            Assert.True(await Eventually(() => box.SentRequests.Count == 1));
            serviceClient.Close();
            await AssertTransportErrorAsync(TransportErrorKind.SessionClosed, () => pendingCall);
            Assert.Single(client.ServiceClientsDestroyed);
            Assert.False(serviceClient.IsActive);
        }

        /// <summary>
        /// Residual close-vs-call race, driven on the table directly: a RegisterAndSend that starts after
        /// FailAll must complete with SessionClosed without sending. (Swift's CheckedContinuation is a
        /// TaskCompletionSource here.)
        /// </summary>
        [Fact]
        public async Task PendingTableRegisterAfterFailAllResumesWithSessionClosed()
        {
            var table = new RclPendingCallTable();
            table.FailAll(TransportException.SessionClosed());
            var sendRan = false;
            var tcs = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
            var seq = table.RegisterAndSend(tcs, () =>
            {
                sendRan = true;
                return 1;
            });
            Assert.Null(seq); // registerAndSend after failAll must not return a sequence number
            await AssertTransportErrorAsync(TransportErrorKind.SessionClosed, () => tcs.Task);
            Assert.False(sendRan, "send must not run once the table is closed");
            // A late resolve for the never-registered sequence stays a no-op.
            Assert.False(table.Resolve(1, Array.Empty<byte>(), null));
        }

        [Fact]
        public async Task ClientCallAfterCloseThrowsSessionClosed()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            serviceClient.Close();
            await AssertTransportErrorAsync(TransportErrorKind.SessionClosed,
                () => serviceClient.CallAsync(RequestCDR, TimeSpan.FromSeconds(1)));
        }

        [Fact]
        public async Task CreateServiceClientDuringCloseDestroysAndThrows()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            client.OnCreateServiceClient = () =>
            {
                try { s.Close(); } catch { }
            };
            AssertTransportError(TransportErrorKind.NotConnected,
                () => s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default));
            Assert.Single(client.ServiceClientsDestroyed);
        }

        [Fact]
        public async Task WaitForServiceReturnsWhenAvailable()
        {
            var client = new MockRclClient { ServerAvailableValue = true };
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            await serviceClient.WaitForServiceAsync(TimeSpan.FromSeconds(1));
        }

        [Fact]
        public async Task WaitForServiceTimesOutWhenUnavailable()
        {
            var client = new MockRclClient { ServerAvailableValue = false };
            var s = await OpenSession(client);
            var serviceClient = s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            await AssertTransportErrorAsync(TransportErrorKind.RequestTimeout,
                () => serviceClient.WaitForServiceAsync(TimeSpan.FromMilliseconds(150)));
        }

        // MARK: - Session teardown ordering

        [Fact]
        public async Task SessionCloseDestroysServiceEntitiesBeforeSubscribersAndNodes()
        {
            var client = new MockRclClient();
            var s = await OpenSession(client);
            s.CreateSubscriber("/imu", "sensor_msgs/msg/Imu", null, TransportQoS.SensorData, (_, __) => { });
            s.CreateServiceServer("/set_bool", "std_srvs/srv/SetBool", null, null, TransportQoS.Default, EmptyHandler);
            s.CreateServiceClient("/add_two_ints", AddTwoInts, null, null, TransportQoS.Default);
            s.Close();
            Assert.Equal(
                new[] { "client:/add_two_ints", "service:/set_bool", "subscription:/imu", "node:svc_node", "context" },
                client.TeardownEvents);
        }
    }
}
