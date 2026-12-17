// Port of swift-ros2 Tests/SwiftROS2TransportTests/ZenohServiceTransportTests.swift

using System;
using System.Text;
using System.Threading.Tasks;
using CSharpROS2.Tests.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class ZenohServiceTransportTests
    {
        private static async Task<(MockZenohClient, ZenohTransportSession)> OpenAsync()
        {
            var zenoh = new MockZenohClient();
            var session = new ZenohTransportSession(zenoh);
            await session.OpenAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"));
            return (zenoh, session);
        }

        [Fact]
        public async Task ServerHandlerInvokedAndReplies()
        {
            var (zenoh, session) = await OpenAsync();
            byte[]? received = null;
            session.CreateServiceServer("/echo", "std_srvs/srv/Trigger", null, null, TransportQoS.SensorData,
                req =>
                {
                    received = req;
                    return Task.FromResult(new byte[] { 0, 1, 0, 0, 0xCC });
                });

            zenoh.DeliverQueryToQueryable("0/echo/std_srvs::srv::dds_::Trigger_", new byte[] { 0, 1, 0, 0, 0xDE }, null);
            await zenoh.AwaitQueryReplyAsync(TimeSpan.FromSeconds(1));

            Assert.Equal(new byte[] { 0, 1, 0, 0, 0xDE }, received);
            Assert.Equal(new byte[] { 0, 1, 0, 0, 0xCC }, zenoh.LastQueryReplyPayload);
        }

        [Fact]
        public async Task ClientGetReturnsReply()
        {
            var (zenoh, session) = await OpenAsync();
            var cli = session.CreateServiceClient("/echo", "std_srvs/srv/Trigger", null, null, TransportQoS.SensorData);
            zenoh.ScriptGetReply(new byte[] { 0, 1, 0, 0, 0xEE }, false);
            var result = await cli.CallAsync(new byte[] { 0, 1, 0, 0, 0xDE }, TimeSpan.FromSeconds(1));
            Assert.Equal(new byte[] { 0, 1, 0, 0, 0xEE }, result);
        }

        [Fact]
        public async Task ClientGetTimeoutSurfacesAsRequestTimeout()
        {
            var (zenoh, session) = await OpenAsync();
            var cli = session.CreateServiceClient("/echo", "std_srvs/srv/Trigger", null, null, TransportQoS.SensorData);
            zenoh.ScriptGetTimeout();
            var e = await Assert.ThrowsAsync<TransportException>(
                () => cli.CallAsync(new byte[] { 0, 1, 0, 0 }, TimeSpan.FromSeconds(1)));
            Assert.Equal(TransportErrorKind.RequestTimeout, e.Kind);
        }

        [Fact]
        public async Task ClientGetErrorReplyMapsToHandlerFailed()
        {
            var (zenoh, session) = await OpenAsync();
            var cli = session.CreateServiceClient("/echo", "std_srvs/srv/Trigger", null, null, TransportQoS.SensorData);
            zenoh.ScriptGetReply(Encoding.UTF8.GetBytes("boom"), true);
            var e = await Assert.ThrowsAsync<TransportException>(
                () => cli.CallAsync(new byte[] { 0, 1, 0, 0 }, TimeSpan.FromSeconds(1)));
            Assert.Equal(TransportErrorKind.ServiceHandlerFailed, e.Kind);
            Assert.Equal("boom", e.Detail);
        }
    }
}
