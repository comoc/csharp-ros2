// Port of swift-ros2 Tests/SwiftROS2DDSTests/DDSEndpointTeardownTests.swift
// Destroying a reader while a writer in another session of the same process keeps delivering to it.
// CycloneDDS delivers a local sample on the writing thread, so the reader's listener runs there while
// another thread destroys the reader. A plain run checks that it neither crashes nor hangs.

using System;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Transport;
using Xunit;
using static CSharpROS2.Tests.Dds.DdsTestSupport;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DDSEndpointTeardownTests
    {
        /// <summary>A std_msgs/String "hi": encapsulation header, length, bytes.</summary>
        private static readonly byte[] Payload = { 0, 1, 0, 0, 3, 0, 0, 0, 0x68, 0x69, 0 };

        [Fact]
        public void DestroyingAReaderWhileALocalWriterDeliversToIt()
        {
            const string topic = "rt/swift_ros2_endpoint_teardown_test";
            var publisher = new DDSClient();
            publisher.CreateSession(82, Multicast);
            var subscriber = new DDSClient();
            subscriber.CreateSession(82, Multicast);
            var writer = publisher.CreateRawWriter(topic, StringType, DefaultQoS, null);

            int stopped = 0;
            var writing = Task.Run(() =>
            {
                while (Volatile.Read(ref stopped) == 0)
                {
                    try
                    {
                        publisher.WriteRawCDR(writer, Payload, 0);
                    }
                    catch (DDSException)
                    {
                    }
                }
            });
            int matchedRounds = 0;
            try
            {
                for (int i = 0; i < 30; i++)
                {
                    using var delivered = new SemaphoreSlim(0);
                    var reader = subscriber.CreateRawReader(topic, StringType, DefaultQoS, null,
                        (_, __) =>
                        {
                            try
                            {
                                delivered.Release();
                            }
                            catch (ObjectDisposedException)
                            {
                            }
                        });
                    // Destroy it while samples are arriving, once the first one did.
                    if (delivered.Wait(TimeSpan.FromSeconds(2))) matchedRounds++;
                    subscriber.DestroyReader(reader);
                }
            }
            finally
            {
                Volatile.Write(ref stopped, 1);
                writing.Wait();
                publisher.DestroyWriter(writer);
                subscriber.DestroySession();
                publisher.DestroySession();
            }
            Assert.True(matchedRounds > 0, "no reader got a sample, so no teardown overlapped a delivery");
        }
    }
}
