// Port of swift-ros2 Tests/SwiftROS2DDSTests/DomainReconfigureTests.swift
// The bridge applies a domain's discovery config when it creates the domain. Once every session of the
// domain is closed, the next session with a different config re-creates the domain; while sessions are
// open a different config fails. Domains 84, 85, 86, 88, 89 and 90 are used by no other test.

using System;
using System.Threading.Tasks;
using CSharpROS2.Native.Dds;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    [Collection(CycloneDDSCollection.Name)]
    public class DomainReconfigureTests
    {
        private static TransportConfig Config(int domain, string peer, string nic = "") =>
            new TransportConfig(TransportType.Dds, domain, ddsDiscoveryMode: DDSDiscoveryMode.Unicast,
                ddsUnicastPeers: new[] { new DDSPeer(peer, 7400) }, ddsNetworkInterface: nic);

        /// <summary>The XML the bridge applied to the domain it owns for <paramref name="domain"/>, or "".</summary>
        private static string AppliedXml(int domain) => DDSNative.CopyDomainConfigXml(domain) ?? "";

        private static async Task<DDSTransportSession> Open(TransportConfig config)
        {
            var session = new DDSTransportSession(new DDSClient());
            await session.OpenAsync(config);
            return session;
        }

        private static async Task<string> CreationFailure(DDSTransportSession session, TransportConfig config)
        {
            try
            {
                await session.OpenAsync(config);
            }
            catch (DDSException e) when (e.Kind == DDSErrorKind.SessionCreationFailed)
            {
                return e.Detail ?? "";
            }
            try
            {
                session.Close();
            }
            catch (Exception)
            {
            }
            Assert.Fail("expected SessionCreationFailed");
            return "";
        }

        [Fact]
        public async Task ReconnectWithChangedPeersReappliesConfig()
        {
            var a = await Open(Config(84, "192.0.2.10"));
            a.Close();
            var b = await Open(Config(84, "192.0.2.20"));
            try
            {
                var xml = AppliedXml(84);
                Assert.Contains("192.0.2.20", xml);
                Assert.DoesNotContain("192.0.2.10", xml);
            }
            finally
            {
                b.Close();
            }
        }

        [Fact]
        public async Task ReconnectWithChangedInterfaceReappliesConfig()
        {
            // The loopback interface by the name CycloneDDS gives it (on Windows the adapter's friendly name).
            string loopback = OperatingSystem.IsWindows() ? "Loopback Pseudo-Interface 1"
                : OperatingSystem.IsLinux() ? "lo" : "lo0";
            var a = await Open(Config(85, "192.0.2.10"));
            Assert.DoesNotContain("NetworkInterface", AppliedXml(85));
            a.Close();
            var b = await Open(Config(85, "192.0.2.10", loopback));
            try
            {
                Assert.Contains($"<NetworkInterface name=\"{loopback}\"/>", AppliedXml(85));
            }
            finally
            {
                b.Close();
            }
        }

        [Fact]
        public async Task SameConfigSharesTheDomain()
        {
            var a = await Open(Config(86, "192.0.2.10"));
            try
            {
                var before = AppliedXml(86);
                Assert.Contains("192.0.2.10", before);
                var b = await Open(Config(86, "192.0.2.10"));
                try
                {
                    Assert.True(a.IsConnected);
                    Assert.True(b.IsConnected);
                    Assert.Equal(before, AppliedXml(86));
                }
                finally
                {
                    b.Close();
                }
            }
            finally
            {
                a.Close();
            }
        }

        [Fact]
        public async Task ChangedConfigWhileSessionOpenFailsLoudly()
        {
            var a = await Open(Config(86, "192.0.2.10"));
            try
            {
                var b = new DDSTransportSession(new DDSClient());
                var message = await CreationFailure(b, Config(86, "192.0.2.20"));
                Assert.Contains("while", message);
                Assert.Contains("sessions", message);
                Assert.False(b.IsConnected);
                Assert.True(a.IsConnected);
                Assert.Contains("192.0.2.10", AppliedXml(86));
            }
            finally
            {
                a.Close();
            }
        }

        /// <summary>
        /// The bridge keeps one domain record, of the latest session's domain: coming back to a domain with a
        /// different config applies that config instead of finding the stale domain still there.
        /// </summary>
        [Fact]
        public async Task SwitchingDomainsAndBackReappliesConfig()
        {
            (await Open(Config(89, "192.0.2.10"))).Close();
            (await Open(Config(90, "192.0.2.10"))).Close();
            var c = await Open(Config(89, "192.0.2.20"));
            try
            {
                var xml = AppliedXml(89);
                Assert.Contains("192.0.2.20", xml);
                Assert.DoesNotContain("192.0.2.10", xml);
            }
            finally
            {
                c.Close();
            }
        }

        /// <summary>A domain created outside the bridge is shared but never deleted, so its config cannot change.</summary>
        [Fact]
        public async Task ForeignDomainIsNeverDeleted()
        {
            var handle = DDSClient.TestCreateRawDomain(88);
            Assert.True(handle > 0);
            try
            {
                var a = await Open(Config(88, "192.0.2.10"));
                Assert.True(a.IsConnected);
                Assert.Null(DDSNative.CopyDomainConfigXml(88)); // the bridge does not own domain 88
                a.Close();

                var message = await CreationFailure(new DDSTransportSession(new DDSClient()), Config(88, "192.0.2.20"));
                Assert.Contains("owned by another component", message);
            }
            finally
            {
                Assert.Equal(0, DDSClient.TestDeleteRawDomain(handle));
            }
        }
    }
}
