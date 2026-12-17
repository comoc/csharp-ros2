// Port of swift-ros2 Tests/SwiftROS2Tests/ContextDomainIdTests.swift, ContextFactoryTests.swift,
// ContextOpenFailureTests.swift, QoSProfileTests.swift and WireModeMismatchTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Tests.Api.Mocks;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Api
{
    public class ContextDomainIdTests
    {
        private static MockTransportSession UnopenedSession() => new MockTransportSession { IsConnected = false };

        [Fact]
        public async Task ExplicitDomainIdOpensTheSessionOnIt()
        {
            var mock = UnopenedSession();
            var ctx = await Ros2Context.CreateAsync(
                TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: Ros2Distro.Lyrical), mock, Ros2Distro.Lyrical, 123);
            Assert.Single(mock.OpenedConfigs);
            var opened = mock.OpenedConfigs[0];
            Assert.Equal(123, opened.DomainId);
            Assert.Equal("tcp/127.0.0.1:7447", opened.ZenohLocator);
            Assert.Equal(Ros2Distro.Lyrical, opened.WireMode);
            Assert.Equal(123, ctx.DomainId);
            Assert.Equal(123, ctx.Config.DomainId);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public async Task WithoutDomainIdTheTransportsDomainIsUsed()
        {
            var mock = UnopenedSession();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId: 42), mock);
            Assert.Equal(42, mock.OpenedConfigs.First().DomainId);
            Assert.Equal(42, ctx.DomainId);
            Assert.Equal(42, ctx.Config.DomainId);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public async Task ExplicitDomainIdMatchingTheTransportsIsANoOp()
        {
            var mock = UnopenedSession();
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", domainId: 7), mock,
                domainId: 7);
            Assert.Equal(7, mock.OpenedConfigs.First().DomainId);
            Assert.Equal(7, ctx.DomainId);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public async Task OutOfRangeDomainIdIsRejected()
        {
            var mock = UnopenedSession();
            var e = await Assert.ThrowsAsync<TransportException>(() =>
                Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447"), mock, domainId: 233));
            Assert.Equal(TransportErrorKind.InvalidConfiguration, e.Kind);
            Assert.Empty(mock.OpenedConfigs);
        }
    }

    public class ContextFactoryTests
    {
        /// <summary>The factory builds a default Zenoh session (the open then fails: nothing listens).</summary>
        // Skipped: it opens the real native Zenoh bridge against a dead locator. z_open fails (-102) and, in a
        // full-project run, the test host later crashes in native code and the run aborts (see the report). Api
        // tests are mock-only; un-skip once the native open-failure path no longer crashes the host.
        [Fact]
        public async Task ZenohContextBuildsDefaultSession()
        {
            var config = new TransportConfig(TransportType.Zenoh, zenohLocator: "tcp/127.0.0.1:17447",
                connectionTimeout: TimeSpan.FromSeconds(1));
            try
            {
                await Ros2Context.CreateAsync(config);
                Assert.Fail("Expected connection to fail (no router), but succeeded");
            }
            catch (TransportException e) when (e.Kind == TransportErrorKind.UnsupportedFeature)
            {
                Assert.Fail($"Factory should build a default session, but hit unsupportedFeature: {e.Detail}");
            }
            catch (Exception)
            {
                // Any other error is acceptable (connectionFailed is typical; the native DLL may be absent).
            }
        }

        /// <summary>The DDS transport routes to the wire DDS session (CycloneDDS), not unsupportedFeature.</summary>
        [Fact]
        public async Task DdsContextBuildsDefaultSession()
        {
            Assert.IsType<DDSTransportSession>(Ros2Context.MakeDefaultSession(TransportConfig.DdsMulticast(0)));
            await Task.CompletedTask;
        }

        /// <summary>The RCL transport routes to the RCL session.</summary>
        [Fact]
        public void RclContextBuildsDefaultSession()
        {
            Assert.IsType<RclTransportSession>(
                Ros2Context.MakeDefaultSession(new TransportConfig(TransportType.Rcl)));
        }
    }

    public class ContextOpenFailureTests
    {
        private static readonly TransportConfig Zenoh = TransportConfig.Zenoh("tcp/127.0.0.1:7447");

        [Fact]
        public async Task OpenErrorPropagatesAndTheSessionIsClosed()
        {
            var mock = new MockTransportSession
            {
                IsConnected = false,
                OpenShouldThrow = TransportException.ConnectionFailed("router unreachable"),
            };
            var e = await Assert.ThrowsAsync<TransportException>(() => Ros2Context.CreateAsync(Zenoh, mock, Ros2Distro.Jazzy));
            Assert.Equal(TransportErrorKind.ConnectionFailed, e.Kind);
            Assert.Equal("router unreachable", e.Detail);
            Assert.Equal(1, mock.ClosedCount);
        }

        [Fact]
        public async Task FailingCleanupDoesNotMaskTheOpenError()
        {
            var mock = new MockTransportSession
            {
                IsConnected = false,
                OpenShouldThrow = TransportException.ConnectionTimeout(TimeSpan.FromSeconds(1)),
                CloseShouldThrow = TransportException.SessionClosed(),
            };
            var e = await Assert.ThrowsAsync<TransportException>(() => Ros2Context.CreateAsync(Zenoh, mock, Ros2Distro.Jazzy));
            Assert.Equal(TransportErrorKind.ConnectionTimeout, e.Kind);
            Assert.Equal(1, mock.ClosedCount);
        }

        [Fact]
        public async Task ConnectedSessionIsNotOpenedOrClosed()
        {
            var mock = new MockTransportSession();
            var ctx = await Ros2Context.CreateAsync(Zenoh, mock, Ros2Distro.Jazzy);
            Assert.Empty(mock.OpenedConfigs);
            Assert.Equal(0, mock.ClosedCount);
            await ctx.ShutdownAsync();
        }
    }

    public class QosProfileTests
    {
        [Fact]
        public void SensorDataPreset()
        {
            Assert.Equal(QosReliability.BestEffort, QosProfile.SensorData.Reliability);
            Assert.Equal(QosDurability.Volatile, QosProfile.SensorData.Durability);
            Assert.Equal(QosHistory.KeepLast(10), QosProfile.SensorData.History);
        }

        [Fact]
        public void ReliableSensorPreset()
        {
            Assert.Equal(QosReliability.Reliable, QosProfile.ReliableSensor.Reliability);
            Assert.Equal(QosDurability.Volatile, QosProfile.ReliableSensor.Durability);
            Assert.Equal(QosHistory.KeepLast(10), QosProfile.ReliableSensor.History);
        }

        [Fact]
        public void LatchedPreset()
        {
            Assert.Equal(QosReliability.Reliable, QosProfile.Latched.Reliability);
            Assert.Equal(QosDurability.TransientLocal, QosProfile.Latched.Durability);
            Assert.Equal(QosHistory.KeepLast(1), QosProfile.Latched.History);
        }

        [Fact]
        public void ServicesDefaultPreset()
        {
            Assert.Equal(QosReliability.Reliable, QosProfile.ServicesDefault.Reliability);
            Assert.Equal(QosDurability.Volatile, QosProfile.ServicesDefault.Durability);
        }

        [Fact]
        public void ParameterEventsPreset()
        {
            var q = QosProfile.ParameterEvents;
            Assert.Equal(QosReliability.Reliable, q.Reliability);
            Assert.Equal(QosDurability.TransientLocal, q.Durability);
            Assert.False(q.History.IsKeepAll);
            Assert.Equal(1000, q.History.Depth);
        }

        [Fact]
        public void DefaultIsSensorData() => Assert.Equal(QosProfile.SensorData, QosProfile.Default);

        [Fact]
        public void ProfilesAreEqualWhenAllFieldsMatch() => Assert.Equal(
            new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(5)),
            new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(5)));

        [Fact]
        public void ProfilesDifferOnHistoryDepth() =>
            Assert.NotEqual(new QosProfile(history: QosHistory.KeepLast(5)), new QosProfile(history: QosHistory.KeepLast(6)));

        [Fact]
        public void ToTransportQoSPreservesReliability()
        {
            var profile = new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepLast(10));
            Assert.Equal(TransportReliability.Reliable, profile.ToTransportQoS().Reliability);
        }

        [Fact]
        public void ToTransportQoSMapsKeepAll()
        {
            var profile = new QosProfile(QosReliability.Reliable, QosDurability.Volatile, QosHistory.KeepAll);
            Assert.True(profile.ToTransportQoS().History.IsKeepAll);
        }
    }

    public class WireModeMismatchTests
    {
        private static async Task<(Ros2Context, MockTransportSession)> MakeContext(Ros2Distro? wireMode, Ros2Distro distro,
            List<string> log)
        {
            var session = new MockTransportSession { IsConnected = false };
            var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:7447", wireMode: wireMode), session,
                distro, null, line => { lock (log) log.Add(line); });
            return (ctx, session);
        }

        [Fact]
        public async Task DifferingWireModeIsLoggedOnceAndStillWins()
        {
            var log = new List<string>();
            var (ctx, session) = await MakeContext(Ros2Distro.Humble, Ros2Distro.Lyrical, log);
            Assert.Single(log);
            Assert.Contains("humble", log[0]);
            Assert.Contains("lyrical", log[0]);
            Assert.Equal(Ros2Distro.Humble, session.OpenedConfigs.First().WireMode);
            Assert.Equal(Ros2Distro.Lyrical, ctx.Distro);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public async Task MatchingWireModeIsNotLogged()
        {
            var log = new List<string>();
            var (ctx, _) = await MakeContext(Ros2Distro.Jazzy, Ros2Distro.Jazzy, log);
            Assert.Empty(log);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public async Task UnsetWireModeIsNotLogged()
        {
            var log = new List<string>();
            var (ctx, session) = await MakeContext(null, Ros2Distro.Lyrical, log);
            Assert.Empty(log);
            Assert.Equal(Ros2Distro.Lyrical, session.OpenedConfigs.First().WireMode);
            await ctx.ShutdownAsync();
        }

        [Fact]
        public void WarningFunctionCoversEveryPair()
        {
            foreach (var wireMode in Ros2DistroExtensions.All)
            {
                foreach (var distro in Ros2DistroExtensions.All)
                {
                    var line = WireModeMismatch.Warning(wireMode, distro);
                    Assert.Equal(wireMode != distro, line != null);
                }
                Assert.Null(WireModeMismatch.Warning(null, wireMode));
            }
        }
    }
}
