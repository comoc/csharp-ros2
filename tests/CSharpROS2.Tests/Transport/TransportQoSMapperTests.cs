// Port of swift-ros2 Tests/SwiftROS2TransportTests/TransportQoSMapperTests.swift

using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Transport
{
    public class TransportQoSMapperTests
    {
        [Fact]
        public void ReliableTransientLocalKeepLastMapsToWire()
        {
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(5));
            var policy = TransportQoSMapper.ToWireQoSPolicy(qos);
            Assert.Equal(QoSPolicy.ReliabilityKind.Reliable, policy.Reliability);
            Assert.Equal(QoSPolicy.DurabilityKind.TransientLocal, policy.Durability);
            Assert.Equal(QoSPolicy.HistoryPolicyKind.KeepLast, policy.HistoryPolicy);
            Assert.Equal(5, policy.HistoryDepth);
        }

        [Fact]
        public void BestEffortVolatileKeepLastMapsToWire()
        {
            var qos = new TransportQoS(TransportReliability.BestEffort, TransportDurability.Volatile, TransportHistory.KeepLast(10));
            var policy = TransportQoSMapper.ToWireQoSPolicy(qos);
            Assert.Equal(QoSPolicy.ReliabilityKind.BestEffort, policy.Reliability);
            Assert.Equal(QoSPolicy.DurabilityKind.Volatile, policy.Durability);
            Assert.Equal(QoSPolicy.HistoryPolicyKind.KeepLast, policy.HistoryPolicy);
            Assert.Equal(10, policy.HistoryDepth);
        }

        [Fact]
        public void KeepAllUsesWireSentinelDepthOf1000()
        {
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, TransportHistory.KeepAll);
            var policy = TransportQoSMapper.ToWireQoSPolicy(qos);
            Assert.Equal(QoSPolicy.HistoryPolicyKind.KeepAll, policy.HistoryPolicy);
            Assert.Equal(1000, policy.HistoryDepth);
        }

        [Fact]
        public void ReliableTransientLocalKeepLastMapsToDDSBridge()
        {
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(7));
            var cfg = TransportQoSMapper.ToDDSBridgeQoSConfig(qos);
            Assert.Equal(DDSBridgeQoSConfig.ReliabilityKind.Reliable, cfg.Reliability);
            Assert.Equal(DDSBridgeQoSConfig.DurabilityKind.TransientLocal, cfg.Durability);
            Assert.Equal(DDSBridgeQoSConfig.HistoryKindValue.KeepLast, cfg.HistoryKind);
            Assert.Equal(7, cfg.HistoryDepth);
        }

        [Fact]
        public void KeepAllUsesDDSBridgeSentinelDepthOf0()
        {
            var qos = new TransportQoS(TransportReliability.Reliable, TransportDurability.Volatile, TransportHistory.KeepAll);
            var cfg = TransportQoSMapper.ToDDSBridgeQoSConfig(qos);
            Assert.Equal(DDSBridgeQoSConfig.HistoryKindValue.KeepAll, cfg.HistoryKind);
            Assert.Equal(0, cfg.HistoryDepth);
        }

        [Fact]
        public void PublicToQoSPolicyDelegatesToMapper()
        {
            var qos = TransportQoS.SensorData;
            Assert.Equal(TransportQoSMapper.ToWireQoSPolicy(qos), qos.ToQoSPolicy());
        }
    }
}
