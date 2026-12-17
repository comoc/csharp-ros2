// Port of swift-ros2 Sources/SwiftROS2Transport/TransportConfig.swift
// Transport configuration types

using System;
using System.Collections.Generic;
using System.Linq;
using CSharpROS2.Messages;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    // MARK: - Transport Type

    /// <summary>The underlying transport mechanism used to connect to ROS 2.</summary>
    public enum TransportType
    {
        Zenoh,
        Dds,
        Rcl,
    }

    public static class TransportTypeExtensions
    {
        public static readonly TransportType[] AllCases = { TransportType.Zenoh, TransportType.Dds, TransportType.Rcl };

        /// <summary>The Swift raw value: <c>zenoh</c>, <c>dds</c>, <c>rcl</c>.</summary>
        public static string RawValue(this TransportType type) => type.ToString().ToLowerInvariant();

        public static string DisplayName(this TransportType type)
        {
            switch (type)
            {
                case TransportType.Zenoh: return "Zenoh";
                case TransportType.Dds: return "DDS";
                default: return "RCL (DDS)";
            }
        }
    }

    // MARK: - DDS Discovery Mode

    /// <summary>How CycloneDDS discovers remote participants on the network.</summary>
    public enum DDSDiscoveryMode
    {
        Multicast,
        Unicast,
        Hybrid,
    }

    public static class DDSDiscoveryModeExtensions
    {
        public static readonly DDSDiscoveryMode[] AllCases = { DDSDiscoveryMode.Multicast, DDSDiscoveryMode.Unicast, DDSDiscoveryMode.Hybrid };

        public static string RawValue(this DDSDiscoveryMode mode) => mode.ToString().ToLowerInvariant();

        public static bool RequiresPeerConfiguration(this DDSDiscoveryMode mode) => mode != DDSDiscoveryMode.Multicast;
    }

    // MARK: - DDS Peer

    /// <summary>A remote DDS participant identified by IP address and UDP port.</summary>
    public sealed class DDSPeer : IEquatable<DDSPeer>
    {
        public string Address { get; }
        public ushort Port { get; }

        public DDSPeer(string address, ushort port = 7400)
        {
            Address = address;
            Port = port;
        }

        public string Locator => $"udp/{Address}:{Port}";

        /// <summary>The peer as CycloneDDS consumes it: <c>host:port</c>, a bare IPv6 address bracketed.</summary>
        public string DiscoveryAddress
        {
            get
            {
                var host = Address.Contains(":") && !Address.StartsWith("[", StringComparison.Ordinal) ? $"[{Address}]" : Address;
                return $"{host}:{Port}";
            }
        }

        /// <summary>The <c>&lt;Peer address="..."/&gt;</c> entries this peer becomes: <c>host:port</c>, then the bare host.</summary>
        internal string[] DiscoveryAddresses
        {
            get
            {
                var bare = Address.StartsWith("[", StringComparison.Ordinal) && Address.EndsWith("]", StringComparison.Ordinal)
                    ? Address.Substring(1, Address.Length - 2) : Address;
                return new[] { DiscoveryAddress, bare };
            }
        }

        public static ushort DiscoveryPort(int domainId) => unchecked((ushort)(7400 + domainId * 250));

        public static DDSPeer Peer(string address, int domainId) => new DDSPeer(address, DiscoveryPort(domainId));

        public bool Equals(DDSPeer? other) => other != null && Address == other.Address && Port == other.Port;
        public override bool Equals(object? obj) => Equals(obj as DDSPeer);
        public override int GetHashCode() => Address.GetHashCode() ^ Port;
    }

    // MARK: - Transport Configuration

    /// <summary>
    /// Complete configuration for a transport session. Construct with the static factories
    /// <see cref="Zenoh"/>, <see cref="DdsMulticast"/>, <see cref="DdsUnicast"/>, <see cref="Rcl"/>.
    /// </summary>
    public sealed class TransportConfig
    {
        public TransportType Type { get; }
        public int DomainId { get; }

        // Zenoh-specific
        public string? ZenohLocator { get; }

        /// <summary>
        /// The distribution whose wire format the session speaks, or null to take the context's distro.
        /// </summary>
        public Ros2Distro? WireMode { get; }

        public TimeSpan ConnectionTimeout { get; }

        // DDS-specific
        public DDSDiscoveryMode DdsDiscoveryMode { get; }
        public IReadOnlyList<DDSPeer> DdsUnicastPeers { get; }
        public string? DdsNetworkInterface { get; }

        private static readonly TimeSpan DefaultTimeout = TimeSpan.FromSeconds(10);

        public TransportConfig(
            TransportType type,
            int domainId = 0,
            string? zenohLocator = null,
            Ros2Distro? wireMode = null,
            TimeSpan? connectionTimeout = null,
            DDSDiscoveryMode ddsDiscoveryMode = DDSDiscoveryMode.Multicast,
            IReadOnlyList<DDSPeer>? ddsUnicastPeers = null,
            string? ddsNetworkInterface = null)
        {
            Type = type;
            DomainId = domainId;
            ZenohLocator = zenohLocator;
            WireMode = wireMode;
            ConnectionTimeout = connectionTimeout ?? DefaultTimeout;
            DdsDiscoveryMode = ddsDiscoveryMode;
            DdsUnicastPeers = ddsUnicastPeers ?? Array.Empty<DDSPeer>();
            DdsNetworkInterface = ddsNetworkInterface;
        }

        /// <summary>A Zenoh configuration. Leave <paramref name="wireMode"/> null to use the context's distro.</summary>
        public static TransportConfig Zenoh(string locator, int domainId = 0, Ros2Distro? wireMode = null,
            TimeSpan? connectionTimeout = null) =>
            new TransportConfig(TransportType.Zenoh, domainId, locator, wireMode, connectionTimeout ?? DefaultTimeout);

        public static TransportConfig DdsMulticast(int domainId = 0) =>
            new TransportConfig(TransportType.Dds, domainId);

        public static TransportConfig DdsUnicast(IReadOnlyList<DDSPeer> peers, int domainId = 0) =>
            new TransportConfig(TransportType.Dds, domainId, ddsDiscoveryMode: DDSDiscoveryMode.Unicast, ddsUnicastPeers: peers);

        /// <summary>RCL + <c>rmw_cyclonedds_cpp</c> backend.</summary>
        public static TransportConfig Rcl(int domainId = 0) => new TransportConfig(TransportType.Rcl, domainId);

        /// <summary>
        /// RCL transport with explicit unicast discovery and an optional network interface. Only an
        /// interface (no peers) resolves to multicast.
        /// </summary>
        public static TransportConfig RclUnicast(IReadOnlyList<DDSPeer> peers, int domainId = 0, string? @interface = null)
        {
            var mode = peers.Count == 0 && @interface != null ? DDSDiscoveryMode.Multicast : DDSDiscoveryMode.Unicast;
            return new TransportConfig(TransportType.Rcl, domainId, ddsDiscoveryMode: mode, ddsUnicastPeers: peers,
                ddsNetworkInterface: @interface);
        }

        /// <summary>This configuration with <see cref="WireMode"/> set to <paramref name="distro"/> when it has none.</summary>
        internal TransportConfig WithDefaultWireMode(Ros2Distro distro)
        {
            if (WireMode != null) return this;
            return new TransportConfig(Type, DomainId, ZenohLocator, distro, ConnectionTimeout, DdsDiscoveryMode,
                DdsUnicastPeers, DdsNetworkInterface);
        }

        public void Validate()
        {
            if (!(DomainId >= 0 && DomainId <= 232))
                throw TransportException.InvalidConfiguration($"Domain ID must be 0-232, got {DomainId}");
            switch (Type)
            {
                case TransportType.Zenoh:
                    if (string.IsNullOrEmpty(ZenohLocator))
                        throw TransportException.InvalidConfiguration("Zenoh transport requires a router locator");
                    break;
                case TransportType.Dds:
                    if (DdsDiscoveryMode.RequiresPeerConfiguration() && DdsUnicastPeers.Count == 0)
                        throw TransportException.InvalidConfiguration($"DDS {DdsDiscoveryMode.RawValue()} mode requires peer configuration");
                    break;
                case TransportType.Rcl:
                    if (DdsDiscoveryMode.RequiresPeerConfiguration() && DdsUnicastPeers.Count == 0)
                        throw TransportException.InvalidConfiguration($"RCL {DdsDiscoveryMode.RawValue()} mode requires peer configuration");
                    break;
            }
        }

        // MARK: - Domain override

        /// <summary>
        /// This configuration moved to <paramref name="newDomainId"/>. Unicast peers on the discovery port of
        /// the current domain move to that of the new domain; others are kept.
        /// </summary>
        internal TransportConfig WithDomainId(int newDomainId)
        {
            if (newDomainId == DomainId) return this;
            IReadOnlyList<DDSPeer> peers = DdsUnicastPeers;
            var oldPort = DiscoveryPortIfValid(DomainId);
            var newPort = DiscoveryPortIfValid(newDomainId);
            if (oldPort != null && newPort != null)
            {
                peers = DdsUnicastPeers.Select(p => p.Port == oldPort.Value ? new DDSPeer(p.Address, newPort.Value) : p).ToArray();
            }
            return new TransportConfig(Type, newDomainId, ZenohLocator, WireMode, ConnectionTimeout, DdsDiscoveryMode,
                peers, DdsNetworkInterface);
        }

        private static ushort? DiscoveryPortIfValid(int domainId) =>
            domainId >= 0 && domainId <= 232 ? DDSPeer.DiscoveryPort(domainId) : (ushort?)null;
    }
}
