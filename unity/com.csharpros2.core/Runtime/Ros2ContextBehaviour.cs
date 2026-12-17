using System;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using UnityEngine;

namespace CSharpROS2.Unity
{
    /// <summary>
    /// A <see cref="Ros2Context"/> configured in the Inspector. It opens in <c>Awake</c> and shuts down in
    /// <c>OnDestroy</c>; other components reach it through <see cref="Context"/> or
    /// <see cref="CreateNodeAsync"/>.
    /// </summary>
    public sealed class Ros2ContextBehaviour : MonoBehaviour
    {
        /// <summary>The transports the Inspector offers.</summary>
        public enum TransportKind
        {
            /// <summary>Zenoh client of a ROS 2 rmw_zenoh router (<c>ros2 run rmw_zenoh_cpp rmw_zenohd</c>).</summary>
            Zenoh,

            /// <summary>DDS with multicast discovery (rmw_cyclonedds_cpp / rmw_fastrtps_cpp on the same LAN).</summary>
            DdsMulticast,

            /// <summary>DDS with unicast discovery to one peer (networks without multicast, e.g. WSL).</summary>
            DdsUnicast,
        }

        [SerializeField] private TransportKind transport = TransportKind.Zenoh;

        [Tooltip("Zenoh: router locator.")]
        [SerializeField] private string zenohLocator = "tcp/127.0.0.1:7447";

        [Tooltip("DDS unicast: peer address.")]
        [SerializeField] private string ddsPeer = "";

        [Tooltip("DDS: network interface name or address to bind (empty: CycloneDDS default).")]
        [SerializeField] private string ddsNetworkInterface = "";

        [SerializeField] private int domainId;
        [SerializeField] private Ros2Distro distro = Ros2Distro.Jazzy;

        private Task<Ros2Context>? _context;

        /// <summary>The context; completes when the transport is open, faults when it fails to open.</summary>
        public Task<Ros2Context> Context => _context ??= Open();

        /// <summary>Creates a node in <see cref="Context"/>.</summary>
        public async Task<Ros2Node> CreateNodeAsync(string name, string @namespace = "/")
        {
            var context = await Context;
            return await context.CreateNodeAsync(name, @namespace);
        }

        private void Awake() => _ = Context;

        private async void OnDestroy()
        {
            if (_context == null) return;
            try
            {
                var context = await _context;
                Ros2Unity.Forget(context);
                await context.ShutdownAsync();
            }
            catch (Exception e)
            {
                Debug.LogException(e);
            }
        }

        private async Task<Ros2Context> Open()
        {
            try
            {
                return await Ros2Unity.CreateContextAsync(MakeTransport(), distro, domainId);
            }
            catch (Exception e)
            {
                Debug.LogException(e, this);
                throw;
            }
        }

        private TransportConfig MakeTransport()
        {
            var iface = string.IsNullOrEmpty(ddsNetworkInterface) ? null : ddsNetworkInterface;
            switch (transport)
            {
                case TransportKind.Zenoh:
                    return TransportConfig.Zenoh(zenohLocator, domainId);
                case TransportKind.DdsMulticast:
                    return new TransportConfig(TransportType.Dds, domainId, ddsNetworkInterface: iface);
                case TransportKind.DdsUnicast:
                    var peers = new[] { new DDSPeer(ddsPeer, (ushort)(7400 + domainId * 250)) };
                    return new TransportConfig(TransportType.Dds, domainId, ddsDiscoveryMode: DDSDiscoveryMode.Unicast,
                        ddsUnicastPeers: peers, ddsNetworkInterface: iface);
                default:
                    throw new ArgumentOutOfRangeException(nameof(transport), transport, null);
            }
        }
    }
}
