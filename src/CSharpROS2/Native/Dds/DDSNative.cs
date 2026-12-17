// P/Invoke declarations for native/bridges/dds/include/dds_bridge.h (library csros2_dds).
// Blittable signatures only: handles are IntPtr, size_t is UIntPtr, C bool is byte, C enums
// are int, strings are passed as null-terminated UTF-8 byte pointers.

using System;
using System.Runtime.InteropServices;
using System.Text;

namespace CSharpROS2.Native.Dds
{
    internal static unsafe class DDSNative
    {
#if CSROS2_STATIC_NATIVE
        // Statically linked native code (iOS): IL2CPP resolves "__Internal" against the app binary.
        internal const string LibraryName = "__Internal";
#else
        internal const string LibraryName = "csros2_dds";
#endif

        /// <summary><c>DDS_BRIDGE_GUID_SIZE</c>: 12-byte prefix + 4-byte entity id.</summary>
        internal const int GuidSize = 16;

        // MARK: Enums (C enums are int-sized)

        internal const int DiscoveryMulticast = 0;
        internal const int DiscoveryUnicast = 1;
        internal const int DiscoveryHybrid = 2;

        internal const int ReliabilityBestEffort = 0;
        internal const int ReliabilityReliable = 1;

        internal const int DurabilityVolatile = 0;
        internal const int DurabilityTransientLocal = 1;

        internal const int HistoryKeepLast = 0;
        internal const int HistoryKeepAll = 1;

        internal const int DiscoveredReliabilityUnknown = -1;
        internal const int DiscoveredReliabilityBestEffort = 0;
        internal const int DiscoveredReliabilityReliable = 1;

        internal const int DiscoveredDurabilityUnknown = -1;
        internal const int DiscoveredDurabilityVolatile = 0;
        internal const int DiscoveredDurabilityTransientLocal = 1;
        internal const int DiscoveredDurabilityTransient = 2;
        internal const int DiscoveredDurabilityPersistent = 3;

        // MARK: Structs

        /// <summary><c>bridge_discovery_config_t</c>.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct DiscoveryConfig
        {
            public int Mode;
            /// <summary><c>const char**</c>, NULL-terminated.</summary>
            public IntPtr UnicastPeers;
            public int PeerCount;
            /// <summary><c>const char*</c> or NULL.</summary>
            public IntPtr NetworkInterface;
        }

        /// <summary><c>bridge_qos_config_t</c>.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct QosConfig
        {
            public int Reliability;
            public int Durability;
            public int HistoryKind;
            public int HistoryDepth;
        }

        /// <summary><c>bridge_publication_info_t</c>; every pointer is valid only during the callback.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct PublicationInfo
        {
            public byte* EndpointGuid;
            public byte* ParticipantGuid;
            public byte* TopicName;
            public byte* TypeName;
            public int Reliability;
            public int Durability;
        }

        // MARK: Callback types

        /// <summary><c>dds_bridge_data_callback_t</c>.</summary>
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void DataCallback(byte* cdrData, UIntPtr cdrLen, ulong timestampNs, IntPtr context);

        /// <summary><c>dds_bridge_publication_callback_t</c>.</summary>
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void PublicationCallback(PublicationInfo* info, IntPtr context);

        /// <summary><c>dds_bridge_participant_callback_t</c>.</summary>
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void ParticipantCallback(byte* participantGuid, IntPtr context);

        // MARK: Discovery config XML

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* dds_bridge_build_domain_config_xml(int domainId, DiscoveryConfig* config);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_free_string(byte* s);

        // MARK: Session

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_session(int domainId, DiscoveryConfig* discoveryConfig);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_session(IntPtr session);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* dds_bridge_copy_domain_config_xml(int domainId);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_test_create_raw_domain(int domainId);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_test_delete_raw_domain(int domainHandle);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte dds_bridge_session_is_connected(IntPtr session);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_get_session_id(IntPtr session, byte* buffer, UIntPtr bufferSize);

        // MARK: Writer

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_writer(IntPtr writer);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte dds_bridge_writer_is_active(IntPtr writer);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_writer_matched_count(IntPtr writer);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_raw_writer(IntPtr session, byte* topicName, byte* typeName,
            QosConfig* qos, byte* userData);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_write_raw_cdr(IntPtr writer, byte* cdrData, UIntPtr cdrLen,
            ulong timestampNs);

        // MARK: Reader

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_raw_reader(IntPtr session, byte* topicName, byte* typeName,
            QosConfig* qos, byte* userData, IntPtr callback, IntPtr context);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_drain_reader(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_reader(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte dds_bridge_reader_is_active(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_reader_matched_count(IntPtr reader);

        // MARK: GUIDs

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_get_participant_guid(IntPtr session, byte* guidOut);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_writer_get_guid(IntPtr writer, byte* guidOut);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_reader_get_guid(IntPtr reader, byte* guidOut);

        // MARK: Discovered publications

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_enumerate_publications(IntPtr session, IntPtr publicationCallback,
            IntPtr participantCallback, IntPtr context);

        // MARK: Errors / availability

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* dds_bridge_get_last_error();

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte dds_bridge_is_available();

        // MARK: - Marshalling helpers

        /// <summary>Null-terminated UTF-8 bytes of <paramref name="value"/>, to pin with <c>fixed</c>.</summary>
        internal static byte[] Utf8(string value)
        {
            var count = Encoding.UTF8.GetByteCount(value);
            var bytes = new byte[count + 1];
            Encoding.UTF8.GetBytes(value, 0, value.Length, bytes, 0);
            return bytes;
        }

        /// <summary>Decode a null-terminated UTF-8 C string; empty for null.</summary>
        internal static string FromUtf8(byte* value)
        {
            if (value == null) return "";
            int length = 0;
            while (value[length] != 0) length++;
            return Encoding.UTF8.GetString(value, length);
        }

        /// <summary>The bridge's thread-local last error message.</summary>
        internal static string LastError() => FromUtf8(dds_bridge_get_last_error());

        /// <summary>Takes ownership of a bridge-allocated string: decodes and frees it. Null for NULL.</summary>
        internal static string? TakeString(byte* s)
        {
            if (s == null) return null;
            try
            {
                return FromUtf8(s);
            }
            finally
            {
                dds_bridge_free_string(s);
            }
        }

        /// <summary>A copy of a 16-byte GUID; empty for null (Swift <c>ddsGUID</c>).</summary>
        internal static byte[] CopyGuid(byte* guid)
        {
            if (guid == null) return Array.Empty<byte>();
            var output = new byte[GuidSize];
            Marshal.Copy((IntPtr)guid, output, 0, GuidSize);
            return output;
        }

        /// <summary>Copy <paramref name="length"/> native bytes; empty for null or zero length.</summary>
        internal static byte[] Copy(byte* data, UIntPtr length)
        {
            var n = (long)length.ToUInt64();
            if (data == null || n <= 0) return Array.Empty<byte>();
            var output = new byte[n];
            Marshal.Copy((IntPtr)data, output, 0, (int)n);
            return output;
        }

        /// <summary>
        /// Calls <paramref name="body"/> with a <c>bridge_discovery_config_t</c> built from
        /// <paramref name="config"/>; every native string lives until <paramref name="body"/> returns.
        /// </summary>
        internal static T WithDiscoveryConfig<T>(Transport.DDSBridgeDiscoveryConfig config, Func<IntPtr, T> body)
        {
            var allocations = new System.Collections.Generic.List<IntPtr>();
            try
            {
                var cConfig = new DiscoveryConfig
                {
                    Mode = config.Mode == Transport.DDSBridgeDiscoveryMode.Unicast ? DiscoveryUnicast
                        : config.Mode == Transport.DDSBridgeDiscoveryMode.Hybrid ? DiscoveryHybrid
                        : DiscoveryMulticast,
                };
                if (config.UnicastPeers.Count > 0)
                {
                    // NULL-terminated array of peer C strings.
                    var array = Marshal.AllocHGlobal(IntPtr.Size * (config.UnicastPeers.Count + 1));
                    allocations.Add(array);
                    for (int i = 0; i < config.UnicastPeers.Count; i++)
                    {
                        var s = AllocUtf8(config.UnicastPeers[i]);
                        allocations.Add(s);
                        Marshal.WriteIntPtr(array, i * IntPtr.Size, s);
                    }
                    Marshal.WriteIntPtr(array, config.UnicastPeers.Count * IntPtr.Size, IntPtr.Zero);
                    cConfig.UnicastPeers = array;
                    cConfig.PeerCount = config.UnicastPeers.Count;
                }
                if (config.NetworkInterface != null)
                {
                    var s = AllocUtf8(config.NetworkInterface);
                    allocations.Add(s);
                    cConfig.NetworkInterface = s;
                }
                return body((IntPtr)(&cConfig));
            }
            finally
            {
                foreach (var p in allocations) Marshal.FreeHGlobal(p);
            }
        }

        private static IntPtr AllocUtf8(string value)
        {
            var bytes = Utf8(value);
            var p = Marshal.AllocHGlobal(bytes.Length);
            Marshal.Copy(bytes, 0, p, bytes.Length);
            return p;
        }

        internal static QosConfig ToNative(Transport.DDSBridgeQoSConfig qos) => new QosConfig
        {
            Reliability = qos.Reliability == Transport.DDSBridgeQoSConfig.ReliabilityKind.Reliable
                ? ReliabilityReliable : ReliabilityBestEffort,
            Durability = qos.Durability == Transport.DDSBridgeQoSConfig.DurabilityKind.TransientLocal
                ? DurabilityTransientLocal : DurabilityVolatile,
            HistoryKind = qos.HistoryKind == Transport.DDSBridgeQoSConfig.HistoryKindValue.KeepAll
                ? HistoryKeepAll : HistoryKeepLast,
            HistoryDepth = qos.HistoryDepth,
        };

        /// <summary>
        /// The CycloneDDS domain-config XML for <paramref name="domainId"/> and <paramref name="config"/>
        /// (<c>dds_bridge_build_domain_config_xml</c>), or null on OOM.
        /// </summary>
        internal static string? BuildDomainConfigXml(int domainId, Transport.DDSBridgeDiscoveryConfig config) =>
            WithDiscoveryConfig(config, p => TakeString(dds_bridge_build_domain_config_xml(domainId, (DiscoveryConfig*)p)));

        /// <summary>Test support: the XML the bridge applied to the domain it owns for <paramref name="domainId"/>, or null.</summary>
        internal static string? CopyDomainConfigXml(int domainId) => TakeString(dds_bridge_copy_domain_config_xml(domainId));
    }
}
