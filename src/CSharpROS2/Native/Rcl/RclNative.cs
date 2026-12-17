// P/Invoke declarations for native/bridges/rcl/include/rcl_bridge.h (library csros2_rcl).
// csros2_rcl also carries the DDS bridge (native/bridges/dds) for the RCL backend's route-(b)
// raw-CDR fallback, linked against the ROS install's CycloneDDS (swift-ros2's SwiftROS2RCL
// imports CDDSBridge for the same purpose); its declarations are at the end of this file.
// Blittable signatures only: handles are IntPtr, size_t is UIntPtr, C bool is byte, strings are
// passed as null-terminated UTF-8 byte pointers (see Utf8).

using System;
using System.Runtime.InteropServices;
using System.Text;

namespace CSharpROS2.Native.Rcl
{
    internal static unsafe class RclNative
    {
        internal const string LibraryName = "csros2_rcl";

        /// <summary><c>CRCL_REQUEST_ID_SIZE</c>: 16-byte writer GUID + int64 LE sequence number.</summary>
        internal const int RequestIdSize = 24;

        /// <summary><c>CRCL_GOAL_STATUS_RECORD_SIZE</c>: uuid(16) + int32 sec + uint32 nsec + int8 status.</summary>
        internal const int GoalStatusRecordSize = 25;

        internal const int ActionServerGoalRequest = 0;
        internal const int ActionServerCancelRequest = 1;
        internal const int ActionServerResultRequest = 2;

        internal const int ActionClientGoalResponse = 0;
        internal const int ActionClientCancelResponse = 1;
        internal const int ActionClientResultResponse = 2;
        internal const int ActionClientFeedback = 3;
        internal const int ActionClientStatus = 4;

        /// <summary><c>crcl_qos_t</c>.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct CrclQos
        {
            public int Reliability; // 0 = best_effort, 1 = reliable
            public int Durability; // 0 = volatile, 1 = transient_local
            public int History; // 0 = keep_last, 1 = keep_all
            public UIntPtr Depth;
        }

        // MARK: Callback types

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void TakeCallback(IntPtr ctx, byte* buf, UIntPtr len, long sourceTimestampNs);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void RequestCallback(IntPtr ctx, byte* requestId, byte* buf, UIntPtr len);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void ResponseCallback(IntPtr ctx, long sequenceNumber, byte* buf, UIntPtr len);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void ActionServerCallback(IntPtr ctx, int role, byte* requestId, byte* buf, UIntPtr len);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void ActionClientCallback(IntPtr ctx, int role, long sequenceNumber, byte* buf, UIntPtr len);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void GraphPublisherCallback(IntPtr ctx, byte* topicName, byte* topicType, int reliability,
            int durability, byte* nodeName, byte* nodeNamespace);

        // MARK: Registries

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_marshal_resolve_typesupport(byte* name);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_srv_registry_lookup(byte* srvTypeName);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_action_registry_lookup(byte* actionTypeName);

        // MARK: Lifecycle

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_context_create(UIntPtr domainId);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void crcl_context_destroy(IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_node_create(IntPtr ctx, byte* name, byte* ns);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void crcl_node_destroy(IntPtr node);

        // MARK: Publisher

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_publisher_create(IntPtr node, byte* rosTypeName, byte* topic, CrclQos qos);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void crcl_publisher_destroy(IntPtr pub);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_publisher_subscription_count(IntPtr pub);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_publish_serialized(IntPtr pub, byte* data, UIntPtr len);

        // MARK: Subscription

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_subscription_create(IntPtr node, byte* rosTypeName, byte* topic, CrclQos* qos,
            IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_subscription_destroy(IntPtr sub);

        // MARK: Service server / client

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_service_create(IntPtr node, byte* srvTypeName, byte* serviceName, CrclQos* qos,
            IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_service_send_response(IntPtr service, byte* requestId, byte* buf, UIntPtr len);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_service_destroy(IntPtr service);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_client_create(IntPtr node, byte* srvTypeName, byte* serviceName, CrclQos* qos,
            IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_client_send_request(IntPtr client, byte* buf, UIntPtr len, long* outSequenceNumber);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_client_server_available(IntPtr client);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_client_destroy(IntPtr client);

        // MARK: Action server

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_action_server_create(IntPtr node, byte* actionTypeName, byte* actionName,
            CrclQos* qos, IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_send_goal_response(IntPtr server, byte* requestId, byte* buf, UIntPtr len);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_send_cancel_response(IntPtr server, byte* requestId, byte* buf, UIntPtr len);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_send_result_response(IntPtr server, byte* requestId, byte* buf, UIntPtr len);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_publish_feedback(IntPtr server, byte* buf, UIntPtr len);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_publish_status(IntPtr server);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_accept_goal(IntPtr server, byte* uuid, int stampSec, uint stampNanosec);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_update_goal_state(IntPtr server, byte* uuid, int @event);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_notify_goal_done(IntPtr server);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_server_destroy(IntPtr server);

        // MARK: Action client

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr crcl_action_client_create(IntPtr node, byte* actionTypeName, byte* actionName,
            CrclQos* qos, IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_client_send_goal_request(IntPtr client, byte* buf, UIntPtr len, long* outSeq);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_client_send_cancel_request(IntPtr client, byte* buf, UIntPtr len, long* outSeq);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_client_send_result_request(IntPtr client, byte* buf, UIntPtr len, long* outSeq);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_client_server_available(IntPtr client);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_action_client_destroy(IntPtr client);

        // MARK: Graph / errors

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int crcl_graph_snapshot(IntPtr node, IntPtr cb, IntPtr ctx);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* crcl_last_error();

        // MARK: - DDS bridge subset (route (b) + the shared discovery XML builder)

        internal const int BridgeDiscoveryMulticast = 0;
        internal const int BridgeDiscoveryUnicast = 1;
        internal const int BridgeReliabilityBestEffort = 0;
        internal const int BridgeReliabilityReliable = 1;
        internal const int BridgeDurabilityVolatile = 0;
        internal const int BridgeDurabilityTransientLocal = 1;
        internal const int BridgeHistoryKeepLast = 0;
        internal const int BridgeHistoryKeepAll = 1;

        /// <summary><c>bridge_discovery_config_t</c>.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct BridgeDiscoveryConfig
        {
            public int Mode;
            public byte** UnicastPeers;
            public int PeerCount;
            public byte* NetworkInterface;
        }

        /// <summary><c>bridge_qos_config_t</c>.</summary>
        [StructLayout(LayoutKind.Sequential)]
        internal struct BridgeQosConfig : IEquatable<BridgeQosConfig>
        {
            public int Reliability;
            public int Durability;
            public int HistoryKind;
            public int HistoryDepth;

            public bool Equals(BridgeQosConfig o) => Reliability == o.Reliability && Durability == o.Durability
                && HistoryKind == o.HistoryKind && HistoryDepth == o.HistoryDepth;
            public override bool Equals(object? obj) => obj is BridgeQosConfig o && Equals(o);
            public override int GetHashCode() => ((Reliability * 3 + Durability) * 3 + HistoryKind) * 31 + HistoryDepth;
        }

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void DdsDataCallback(byte* cdrData, UIntPtr cdrLen, ulong timestampNs, IntPtr context);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* dds_bridge_build_domain_config_xml(int domainId, BridgeDiscoveryConfig* config);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_free_string(byte* s);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_session(int domainId, BridgeDiscoveryConfig* config);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_session(IntPtr session);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_raw_writer(IntPtr session, byte* topicName, byte* typeName,
            BridgeQosConfig* qos, byte* userData);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_writer(IntPtr writer);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_write_raw_cdr(IntPtr writer, byte* cdrData, UIntPtr cdrLen, ulong timestampNs);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int dds_bridge_writer_matched_count(IntPtr writer);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr dds_bridge_create_raw_reader(IntPtr session, byte* topicName, byte* typeName,
            BridgeQosConfig* qos, byte* userData, IntPtr callback, IntPtr context);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_drain_reader(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void dds_bridge_destroy_reader(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte dds_bridge_reader_is_active(IntPtr reader);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte* dds_bridge_get_last_error();

        // MARK: - Helpers

        /// <summary>Null-terminated UTF-8 bytes of <paramref name="value"/>; null for a null string.</summary>
        internal static byte[]? Utf8(string? value)
        {
            if (value == null) return null;
            var bytes = new byte[Encoding.UTF8.GetByteCount(value) + 1];
            Encoding.UTF8.GetBytes(value, 0, value.Length, bytes, 0);
            return bytes;
        }

        internal static string FromUtf8(byte* value)
        {
            if (value == null) return "";
            int length = 0;
            while (value[length] != 0) length++;
            return Encoding.UTF8.GetString(value, length);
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

        internal static string LastError() => FromUtf8(crcl_last_error());

        internal static string DdsLastError() => FromUtf8(dds_bridge_get_last_error());
    }
}
