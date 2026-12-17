// Port of swift-ros2 Sources/SwiftROS2Wire/ZenohWireCodec.swift
// Wire format codec for rmw_zenoh compatibility

using System;
using System.Linq;
using System.Text;
using CSharpROS2.Messages;

namespace CSharpROS2.Wire
{
    /// <summary>
    /// Generates key expressions, liveliness tokens, and 33-byte attachments compatible with
    /// rmw_zenoh_cpp, for both the legacy (Humble) and modern (Jazzy and later) formats.
    /// </summary>
    public readonly partial struct ZenohWireCodec
    {
        public Ros2Distro Distro { get; }

        public ZenohWireCodec(Ros2Distro distro)
        {
            Distro = distro;
        }

        // MARK: - Key Expression

        /// <summary>
        /// The key expression of a topic: <c>&lt;domain&gt;/&lt;namespace&gt;/&lt;topic&gt;/&lt;dds_type_name&gt;/&lt;type_hash&gt;</c>.
        /// </summary>
        public string MakeKeyExpr(int domainId, string @namespace, string topic, string typeName, string? typeHash) =>
            MakeEntityKeyExpr(domainId, JoinName(@namespace, topic), TypeNameConverter.ToDDSTypeName(typeName), typeHash);

        /// <summary>
        /// The Zenoh service key expression:
        /// <c>&lt;domain&gt;/&lt;namespace&gt;/&lt;service_name&gt;/&lt;dds_service_type_name&gt;/&lt;service_type_hash&gt;</c>.
        /// </summary>
        public string MakeServiceKeyExpr(int domainId, string @namespace, string serviceName, string serviceTypeName, string? serviceTypeHash) =>
            MakeEntityKeyExpr(domainId, JoinName(@namespace, serviceName),
                TypeNameConverter.ToDDSServiceTypeName(serviceTypeName), serviceTypeHash);

        /// <summary>
        /// The key expression of a topic or service from its fully qualified name and DDS type name.
        /// Empty name segments are dropped, so the key never contains <c>//</c>.
        /// </summary>
        internal string MakeEntityKeyExpr(int domainId, string name, string ddsTypeName, string? typeHash)
        {
            var path = string.Join("/", name.Split(new[] { '/' }, StringSplitOptions.RemoveEmptyEntries));
            var hashComponent = Distro.FormatTypeHash(typeHash);
            if (!Distro.AlwaysIncludeTypeHashInKey() && hashComponent.Length == 0)
                return $"{domainId}/{path}/{ddsTypeName}";
            return $"{domainId}/{path}/{ddsTypeName}/{hashComponent}";
        }

        /// <summary><c>namespace</c> + <c>/</c> + <c>leaf</c> with a leading slash, without duplicate slashes.</summary>
        internal static string JoinName(string @namespace, string leaf)
        {
            var cleanNamespace = TypeNameConverter.StripLeadingSlash(@namespace);
            var cleanLeaf = TypeNameConverter.StripLeadingSlash(leaf);
            return cleanNamespace.Length == 0 ? "/" + cleanLeaf : $"/{cleanNamespace}/{cleanLeaf}";
        }

        // MARK: - Action Role / Key Expression

        /// <summary>The Zenoh action key expression for one role.</summary>
        public string MakeActionKeyExpr(ZenohActionRole role, int domainId, string @namespace, string actionName,
            string actionTypeName, string? roleTypeHash) =>
            MakeEntityKeyExpr(domainId, ActionRoleName(@namespace, actionName, role),
                DdsTypeName(role, actionTypeName), roleTypeHash);

        /// <summary>The fully qualified name of one action role, e.g. <c>/ns/fibonacci/_action/send_goal</c>.</summary>
        internal static string ActionRoleName(string @namespace, string actionName, ZenohActionRole role) =>
            $"{JoinName(@namespace, actionName)}/_action/{role.RawValue()}";

        /// <summary>The DDS role type name rmw_zenoh_cpp uses in key expressions and liveliness tokens.</summary>
        internal static string DdsTypeName(ZenohActionRole role, string actionTypeName)
        {
            switch (role)
            {
                case ZenohActionRole.SendGoal:
                    return TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "SendGoal", null);
                case ZenohActionRole.GetResult:
                    return TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "GetResult", null);
                case ZenohActionRole.Feedback:
                    return TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "FeedbackMessage", null);
                case ZenohActionRole.CancelGoal:
                    return TypeNameConverter.CancelGoalServiceDDSTypeName;
                default:
                    return TypeNameConverter.GoalStatusArrayDDSTypeName;
            }
        }

        /// <summary>
        /// The request type name swift-ros2 keyed an action service role on before it carried
        /// service type hashes; null for the two topic roles.
        /// </summary>
        internal static string? LegacyRequestDDSTypeName(ZenohActionRole role, string actionTypeName)
        {
            switch (role)
            {
                case ZenohActionRole.SendGoal:
                    return TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "SendGoal", "Request");
                case ZenohActionRole.GetResult:
                    return TypeNameConverter.ToDDSActionRoleTypeName(actionTypeName, "GetResult", "Request");
                case ZenohActionRole.CancelGoal:
                    return TypeNameConverter.CancelGoalRequestDDSTypeName;
                default:
                    return null;
            }
        }

        // MARK: - Entity Liveliness Token

        /// <summary>
        /// The liveliness token rmw_zenoh_cpp declares for an entity of a node:
        /// <c>@ros2_lv/&lt;domain&gt;/&lt;session&gt;/&lt;node_id&gt;/&lt;entity_id&gt;/&lt;kind&gt;/%/&lt;node_ns&gt;/&lt;node_name&gt;/&lt;name&gt;/&lt;dds_type&gt;/&lt;hash&gt;/&lt;qos&gt;</c>.
        /// </summary>
        internal string MakeEntityLivelinessToken(
            string entityKind, int domainId, string sessionId, string nodeId, string entityId,
            string nodeNamespace, string nodeName, string name, string ddsTypeName, string? typeHash, QoSPolicy qos)
        {
            var mangledNamespace = Mangle(nodeNamespace.Length == 0 ? "/" : nodeNamespace);
            var mangledName = Mangle(name.StartsWith("/", StringComparison.Ordinal) ? name : "/" + name);
            var hashComponent = Distro.FormatTypeHash(typeHash);
            var prefix =
                $"@ros2_lv/{domainId}/{sessionId}/{nodeId}/{entityId}/{entityKind}/%/{mangledNamespace}/{nodeName}/{mangledName}/{ddsTypeName}";
            if (!Distro.AlwaysIncludeTypeHashInKey() && hashComponent.Length == 0)
                return $"{prefix}/{qos.ToKeyExpr()}";
            return $"{prefix}/{hashComponent}/{qos.ToKeyExpr()}";
        }

        /// <summary>
        /// The liveliness token rmw_zenoh_cpp declares for a node (<c>NN</c>):
        /// <c>@ros2_lv/&lt;domain&gt;/&lt;session&gt;/&lt;node_id&gt;/&lt;node_id&gt;/NN/%/&lt;node_ns&gt;/&lt;node_name&gt;</c>.
        /// </summary>
        internal string MakeNodeLivelinessToken(int domainId, string sessionId, string nodeId, string nodeNamespace, string nodeName)
        {
            var mangledNamespace = Mangle(nodeNamespace.Length == 0 ? "/" : nodeNamespace);
            return $"@ros2_lv/{domainId}/{sessionId}/{nodeId}/{nodeId}/NN/%/{mangledNamespace}/{nodeName}";
        }

        /// <summary>
        /// The key expression a liveliness query uses to find the service servers (<c>SS</c> tokens)
        /// of a service on any node, whatever their hash and QoS.
        /// </summary>
        internal string MakeServiceServerLivelinessQuery(int domainId, string name, string ddsTypeName)
        {
            var mangledName = Mangle(name.StartsWith("/", StringComparison.Ordinal) ? name : "/" + name);
            return $"@ros2_lv/{domainId}/*/*/*/{ServiceEntityKind.ServiceServer.RawValue()}/*/*/*/{mangledName}/{ddsTypeName}/**";
        }

        /// <summary>rmw_zenoh_cpp's <c>mangle_name</c>: every <c>/</c> becomes <c>%</c>.</summary>
        internal static string Mangle(string name) => name.Replace("/", "%");

        // MARK: - Transient-Local History

        /// <summary>
        /// The key expression a late-joining transient-local subscription queries for the samples
        /// cached by the publishers of a topic: <c>&lt;key&gt;/@adv/**</c>.
        /// </summary>
        internal string MakeHistoryQueryKeyExpr(string topicKeyExpr) => topicKeyExpr + "/@adv/**";

        /// <summary>The selector parameters of a history query.</summary>
        internal string MakeHistoryQueryParameters(int? maxSamples)
        {
            if (maxSamples is int m && m > 0) return $"_anyke;_max={m}";
            return "_anyke";
        }

        // MARK: - Buffer Endpoints (Lyrical and later)

        /// <summary>The liveliness-token component of a CPU-only buffer-aware subscription.</summary>
        internal const string CpuBufferBackendsComponent = "backends:cpu:";

        /// <summary>The key expression of the CPU group channel for a topic key expression.</summary>
        public string MakeCPUBufferGroupKeyExpr(string topicKeyExpr) => topicKeyExpr + "/_buf_cpu";

        // MARK: - Entity GID

        /// <summary>
        /// The GID rmw_zenoh_cpp gives the entity a liveliness token announces: the XXH3 128-bit hash
        /// of the token, its low 64 bits then its high 64 bits, each little-endian.
        /// </summary>
        internal static byte[] EntityGid(string livelinessToken)
        {
            var hash = XXH3.Hash128Of(Encoding.UTF8.GetBytes(livelinessToken));
            var gid = new byte[16];
            System.Buffers.Binary.BinaryPrimitives.WriteUInt64LittleEndian(gid.AsSpan(0), hash.Low64);
            System.Buffers.Binary.BinaryPrimitives.WriteUInt64LittleEndian(gid.AsSpan(8), hash.High64);
            return gid;
        }

        // MARK: - Attachment

        /// <summary>Build the 33-byte attachment for rmw_zenoh messages.</summary>
        public byte[] BuildAttachment(long seq, long tsNsec, byte[] gid) => AttachmentBuilder.Build(seq, tsNsec, gid);
    }

    /// <summary>
    /// The five wire-level roles a ROS 2 action exposes: three services and two topics.
    /// (Swift <c>ZenohWireCodec.ActionRole</c>.)
    /// </summary>
    public enum ZenohActionRole
    {
        SendGoal,
        CancelGoal,
        GetResult,
        Feedback,
        Status,
    }

    /// <summary>Liveliness-token entity kind for Service entities (Swift <c>ZenohWireCodec.ServiceEntityKind</c>).</summary>
    public enum ServiceEntityKind
    {
        ServiceServer,
        ServiceClient,
    }

    public static class ZenohWireEnumExtensions
    {
        public static readonly ZenohActionRole[] AllActionRoles =
        {
            ZenohActionRole.SendGoal, ZenohActionRole.CancelGoal, ZenohActionRole.GetResult,
            ZenohActionRole.Feedback, ZenohActionRole.Status,
        };

        /// <summary>The rmw_zenoh path segment after <c>_action/</c>.</summary>
        public static string RawValue(this ZenohActionRole role)
        {
            switch (role)
            {
                case ZenohActionRole.SendGoal: return "send_goal";
                case ZenohActionRole.CancelGoal: return "cancel_goal";
                case ZenohActionRole.GetResult: return "get_result";
                case ZenohActionRole.Feedback: return "feedback";
                default: return "status";
            }
        }

        /// <summary>Whether the role is one of the three action services.</summary>
        public static bool IsService(this ZenohActionRole role) =>
            role == ZenohActionRole.SendGoal || role == ZenohActionRole.CancelGoal || role == ZenohActionRole.GetResult;

        public static string RawValue(this ServiceEntityKind kind) =>
            kind == ServiceEntityKind.ServiceServer ? "SS" : "SC";
    }
}
