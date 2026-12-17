// Port of swift-ros2 Sources/SwiftROS2Transport/DDSClientServiceID.swift
// The `clientid=` USER_DATA entry rmw_cyclonedds_cpp puts on a service client's request
// writer and reply reader.

using System.Linq;

namespace CSharpROS2.Transport
{
    internal static class DDSClientServiceID
    {
        /// <summary>Byte length of the id (rmw_cyclonedds_cpp's <c>client_service_id_t</c>).</summary>
        public const int ByteCount = 16;

        /// <summary>A new random id for one service client (or one action client service pair).</summary>
        public static byte[] Make() => GIDManager.RandomGid();

        /// <summary>The id in <c>csid_to_string</c> form: hex bytes joined by dots, the first zero-padded.</summary>
        public static string String(byte[] id) =>
            string.Join(".", id.Select((b, i) => i == 0 ? b.ToString("x2") : b.ToString("x")));

        /// <summary>USER_DATA for a client endpoint: <c>clientid=&lt;id&gt;;</c> then the <c>typehash=...;</c> entry.</summary>
        public static string ClientUserData(byte[] id, string? typeHashUserData) =>
            "clientid=" + String(id) + ";" + (typeHashUserData ?? "");
    }
}
