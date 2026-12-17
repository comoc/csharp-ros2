// P/Invoke declarations for native/bridges/zenoh/include/zenoh_bridge.h (library csros2_zenoh).
// Blittable signatures only: handles are IntPtr, size_t is UIntPtr, C bool is byte, strings
// are passed as null-terminated UTF-8 byte pointers (see Utf8).

using System;
using System.Runtime.InteropServices;
using System.Text;

namespace CSharpROS2.Native.Zenoh
{
    internal static unsafe class ZenohNative
    {
#if CSROS2_STATIC_NATIVE
        // Statically linked native code (iOS): IL2CPP resolves "__Internal" against the app binary.
        internal const string LibraryName = "__Internal";
#else
        internal const string LibraryName = "csros2_zenoh";
#endif

        /// <summary><c>ZENOH_ERROR_SESSION_CLOSED</c>: the router connection is lost and the session closed.</summary>
        internal const sbyte ErrorSessionClosed = -2;

        /// <summary><c>ZENOH_MATCHING_UNKNOWN</c>: matching status / advanced publication unavailable.</summary>
        internal const sbyte MatchingUnknown = -3;

        /// <summary><c>ZENOH_ERROR_TRANSPORT_LOST</c>: the router is gone but the session is still open.</summary>
        internal const sbyte ErrorTransportLost = -4;

        // MARK: Callback types

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void SubscriberCallback(byte* keyexpr, byte* payload, UIntPtr payloadLen, byte* attachment,
            UIntPtr attachmentLen, IntPtr context);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void QueryableCallback(IntPtr query, byte* keyexpr, byte* payload, UIntPtr payloadLen,
            byte* attachment, UIntPtr attachmentLen, IntPtr context);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void GetReplyCallback(byte* keyexpr, byte* payload, UIntPtr payloadLen, byte* attachment,
            UIntPtr attachmentLen, byte isError, IntPtr context);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void GetFinishCallback(IntPtr context);

        // MARK: Session

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_open_session(byte* locator, IntPtr* outSession);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_close_session(IntPtr* session);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_get_session_id(IntPtr session, byte* outBuffer, UIntPtr bufferSize);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern byte zenoh_is_session_healthy(IntPtr session);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern UIntPtr zenoh_max_fragmented_message_size();

        // MARK: Publisher

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_declare_publisher(IntPtr session, byte* keyexpr, byte blockOnCongestion,
            IntPtr* outPublisher);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_declare_advanced_publisher(IntPtr session, byte* keyexpr, UIntPtr cacheDepth,
            ulong heartbeatMs, byte blockOnCongestion, IntPtr* outPublisher);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_publisher_put(IntPtr session, IntPtr publisher, byte* payload,
            UIntPtr payloadLen, byte* attachment, UIntPtr attachmentLen);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_publisher_matching_status(IntPtr publisher, byte* outMatching);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_undeclare_publisher(IntPtr* publisher);

        // MARK: Subscriber

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_declare_subscriber(IntPtr session, byte* keyexpr, IntPtr callback,
            IntPtr context, IntPtr* outSubscriber);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_undeclare_subscriber(IntPtr session, IntPtr* subscriber);

        // MARK: Liveliness

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_declare_liveliness_token(IntPtr session, byte* keyexpr, IntPtr* outToken);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_undeclare_liveliness_token(IntPtr session, IntPtr* token);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_liveliness_get(IntPtr session, byte* keyexpr, uint timeoutMs,
            IntPtr replyCallback, IntPtr finishCallback, IntPtr context);

        // MARK: Queryable

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_declare_queryable(IntPtr session, byte* keyexpr, IntPtr callback,
            IntPtr context, IntPtr* outQueryable);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_undeclare_queryable(IntPtr session, IntPtr* queryable);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_query_reply(IntPtr query, byte* payload, UIntPtr payloadLen,
            byte* attachment, UIntPtr attachmentLen);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_query_reply_err(IntPtr query, byte* messageUtf8, UIntPtr len);

        // MARK: Get

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_get(IntPtr session, byte* keyexpr, byte* payload, UIntPtr payloadLen,
            byte* attachment, UIntPtr attachmentLen, uint timeoutMs, IntPtr replyCallback, IntPtr finishCallback,
            IntPtr context);

        [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zenoh_get_history(IntPtr session, byte* keyexpr, byte* parameters, uint timeoutMs,
            IntPtr replyCallback, IntPtr finishCallback, IntPtr context);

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

        /// <summary>Copy <paramref name="length"/> native bytes; empty for null or zero length.</summary>
        internal static byte[] Copy(byte* data, UIntPtr length)
        {
            var n = (long)length.ToUInt64();
            if (data == null || n <= 0) return Array.Empty<byte>();
            var output = new byte[n];
            Marshal.Copy((IntPtr)data, output, 0, (int)n);
            return output;
        }

        /// <summary>Copy native bytes, or null for none (Swift's optional attachment).</summary>
        internal static byte[]? CopyOptional(byte* data, UIntPtr length) =>
            data == null || length == UIntPtr.Zero ? null : Copy(data, length);
    }
}
