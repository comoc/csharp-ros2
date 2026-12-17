// Port of swift-ros2 Sources/SwiftROS2DDS/DDSClient.swift
// The default IDDSClient implementation, over the CycloneDDS C bridge (csros2_dds).
//
// Native callbacks land in the static [MonoPInvokeCallback] methods of DDSCallbacks, whose
// delegates are rooted in static fields. Each reader's managed context travels as a GCHandle
// IntPtr, freed only after dds_bridge_destroy_reader returns; no exception ever escapes into
// native code.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using CSharpROS2.Transport;

namespace CSharpROS2.Native.Dds
{
    // MARK: - Writer handle

    /// <summary>
    /// Per-box lock serializes destroy vs. publish for the same writer so callers can use writers
    /// from multiple threads without racing destroy / write on a freed pointer. Different writers
    /// hold different locks, so parallel writes across writers stay lock-free.
    /// </summary>
    internal sealed class DDSWriterHandleBox : IDDSWriterHandle
    {
        private IntPtr _writer;
        private readonly object _lock = new object();

        internal DDSWriterHandleBox(IntPtr writer) => _writer = writer;

        public bool IsActive
        {
            get
            {
                lock (_lock) return _writer != IntPtr.Zero && DDSNative.dds_bridge_writer_is_active(_writer) != 0;
            }
        }

        internal void Close()
        {
            lock (_lock)
            {
                if (_writer == IntPtr.Zero) return;
                DDSNative.dds_bridge_destroy_writer(_writer);
                _writer = IntPtr.Zero;
            }
        }

        /// <summary>
        /// Invokes <paramref name="body"/> with the live writer pointer while holding the per-box lock so a
        /// concurrent <see cref="Close"/> cannot free it mid-call. Returns false if the writer is closed.
        /// </summary>
        internal bool WithWriter<T>(Func<IntPtr, T> body, out T result)
        {
            lock (_lock)
            {
                if (_writer == IntPtr.Zero)
                {
                    result = default!;
                    return false;
                }
                result = body(_writer);
                return true;
            }
        }
    }

    // MARK: - Reader handle

    /// <summary>The managed side of a reader's native callback context.</summary>
    internal sealed class DDSReaderContext
    {
        internal readonly Action<byte[], ulong> Handler;

        internal DDSReaderContext(Action<byte[], ulong> handler) => Handler = handler;
    }

    /// <summary>
    /// Per-box lock serializes destroy vs. <c>IsActive</c> for the same reader. The context handle is
    /// freed only after <c>dds_bridge_destroy_reader</c> returns, which blocks until any in-flight
    /// callback has returned, so a racing callback never dereferences a freed context.
    /// </summary>
    internal sealed class DDSReaderHandleBox : IDDSReaderHandle
    {
        private IntPtr _reader;
        private GCHandle _context;
        private readonly object _lock = new object();

        internal DDSReaderHandleBox(IntPtr reader, GCHandle context)
        {
            _reader = reader;
            _context = context;
        }

        public bool IsActive
        {
            get
            {
                lock (_lock) return _reader != IntPtr.Zero && DDSNative.dds_bridge_reader_is_active(_reader) != 0;
            }
        }

        internal void Close()
        {
            lock (_lock)
            {
                if (_reader != IntPtr.Zero)
                {
                    DDSNative.dds_bridge_destroy_reader(_reader);
                    _reader = IntPtr.Zero;
                }
                if (_context.IsAllocated) _context.Free();
            }
        }

        internal bool WithReader<T>(Func<IntPtr, T> body, out T result)
        {
            lock (_lock)
            {
                if (_reader == IntPtr.Zero)
                {
                    result = default!;
                    return false;
                }
                result = body(_reader);
                return true;
            }
        }
    }

    // MARK: - Discovery snapshot

    /// <summary>Collects one <c>dds_bridge_enumerate_publications</c> call's callbacks (calling thread only).</summary>
    internal sealed class DDSDiscoveryCollector
    {
        internal readonly List<DDSDiscoveredPublication> Publications = new List<DDSDiscoveredPublication>();
        internal readonly List<byte[]> Participants = new List<byte[]>();
    }

    // MARK: - DDSClient

    /// <summary>
    /// The CycloneDDS bridge client. The client-level lock serializes session lifecycle, entity
    /// creation, participant GUID and discovery reads. <see cref="WriteRawCDR"/> and
    /// <see cref="DestroyWriter"/> take only the per-writer lock, so parallel writes across writers stay
    /// unserialized while a write never races the destroy of the same writer. Callers must still ensure
    /// writers outlive the session. Thread-safe.
    /// </summary>
    internal sealed unsafe class DDSClient : IDDSClient
    {
        private IntPtr _session;
        private readonly object _lock = new object();

        public bool IsAvailable => DDSNative.dds_bridge_is_available() != 0;

        public void CreateSession(int domainId, DDSBridgeDiscoveryConfig discoveryConfig)
        {
            lock (_lock)
            {
                if (_session != IntPtr.Zero)
                    throw new DDSException(DDSErrorKind.SessionCreationFailed, "session already exists");
                if (DDSNative.dds_bridge_is_available() == 0)
                    throw new DDSException(DDSErrorKind.NotAvailable);

                string? error = null;
                var session = DDSNative.WithDiscoveryConfig(discoveryConfig, p =>
                {
                    var s = DDSNative.dds_bridge_create_session(domainId, (DDSNative.DiscoveryConfig*)p);
                    if (s == IntPtr.Zero) error = DDSNative.LastError();
                    return s;
                });
                if (session == IntPtr.Zero) throw new DDSException(DDSErrorKind.SessionCreationFailed, error);
                _session = session;
            }
        }

        public void DestroySession()
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) return;
                DDSNative.dds_bridge_destroy_session(_session);
                _session = IntPtr.Zero;
            }
        }

        public bool IsConnected()
        {
            lock (_lock) return _session != IntPtr.Zero && DDSNative.dds_bridge_session_is_connected(_session) != 0;
        }

        public string? GetSessionId()
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) return null;
                var buf = stackalloc byte[33];
                if (DDSNative.dds_bridge_get_session_id(_session, buf, (UIntPtr)33) != 0) return null;
                return DDSNative.FromUtf8(buf);
            }
        }

        public IDDSWriterHandle CreateRawWriter(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData)
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) throw new DDSException(DDSErrorKind.NotConnected);
                var cQos = DDSNative.ToNative(qos);
                var topic = DDSNative.Utf8(topicName);
                var type = DDSNative.Utf8(typeName);
                var ud = userData == null ? null : DDSNative.Utf8(userData);
                IntPtr writer;
                fixed (byte* t = topic)
                fixed (byte* ty = type)
                fixed (byte* u = ud)
                {
                    writer = DDSNative.dds_bridge_create_raw_writer(_session, t, ty, &cQos, ud == null ? null : u);
                }
                if (writer == IntPtr.Zero) throw new DDSException(DDSErrorKind.WriterCreationFailed, DDSNative.LastError());
                return new DDSWriterHandleBox(writer);
            }
        }

        public void WriteRawCDR(IDDSWriterHandle writer, byte[] data, ulong timestamp)
        {
            if (!(writer is DDSWriterHandleBox box))
                throw new DDSException(DDSErrorKind.WriteFailed, "foreign DDS writer handle");
            string? error = null;
            var written = box.WithWriter(raw =>
            {
                int rc;
                fixed (byte* p = data)
                {
                    rc = DDSNative.dds_bridge_write_raw_cdr(raw, p, (UIntPtr)data.Length, timestamp);
                }
                // The last error is thread-local: read it on the writing thread.
                if (rc != 0) error = DDSNative.LastError();
                return rc;
            }, out var code);
            if (!written) throw new DDSException(DDSErrorKind.WriteFailed, "DDS writer handle has been closed");
            if (code != 0) throw new DDSException(DDSErrorKind.WriteFailed, $"dds_bridge_write_raw_cdr={code}: {error}");
        }

        public void DestroyWriter(IDDSWriterHandle writer)
        {
            (writer as DDSWriterHandleBox)?.Close();
        }

        public int? PublicationMatchedCount(IDDSWriterHandle writer)
        {
            if (!(writer is DDSWriterHandleBox box)) return null;
            if (!box.WithWriter(w => DDSNative.dds_bridge_writer_matched_count(w), out var count) || count < 0)
                return null;
            return count;
        }

        public bool IsPublicationMatched(IDDSWriterHandle writer) => (PublicationMatchedCount(writer) ?? 0) > 0;

        public bool IsSubscriptionMatched(IDDSReaderHandle reader)
        {
            if (!(reader is DDSReaderHandleBox box)) return false;
            return box.WithReader(r => DDSNative.dds_bridge_reader_matched_count(r), out var count) && count > 0;
        }

        public byte[]? ParticipantGUID()
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) return null;
                var s = _session;
                return ReadGUID(buf => DDSNative.dds_bridge_get_participant_guid(s, buf));
            }
        }

        public byte[]? WriterGUID(IDDSWriterHandle writer)
        {
            if (!(writer is DDSWriterHandleBox box)) return null;
            return box.WithWriter(w => ReadGUID(buf => DDSNative.dds_bridge_writer_get_guid(w, buf)), out var guid)
                ? guid : null;
        }

        public byte[]? ReaderGUID(IDDSReaderHandle reader)
        {
            if (!(reader is DDSReaderHandleBox box)) return null;
            return box.WithReader(r => ReadGUID(buf => DDSNative.dds_bridge_reader_get_guid(r, buf)), out var guid)
                ? guid : null;
        }

        private delegate int GuidQuery(byte* buffer);

        /// <summary>Runs a bridge GUID query into a fresh 16-byte buffer.</summary>
        private static byte[]? ReadGUID(GuidQuery query)
        {
            var guid = new byte[DDSNative.GuidSize];
            int rc;
            fixed (byte* p = guid) rc = query(p);
            return rc == 0 ? guid : null;
        }

        /// <summary>
        /// Reads the builtin <c>DCPSPublication</c> and <c>DCPSParticipant</c> topics through the bridge.
        /// Holds the client lock, so it never races <see cref="DestroySession"/>; the bridge calls back
        /// synchronously and the callbacks only append to the collector.
        /// </summary>
        public DDSDiscoverySnapshot DiscoverySnapshot()
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) throw new DDSException(DDSErrorKind.NotConnected);
                var collector = new DDSDiscoveryCollector();
                var handle = GCHandle.Alloc(collector);
                int rc;
                try
                {
                    rc = DDSNative.dds_bridge_enumerate_publications(_session, DDSCallbacks.PublicationPtr,
                        DDSCallbacks.ParticipantPtr, GCHandle.ToIntPtr(handle));
                }
                finally
                {
                    handle.Free();
                }
                if (rc != 0) throw new DDSException(DDSErrorKind.DiscoveryFailed, DDSNative.LastError());
                return new DDSDiscoverySnapshot(collector.Publications, collector.Participants);
            }
        }

        public IDDSReaderHandle CreateRawReader(string topicName, string typeName, DDSBridgeQoSConfig qos,
            string? userData, Action<byte[], ulong> handler)
        {
            var (reader, context) = CreateRawReaderLocked(topicName, typeName, qos, userData, handler);
            // Outside the client lock, so a handler that calls back into the client cannot deadlock on it.
            // Nothing else holds the handle yet, so it cannot be closed here.
            DDSNative.dds_bridge_drain_reader(reader);
            return new DDSReaderHandleBox(reader, context);
        }

        private (IntPtr Reader, GCHandle Context) CreateRawReaderLocked(string topicName, string typeName,
            DDSBridgeQoSConfig qos, string? userData, Action<byte[], ulong> handler)
        {
            lock (_lock)
            {
                if (_session == IntPtr.Zero) throw new DDSException(DDSErrorKind.NotConnected);
                var cQos = DDSNative.ToNative(qos);
                var context = GCHandle.Alloc(new DDSReaderContext(handler));
                var topic = DDSNative.Utf8(topicName);
                var type = DDSNative.Utf8(typeName);
                var ud = userData == null ? null : DDSNative.Utf8(userData);
                IntPtr reader;
                fixed (byte* t = topic)
                fixed (byte* ty = type)
                fixed (byte* u = ud)
                {
                    reader = DDSNative.dds_bridge_create_raw_reader(_session, t, ty, &cQos, ud == null ? null : u,
                        DDSCallbacks.DataPtr, GCHandle.ToIntPtr(context));
                }
                if (reader == IntPtr.Zero)
                {
                    var error = DDSNative.LastError();
                    context.Free();
                    throw new DDSException(DDSErrorKind.ReaderCreationFailed, error);
                }
                return (reader, context);
            }
        }

        public void DestroyReader(IDDSReaderHandle reader)
        {
            (reader as DDSReaderHandleBox)?.Close();
        }

        // MARK: - Test support

        /// <summary>Test support: <c>dds_bridge_test_create_raw_domain</c>.</summary>
        internal static int TestCreateRawDomain(int domainId) => DDSNative.dds_bridge_test_create_raw_domain(domainId);

        /// <summary>Test support: <c>dds_bridge_test_delete_raw_domain</c>.</summary>
        internal static int TestDeleteRawDomain(int handle) => DDSNative.dds_bridge_test_delete_raw_domain(handle);
    }

    // MARK: - Native callbacks

    /// <summary>
    /// The static entry points native code calls. Their delegates live in static fields so the GC never
    /// collects them; exceptions are caught and reported, never propagated into native code.
    /// </summary>
    internal static unsafe class DDSCallbacks
    {
        private static readonly DDSNative.DataCallback DataDelegate = OnData;
        private static readonly DDSNative.PublicationCallback PublicationDelegate = OnPublication;
        private static readonly DDSNative.ParticipantCallback ParticipantDelegate = OnParticipant;

        internal static readonly IntPtr DataPtr = Marshal.GetFunctionPointerForDelegate(DataDelegate);
        internal static readonly IntPtr PublicationPtr = Marshal.GetFunctionPointerForDelegate(PublicationDelegate);
        internal static readonly IntPtr ParticipantPtr = Marshal.GetFunctionPointerForDelegate(ParticipantDelegate);

        private static void Report(string where, Exception e) =>
            Trace.TraceError($"csharp-ros2: exception in dds {where} callback: {e}");

        [AOT.MonoPInvokeCallback(typeof(DDSNative.DataCallback))]
        private static void OnData(byte* cdrData, UIntPtr cdrLen, ulong timestampNs, IntPtr context)
        {
            try
            {
                if (context == IntPtr.Zero) return;
                if (!(GCHandle.FromIntPtr(context).Target is DDSReaderContext ctx)) return;
                ctx.Handler(DDSNative.Copy(cdrData, cdrLen), timestampNs);
            }
            catch (Exception e)
            {
                Report("reader", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(DDSNative.PublicationCallback))]
        private static void OnPublication(DDSNative.PublicationInfo* info, IntPtr context)
        {
            try
            {
                if (info == null || context == IntPtr.Zero || info->TopicName == null || info->TypeName == null) return;
                if (!(GCHandle.FromIntPtr(context).Target is DDSDiscoveryCollector collector)) return;
                DDSDiscoveredPublication.ReliabilityKind reliability;
                switch (info->Reliability)
                {
                    case DDSNative.DiscoveredReliabilityReliable:
                        reliability = DDSDiscoveredPublication.ReliabilityKind.Reliable;
                        break;
                    case DDSNative.DiscoveredReliabilityBestEffort:
                        reliability = DDSDiscoveredPublication.ReliabilityKind.BestEffort;
                        break;
                    default:
                        reliability = DDSDiscoveredPublication.ReliabilityKind.Unknown;
                        break;
                }
                DDSDiscoveredPublication.DurabilityKind durability;
                switch (info->Durability)
                {
                    case DDSNative.DiscoveredDurabilityVolatile:
                        durability = DDSDiscoveredPublication.DurabilityKind.Volatile;
                        break;
                    case DDSNative.DiscoveredDurabilityTransientLocal:
                        durability = DDSDiscoveredPublication.DurabilityKind.TransientLocal;
                        break;
                    case DDSNative.DiscoveredDurabilityTransient:
                        durability = DDSDiscoveredPublication.DurabilityKind.Transient;
                        break;
                    case DDSNative.DiscoveredDurabilityPersistent:
                        durability = DDSDiscoveredPublication.DurabilityKind.Persistent;
                        break;
                    default:
                        durability = DDSDiscoveredPublication.DurabilityKind.Unknown;
                        break;
                }
                collector.Publications.Add(new DDSDiscoveredPublication(
                    DDSNative.CopyGuid(info->EndpointGuid), DDSNative.CopyGuid(info->ParticipantGuid),
                    DDSNative.FromUtf8(info->TopicName), DDSNative.FromUtf8(info->TypeName), reliability, durability));
            }
            catch (Exception e)
            {
                Report("publication", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(DDSNative.ParticipantCallback))]
        private static void OnParticipant(byte* guid, IntPtr context)
        {
            try
            {
                if (context == IntPtr.Zero) return;
                if (!(GCHandle.FromIntPtr(context).Target is DDSDiscoveryCollector collector)) return;
                collector.Participants.Add(DDSNative.CopyGuid(guid));
            }
            catch (Exception e)
            {
                Report("participant", e);
            }
        }
    }
}
