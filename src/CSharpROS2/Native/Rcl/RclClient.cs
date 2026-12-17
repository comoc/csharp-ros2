// Port of swift-ros2 Sources/SwiftROS2RCL/RclClient.swift
// Concrete IRclClient over the csros2_rcl C bridge (rcl_bridge.h). Windows (and any non-Apple
// platform) is the runtime-rmw configuration of swift-ros2's Linux build: the rmw is selected
// per context from the transport type through RMW_IMPLEMENTATION. The Apple-only baked
// zenoh-rmw variant (SWIFT_ROS2_RCL_RMW_ZENOH: synthesized ament prefix,
// RmwZenohDefaultConfig) is not ported; the ROS install's own AMENT_PREFIX_PATH is used.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using CSharpROS2.Transport;
using CSharpROS2.Wire;

namespace CSharpROS2.Native.Rcl
{
    // MARK: - Handles

    internal sealed class RclNodeBox : IRclNodeHandle
    {
        internal readonly IntPtr Ptr;
        internal RclNodeBox(IntPtr ptr) => Ptr = ptr;
    }

    /// <summary>Collects the publishers <c>crcl_graph_snapshot</c> reports (synchronous callback).</summary>
    internal sealed class RclGraphCollector
    {
        internal readonly List<RclGraphPublisherRecord> Records = new List<RclGraphPublisherRecord>();
    }

    /// <summary>Per-box lock serializes destroy vs. publish on the same publisher pointer.</summary>
    internal sealed class RclPublisherBox : IRclPublisherHandle
    {
        private IntPtr _ptr;
        private readonly object _lock = new object();

        internal RclPublisherBox(IntPtr ptr) => _ptr = ptr;

        public bool IsActive
        {
            get { lock (_lock) return _ptr != IntPtr.Zero; }
        }

        public void Close()
        {
            lock (_lock)
            {
                if (_ptr == IntPtr.Zero) return;
                RclNative.crcl_publisher_destroy(_ptr);
                _ptr = IntPtr.Zero;
            }
        }

        /// <summary>Runs <paramref name="body"/> under the lock; null when closed.</summary>
        internal int? WithPtr(Func<IntPtr, int> body)
        {
            lock (_lock)
            {
                if (_ptr == IntPtr.Zero) return null;
                return body(_ptr);
            }
        }
    }

    /// <summary>
    /// Route-(b) publisher handle for non-bundled (registry-miss) types: a raw-CDR writer on a
    /// sibling CycloneDDS participant, below rmw. Per-box lock serializes destroy vs. write.
    /// </summary>
    internal sealed unsafe class RclRawPublisherBox : IRclPublisherHandle
    {
        private readonly IntPtr _writer;
        private readonly object _lock = new object();
        private bool _closed;

        internal RclRawPublisherBox(IntPtr writer) => _writer = writer;

        public bool IsActive
        {
            get { lock (_lock) return !_closed; }
        }

        public void Close()
        {
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                RclNative.dds_bridge_destroy_writer(_writer);
            }
        }

        /// <summary>The write status (0 success, negative failure), or null when closed.</summary>
        internal int? Write(byte[] data)
        {
            lock (_lock)
            {
                if (_closed) return null;
                if (data.Length == 0) return -1;
                fixed (byte* p = data)
                {
                    // 0 => CycloneDDS source-stamps the sample.
                    return RclNative.dds_bridge_write_raw_cdr(_writer, p, (UIntPtr)data.Length, 0);
                }
            }
        }

        internal int? MatchedCount()
        {
            lock (_lock)
            {
                if (_closed) return null;
                var n = RclNative.dds_bridge_writer_matched_count(_writer);
                return n >= 0 ? n : (int?)null;
            }
        }
    }

    /// <summary>
    /// Base of the wait-thread entity boxes: the native pointer plus the GCHandle of the callback
    /// context. The context is freed only after the C destroy returned (it joins the wait thread),
    /// and leaks with the entity when the destroy is refused (negative return).
    /// </summary>
    internal abstract class RclCallbackBox
    {
        private IntPtr _ptr;
        private GCHandle _context;
        private readonly object _lock = new object();

        protected RclCallbackBox(IntPtr ptr, GCHandle context)
        {
            _ptr = ptr;
            _context = context;
        }

        public bool IsActive
        {
            get { lock (_lock) return _ptr != IntPtr.Zero; }
        }

        internal int? WithPtr(Func<IntPtr, int> body)
        {
            lock (_lock)
            {
                if (_ptr == IntPtr.Zero) return null;
                return body(_ptr);
            }
        }

        protected abstract int Destroy(IntPtr ptr);

        internal void Close()
        {
            lock (_lock)
            {
                if (_ptr != IntPtr.Zero)
                {
                    var rc = Destroy(_ptr);
                    _ptr = IntPtr.Zero;
                    if (rc < 0)
                    {
                        // Refused destroy (self-destroy from the callback, or a failed join): the
                        // wait thread may still call back, so the context leaks with the entity.
                        _context = default;
                        return;
                    }
                }
                if (_context.IsAllocated)
                {
                    _context.Free();
                    _context = default;
                }
            }
        }
    }

    internal sealed class RclSubscriptionBox : RclCallbackBox, IRclSubscriptionHandle
    {
        internal RclSubscriptionBox(IntPtr ptr, GCHandle context) : base(ptr, context) { }
        protected override int Destroy(IntPtr ptr) => RclNative.crcl_subscription_destroy(ptr);
    }

    /// <summary>Route-(b) subscription handle (raw-CDR reader on the sibling participant).</summary>
    internal sealed class RclRawSubscriptionBox : IRclSubscriptionHandle
    {
        private IntPtr _reader;
        private GCHandle _context;
        private readonly object _lock = new object();

        internal RclRawSubscriptionBox(IntPtr reader, GCHandle context)
        {
            _reader = reader;
            _context = context;
        }

        public bool IsActive
        {
            get
            {
                lock (_lock) return _reader != IntPtr.Zero && RclNative.dds_bridge_reader_is_active(_reader) != 0;
            }
        }

        internal void Close()
        {
            lock (_lock)
            {
                if (_reader != IntPtr.Zero)
                {
                    // Blocks until any in-flight listener callback returns.
                    RclNative.dds_bridge_destroy_reader(_reader);
                    _reader = IntPtr.Zero;
                }
                if (_context.IsAllocated)
                {
                    _context.Free();
                    _context = default;
                }
            }
        }
    }

    internal sealed class RclServiceBox : RclCallbackBox, IRclServiceHandle
    {
        internal RclServiceBox(IntPtr ptr, GCHandle context) : base(ptr, context) { }
        protected override int Destroy(IntPtr ptr) => RclNative.crcl_service_destroy(ptr);
    }

    internal sealed class RclServiceClientBox : RclCallbackBox, IRclClientHandle
    {
        internal RclServiceClientBox(IntPtr ptr, GCHandle context) : base(ptr, context) { }
        protected override int Destroy(IntPtr ptr) => RclNative.crcl_client_destroy(ptr);
    }

    internal sealed class RclActionServerBox : RclCallbackBox, IRclActionServerHandle
    {
        internal RclActionServerBox(IntPtr ptr, GCHandle context) : base(ptr, context) { }
        protected override int Destroy(IntPtr ptr) => RclNative.crcl_action_server_destroy(ptr);
    }

    internal sealed class RclActionClientBox : RclCallbackBox, IRclActionClientHandle
    {
        internal RclActionClientBox(IntPtr ptr, GCHandle context) : base(ptr, context) { }
        protected override int Destroy(IntPtr ptr) => RclNative.crcl_action_client_destroy(ptr);
    }

    // MARK: - Callback contexts and entry points

    internal sealed class RclSubscriptionContext
    {
        internal readonly Action<byte[], ulong> Handler;
        internal RclSubscriptionContext(Action<byte[], ulong> handler) => Handler = handler;
    }

    internal sealed class RclServiceContext
    {
        internal readonly Action<byte[], byte[]> OnRequest;
        internal RclServiceContext(Action<byte[], byte[]> onRequest) => OnRequest = onRequest;
    }

    internal sealed class RclServiceClientContext
    {
        internal readonly Action<long, byte[]> OnResponse;
        internal RclServiceClientContext(Action<long, byte[]> onResponse) => OnResponse = onResponse;
    }

    /// <summary>
    /// The static entry points native code calls. Delegates live in static fields so the GC never
    /// collects them; exceptions are caught and reported, never propagated into native code.
    /// </summary>
    internal static unsafe class RclCallbacks
    {
        private static readonly RclNative.TakeCallback TakeDelegate = OnTake;
        private static readonly RclNative.RequestCallback RequestDelegate = OnRequest;
        private static readonly RclNative.ResponseCallback ResponseDelegate = OnResponse;
        private static readonly RclNative.ActionServerCallback ActionServerDelegate = OnActionServer;
        private static readonly RclNative.ActionClientCallback ActionClientDelegate = OnActionClient;
        private static readonly RclNative.GraphPublisherCallback GraphPublisherDelegate = OnGraphPublisher;
        private static readonly RclNative.DdsDataCallback RawReaderDelegate = OnRawReaderSample;

        internal static readonly IntPtr TakePtr = Marshal.GetFunctionPointerForDelegate(TakeDelegate);
        internal static readonly IntPtr RequestPtr = Marshal.GetFunctionPointerForDelegate(RequestDelegate);
        internal static readonly IntPtr ResponsePtr = Marshal.GetFunctionPointerForDelegate(ResponseDelegate);
        internal static readonly IntPtr ActionServerPtr = Marshal.GetFunctionPointerForDelegate(ActionServerDelegate);
        internal static readonly IntPtr ActionClientPtr = Marshal.GetFunctionPointerForDelegate(ActionClientDelegate);
        internal static readonly IntPtr GraphPublisherPtr = Marshal.GetFunctionPointerForDelegate(GraphPublisherDelegate);
        internal static readonly IntPtr RawReaderPtr = Marshal.GetFunctionPointerForDelegate(RawReaderDelegate);

        private static void Report(string where, Exception e) =>
            Trace.TraceError($"csharp-ros2: exception in rcl {where} callback: {e}");

        private static T? Target<T>(IntPtr ctx) where T : class =>
            ctx == IntPtr.Zero ? null : GCHandle.FromIntPtr(ctx).Target as T;

        [AOT.MonoPInvokeCallback(typeof(RclNative.TakeCallback))]
        private static void OnTake(IntPtr ctx, byte* buf, UIntPtr len, long sourceTimestampNs)
        {
            try
            {
                var c = Target<RclSubscriptionContext>(ctx);
                c?.Handler(RclNative.Copy(buf, len), sourceTimestampNs > 0 ? (ulong)sourceTimestampNs : 0);
            }
            catch (Exception e)
            {
                Report("subscription", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.DdsDataCallback))]
        private static void OnRawReaderSample(byte* cdrData, UIntPtr cdrLen, ulong timestampNs, IntPtr context)
        {
            try
            {
                var c = Target<RclSubscriptionContext>(context);
                c?.Handler(RclNative.Copy(cdrData, cdrLen), timestampNs);
            }
            catch (Exception e)
            {
                Report("raw reader", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.RequestCallback))]
        private static void OnRequest(IntPtr ctx, byte* requestId, byte* buf, UIntPtr len)
        {
            try
            {
                if (requestId == null) return;
                var c = Target<RclServiceContext>(ctx);
                c?.OnRequest(RclNative.Copy(buf, len), RclNative.Copy(requestId, (UIntPtr)RclNative.RequestIdSize));
            }
            catch (Exception e)
            {
                Report("service", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.ResponseCallback))]
        private static void OnResponse(IntPtr ctx, long sequenceNumber, byte* buf, UIntPtr len)
        {
            try
            {
                var c = Target<RclServiceClientContext>(ctx);
                c?.OnResponse(sequenceNumber, RclNative.Copy(buf, len));
            }
            catch (Exception e)
            {
                Report("service client", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.ActionServerCallback))]
        private static void OnActionServer(IntPtr ctx, int role, byte* requestId, byte* buf, UIntPtr len)
        {
            try
            {
                if (requestId == null) return;
                var c = Target<RclActionServerCallbacks>(ctx);
                if (c == null) return;
                var blob = RclNative.Copy(requestId, (UIntPtr)RclNative.RequestIdSize);
                var payload = RclNative.Copy(buf, len);
                switch (role)
                {
                    case RclNative.ActionServerGoalRequest:
                        c.OnGoalRequest(payload, blob);
                        break;
                    case RclNative.ActionServerCancelRequest:
                        c.OnCancelRequest(payload, blob);
                        break;
                    case RclNative.ActionServerResultRequest:
                        c.OnResultRequest(payload, blob);
                        break;
                }
            }
            catch (Exception e)
            {
                Report("action server", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.ActionClientCallback))]
        private static void OnActionClient(IntPtr ctx, int role, long sequenceNumber, byte* buf, UIntPtr len)
        {
            try
            {
                var c = Target<RclActionClientCallbacks>(ctx);
                if (c == null) return;
                if (role == RclNative.ActionClientStatus)
                {
                    c.OnStatus(RclClient.ParseStatusRecords(RclNative.Copy(buf, len)));
                    return;
                }
                var payload = RclNative.Copy(buf, len);
                switch (role)
                {
                    case RclNative.ActionClientGoalResponse:
                        c.OnGoalResponse(sequenceNumber, payload);
                        break;
                    case RclNative.ActionClientCancelResponse:
                        c.OnCancelResponse(sequenceNumber, payload);
                        break;
                    case RclNative.ActionClientResultResponse:
                        c.OnResultResponse(sequenceNumber, payload);
                        break;
                    case RclNative.ActionClientFeedback:
                        c.OnFeedback(payload);
                        break;
                }
            }
            catch (Exception e)
            {
                Report("action client", e);
            }
        }

        [AOT.MonoPInvokeCallback(typeof(RclNative.GraphPublisherCallback))]
        private static void OnGraphPublisher(IntPtr ctx, byte* topicName, byte* topicType, int reliability,
            int durability, byte* nodeName, byte* nodeNamespace)
        {
            try
            {
                if (topicName == null) return;
                var c = Target<RclGraphCollector>(ctx);
                c?.Records.Add(new RclGraphPublisherRecord(
                    RclNative.FromUtf8(topicName), RclNative.FromUtf8(topicType), reliability, durability,
                    RclNative.FromUtf8(nodeName), RclNative.FromUtf8(nodeNamespace)));
            }
            catch (Exception e)
            {
                Report("graph", e);
            }
        }
    }

    // MARK: - Client

    /// <summary>
    /// Concrete <see cref="IRclClient"/> wrapping the csros2_rcl C FFI.
    /// </summary>
    /// <remarks>
    /// Thread-safety: the context pointer is read/written under a lock. <c>crcl_context_create</c>
    /// runs outside the lock; a second <see cref="CreateContext"/> fails with <c>AlreadyConnected</c>.
    /// The callback context of each wait-thread entity is freed only after its C destroy returned
    /// (which joins the wait thread). The process-global env slots the rmw reads once at first
    /// participant (CYCLONEDDS_URI, ZENOH_SESSION_CONFIG_URI / ZENOH_ROUTER_CHECK_ATTEMPTS,
    /// RMW_IMPLEMENTATION) are saved by the first live holder and restored by the last, under
    /// static locks.
    /// </remarks>
    internal sealed unsafe class RclClient : IRclClient
    {
        private IntPtr _ctx;
        private readonly object _lock = new object();

        private static readonly object EnvLock = new object();
        private static (bool Captured, string? Value) _cycloneDDSURISaved;
        private static int _cycloneDDSURIRefCount;
        private bool _cycloneDDSURIHeld;

        private static readonly object RmwEnvLock = new object();
        private static (bool Captured, string? Value) _rmwEnvSaved;
        private static int _rmwEnvRefCount;
        private bool _rmwEnvHeld;

        private static readonly object ZenohEnvLock = new object();
        private static (bool Captured, string? Value) _zenohSessionConfigURISaved;
        private static (bool Captured, string? Value) _zenohRouterCheckAttemptsSaved;
        private static int _zenohEnvRefCount;
        private static readonly List<string> ZenohLiveConfigFiles = new List<string>();
        private bool _zenohEnvHeld;

        /// <summary>Route-(b) sibling-participant session, created on the first non-bundled entity.</summary>
        private IntPtr _rawSession;
        private int _ctxDomainId;
        private IReadOnlyList<string> _ctxUnicastPeerAddresses = Array.Empty<string>();
        private string? _ctxNetworkInterface;
        private bool _ctxTransportIsZenoh;

        /// <summary>
        /// Whether csros2_rcl (and the ROS 2 DLLs it links) can be loaded: the runtime counterpart of
        /// Swift's compile-time SWIFT_ROS2_RCL. Probed once with a side-effect-free call.
        /// </summary>
        public bool IsAvailable => Availability.Value;

        private static readonly Lazy<bool> Availability = new Lazy<bool>(() =>
        {
            try
            {
                RclNative.crcl_last_error();
                return true;
            }
            catch (DllNotFoundException)
            {
                return false;
            }
            catch (EntryPointNotFoundException)
            {
                return false;
            }
            catch (BadImageFormatException)
            {
                return false;
            }
        });

        // MARK: Discovery / session env

        /// <summary>
        /// The CycloneDDS domain-config XML from the shared DDS bridge builder (byte-identical to the
        /// wire DDS path). Pure: no env, no DDS runtime. Null on OOM.
        /// </summary>
        internal string? MakeDiscoveryURIXML(int domainId, IReadOnlyList<string> unicastPeerAddresses,
            string? networkInterface)
        {
            using (var cfg = new DiscoveryConfigScope(unicastPeerAddresses, networkInterface))
            {
                var config = cfg.Config;
                var xml = RclNative.dds_bridge_build_domain_config_xml(domainId, &config);
                if (xml == null) return null;
                try
                {
                    return RclNative.FromUtf8(xml);
                }
                finally
                {
                    RclNative.dds_bridge_free_string(xml);
                }
            }
        }

        /// <summary>
        /// A minimal Zenoh client session config (json5) connecting to <paramref name="locator"/>, with
        /// multicast scouting disabled. ZENOH_SESSION_CONFIG_URI replaces rmw_zenoh's default config
        /// wholesale, so the default's <c>timestamping</c> block is repeated (rmw_zenoh_cpp's
        /// publishers need it).
        /// </summary>
        internal string MakeZenohSessionConfigJSON5(string locator) =>
            "{\n" +
            "  mode: \"client\",\n" +
            "  connect: {\n" +
            $"    endpoints: [\"{locator}\"],\n" +
            "  },\n" +
            "  scouting: {\n" +
            "    multicast: {\n" +
            "      enabled: false,\n" +
            "    },\n" +
            "  },\n" +
            "  timestamping: {\n" +
            "    enabled: { router: true, peer: true, client: true },\n" +
            "    drop_future_timestamp: false,\n" +
            "  },\n" +
            "}";

        /// <summary>True if <paramref name="locator"/> can be embedded verbatim in the json5 string literal.</summary>
        internal static bool IsEmbeddableZenohLocator(string locator)
        {
            foreach (var ch in locator)
            {
                if (ch == '"' || ch == '\\' || ch < 0x20) return false;
            }
            return true;
        }

        /// <summary>
        /// Export the discovery XML as CYCLONEDDS_URI (saving the prior value) when discovery is
        /// non-default. Returns true if it set the env.
        /// </summary>
        internal bool ApplyDiscoveryEnv(int domainId, IReadOnlyList<string> unicastPeerAddresses, string? networkInterface)
        {
            if (unicastPeerAddresses.Count == 0 && networkInterface == null) return false;
            var xml = MakeDiscoveryURIXML(domainId, unicastPeerAddresses, networkInterface);
            if (xml == null) return false;
            lock (EnvLock)
            {
                if (_cycloneDDSURIRefCount == 0) _cycloneDDSURISaved = (true, NativeEnvironment.Get("CYCLONEDDS_URI"));
                _cycloneDDSURIRefCount += 1;
                _cycloneDDSURIHeld = true;
                NativeEnvironment.Set("CYCLONEDDS_URI", xml);
            }
            return true;
        }

        private static void RestoreEnvSlotLocked(ref (bool Captured, string? Value) saved, string name)
        {
            if (!saved.Captured) return;
            var prior = saved.Value;
            saved = (false, null);
            NativeEnvironment.Set(name, prior);
        }

        /// <summary>Drop this instance's hold on CYCLONEDDS_URI; the last holder restores it.</summary>
        internal void RestoreDiscoveryEnv()
        {
            lock (EnvLock)
            {
                if (!_cycloneDDSURIHeld) return;
                _cycloneDDSURIHeld = false;
                _cycloneDDSURIRefCount -= 1;
                if (_cycloneDDSURIRefCount == 0) RestoreEnvSlotLocked(ref _cycloneDDSURISaved, "CYCLONEDDS_URI");
            }
        }

        /// <summary>
        /// Write the Zenoh session config to a unique temp file and export ZENOH_SESSION_CONFIG_URI
        /// (+ ZENOH_ROUTER_CHECK_ATTEMPTS=1). Returns false if the file could not be written.
        /// </summary>
        internal bool ApplyZenohSessionEnv(string locator)
        {
            var json5 = MakeZenohSessionConfigJSON5(locator);
            var path = Path.Combine(Path.GetTempPath(), $"swift-ros2-zenoh-{Guid.NewGuid().ToString().ToUpperInvariant()}.json5");
            try
            {
                File.WriteAllText(path, json5, new System.Text.UTF8Encoding(false));
            }
            catch
            {
                return false;
            }
            lock (ZenohEnvLock)
            {
                if (_zenohEnvRefCount == 0)
                {
                    _zenohSessionConfigURISaved = (true, NativeEnvironment.Get("ZENOH_SESSION_CONFIG_URI"));
                    _zenohRouterCheckAttemptsSaved = (true, NativeEnvironment.Get("ZENOH_ROUTER_CHECK_ATTEMPTS"));
                }
                _zenohEnvRefCount += 1;
                _zenohEnvHeld = true;
                ZenohLiveConfigFiles.Add(path);
                NativeEnvironment.Set("ZENOH_SESSION_CONFIG_URI", path);
                // Check for the router once, then continue: context creation must not block when the
                // router is briefly unreachable.
                NativeEnvironment.Set("ZENOH_ROUTER_CHECK_ATTEMPTS", "1");
            }
            return true;
        }

        /// <summary>Drop this instance's hold on the Zenoh env slots; the last holder restores them.</summary>
        internal void RestoreZenohSessionEnv()
        {
            lock (ZenohEnvLock)
            {
                if (!_zenohEnvHeld) return;
                _zenohEnvHeld = false;
                _zenohEnvRefCount -= 1;
                if (_zenohEnvRefCount != 0) return;
                RestoreEnvSlotLocked(ref _zenohSessionConfigURISaved, "ZENOH_SESSION_CONFIG_URI");
                RestoreEnvSlotLocked(ref _zenohRouterCheckAttemptsSaved, "ZENOH_ROUTER_CHECK_ATTEMPTS");
                foreach (var f in ZenohLiveConfigFiles)
                {
                    try
                    {
                        File.Delete(f);
                    }
                    catch
                    {
                    }
                }
                ZenohLiveConfigFiles.Clear();
            }
        }

        /// <summary>
        /// Select the process rmw (RMW_IMPLEMENTATION): Zenoh => rmw_zenoh_cpp, DDS / RCL =>
        /// rmw_cyclonedds_cpp. The first live context captures the prior value; the last restores it.
        /// </summary>
        internal void ApplyRmwImplementationEnv(bool zenoh)
        {
            lock (RmwEnvLock)
            {
                if (_rmwEnvRefCount == 0) _rmwEnvSaved = (true, NativeEnvironment.Get("RMW_IMPLEMENTATION"));
                _rmwEnvRefCount += 1;
                _rmwEnvHeld = true;
                NativeEnvironment.Set("RMW_IMPLEMENTATION", zenoh ? "rmw_zenoh_cpp" : "rmw_cyclonedds_cpp");
            }
        }

        internal void RestoreRmwImplementationEnv()
        {
            lock (RmwEnvLock)
            {
                if (!_rmwEnvHeld) return;
                _rmwEnvHeld = false;
                _rmwEnvRefCount -= 1;
                if (_rmwEnvRefCount != 0) return;
                RestoreEnvSlotLocked(ref _rmwEnvSaved, "RMW_IMPLEMENTATION");
            }
        }

        // MARK: Context / node

        public void CreateContext(int domainId, TransportType transportType, IReadOnlyList<string> unicastPeerAddresses,
            string? networkInterface, string? zenohRouterLocator)
        {
            lock (_lock)
            {
                if (_ctx != IntPtr.Zero) throw TransportException.AlreadyConnected();
                _ctxDomainId = domainId;
                _ctxUnicastPeerAddresses = unicastPeerAddresses;
                _ctxNetworkInterface = networkInterface;
                _ctxTransportIsZenoh = transportType == TransportType.Zenoh;
            }
            // The rmw comes from the transport TYPE (authoritative), not the locator.
            ApplyRmwImplementationEnv(transportType == TransportType.Zenoh);
            var appliedDiscoveryEnv = ApplyDiscoveryEnv(domainId, unicastPeerAddresses, networkInterface);
            if (zenohRouterLocator != null)
            {
                if (!IsEmbeddableZenohLocator(zenohRouterLocator))
                {
                    if (appliedDiscoveryEnv) RestoreDiscoveryEnv();
                    RestoreRmwImplementationEnv();
                    throw TransportException.InvalidConfiguration(
                        "Zenoh router locator cannot be embedded in the session config "
                        + $"(contains a quote, backslash, or control character): {zenohRouterLocator}");
                }
                if (!ApplyZenohSessionEnv(zenohRouterLocator))
                {
                    if (appliedDiscoveryEnv) RestoreDiscoveryEnv();
                    RestoreRmwImplementationEnv();
                    throw TransportException.ConnectionFailed(
                        $"failed to write the Zenoh session config for locator {zenohRouterLocator}");
                }
            }
            IntPtr c;
            try
            {
                c = RclNative.crcl_context_create((UIntPtr)(uint)domainId);
            }
            catch
            {
                // DllNotFoundException and the like: undo the env like a failed create.
                if (appliedDiscoveryEnv) RestoreDiscoveryEnv();
                RestoreRmwImplementationEnv();
                RestoreZenohSessionEnv();
                throw;
            }
            if (c == IntPtr.Zero)
            {
                var error = RclNative.LastError();
                if (appliedDiscoveryEnv) RestoreDiscoveryEnv();
                RestoreRmwImplementationEnv();
                RestoreZenohSessionEnv();
                throw TransportException.ConnectionFailed(error);
            }
            lock (_lock) _ctx = c;
        }

        public void DestroyContext()
        {
            IntPtr c, rs;
            lock (_lock)
            {
                c = _ctx;
                _ctx = IntPtr.Zero;
                rs = _rawSession;
                _rawSession = IntPtr.Zero;
            }
            if (rs != IntPtr.Zero) RclNative.dds_bridge_destroy_session(rs);
            if (c != IntPtr.Zero) RclNative.crcl_context_destroy(c);
            RestoreDiscoveryEnv();
            RestoreZenohSessionEnv();
            RestoreRmwImplementationEnv();
        }

        public IRclNodeHandle CreateNode(string name, string @namespace)
        {
            IntPtr c;
            lock (_lock) c = _ctx;
            if (c == IntPtr.Zero) throw TransportException.NotConnected();
            IntPtr n;
            fixed (byte* pn = RclNative.Utf8(name))
            fixed (byte* pns = RclNative.Utf8(@namespace))
            {
                n = RclNative.crcl_node_create(c, pn, pns);
            }
            if (n == IntPtr.Zero) throw TransportException.ConnectionFailed(RclNative.LastError());
            return new RclNodeBox(n);
        }

        public void DestroyNode(IRclNodeHandle node)
        {
            if (node is RclNodeBox b) RclNative.crcl_node_destroy(b.Ptr);
        }

        public IReadOnlyList<RclGraphPublisherRecord> GraphPublishers(IRclNodeHandle node)
        {
            if (!(node is RclNodeBox b))
                throw TransportException.InvalidConfiguration("graphPublishers: not a node of this client");
            var collector = new RclGraphCollector();
            var handle = GCHandle.Alloc(collector);
            int ret;
            try
            {
                ret = RclNative.crcl_graph_snapshot(b.Ptr, RclCallbacks.GraphPublisherPtr, GCHandle.ToIntPtr(handle));
            }
            finally
            {
                handle.Free();
            }
            if (ret != 0) throw TransportException.SessionUnhealthy($"rcl graph query failed: {RclNative.LastError()}");
            return collector.Records;
        }

        // MARK: Registry gates

        /// <summary>True if <paramref name="typeName"/> is in the bundled marshal registry (route a).</summary>
        internal static bool ResolvesTypesupport(string typeName)
        {
            fixed (byte* p = RclNative.Utf8(typeName))
            {
                return RclNative.crcl_marshal_resolve_typesupport(p) != IntPtr.Zero;
            }
        }

        /// <summary>
        /// Fail-loud gate for zenoh-backed rcl graphs: the route-(b) fallback is CycloneDDS-only and
        /// unreachable through rmw_zenoh, so an unbundled type must throw instead.
        /// </summary>
        internal static void RequireBundledTypesupport(string typeName)
        {
            if (ResolvesTypesupport(typeName)) return;
            throw TransportException.UnsupportedFeature(
                $"type {typeName} has no bundled typesupport; the raw-CDR fallback is "
                + "CycloneDDS-only and unreachable via rmw_zenoh — bundle the type or "
                + "use the .dds transport");
        }

        /// <summary>True if <paramref name="srvTypeName"/> is in the bundled service registry.</summary>
        internal static bool ResolvesServiceTypesupport(string srvTypeName)
        {
            fixed (byte* p = RclNative.Utf8(srvTypeName))
            {
                return RclNative.crcl_srv_registry_lookup(p) != IntPtr.Zero;
            }
        }

        /// <summary>Services have no raw-CDR fallback on any rmw.</summary>
        internal static void RequireBundledServiceTypesupport(string srvTypeName)
        {
            if (ResolvesServiceTypesupport(srvTypeName)) return;
            throw TransportException.UnsupportedFeature(
                $"service type {srvTypeName} has no bundled typesupport in the rcl backend "
                + "— use a bundled type or a wire transport");
        }

        internal static void RequireBundledActionTypesupport(string actionTypeName)
        {
            fixed (byte* p = RclNative.Utf8(actionTypeName))
            {
                if (RclNative.crcl_action_registry_lookup(p) != IntPtr.Zero) return;
            }
            throw TransportException.UnsupportedFeature(
                $"action type {actionTypeName} has no bundled typesupport in the rcl backend "
                + "— use a bundled type or a wire transport");
        }

        private void RequireBundledTypesupportIfZenohBacked(string typeName)
        {
            bool zenohBacked;
            lock (_lock) zenohBacked = _ctxTransportIsZenoh;
            if (zenohBacked) RequireBundledTypesupport(typeName);
        }

        // MARK: Publisher

        public IRclPublisherHandle CreatePublisher(IRclNodeHandle node, string typeName, string? typeHash, string topic,
            TransportQoS qos)
        {
            RequireBundledTypesupportIfZenohBacked(typeName);
            if (!(node is RclNodeBox b)) throw TransportException.PublisherCreationFailed("invalid node handle");
            // Bundled type: a null is a real rmw error. Only an actual registry miss falls back.
            if (ResolvesTypesupport(typeName))
            {
                IntPtr p;
                fixed (byte* pt = RclNative.Utf8(typeName))
                fixed (byte* ptopic = RclNative.Utf8(topic))
                {
                    p = RclNative.crcl_publisher_create(b.Ptr, pt, ptopic, MakeCrclQoS(qos));
                }
                if (p == IntPtr.Zero) throw TransportException.PublisherCreationFailed(RclNative.LastError());
                return new RclPublisherBox(p);
            }
            return CreateRawWriterPublisher(typeName, typeHash, topic, qos);
        }

        public void PublishSerialized(IRclPublisherHandle publisher, byte[] data)
        {
            if (publisher is RclRawPublisherBox raw)
            {
                var rawRc = raw.Write(data);
                if (rawRc == null) throw TransportException.PublisherClosed();
                if (rawRc.Value != 0) throw TransportException.PublishFailed(RclNative.DdsLastError());
                return;
            }
            if (!(publisher is RclPublisherBox b)) throw TransportException.PublishFailed("invalid publisher handle");
            var rc = b.WithPtr(p =>
            {
                if (data.Length == 0) return -1;
                fixed (byte* d = data) return RclNative.crcl_publish_serialized(p, d, (UIntPtr)data.Length);
            });
            if (rc == null) throw TransportException.PublisherClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public int? PublisherMatchedCount(IRclPublisherHandle publisher)
        {
            if (publisher is RclPublisherBox box)
            {
                var n = box.WithPtr(RclNative.crcl_publisher_subscription_count);
                return n != null && n.Value >= 0 ? n : null;
            }
            if (publisher is RclRawPublisherBox raw) return raw.MatchedCount();
            return null;
        }

        // MARK: Route (b)

        /// <summary>Owns the native strings of a <c>bridge_discovery_config_t</c>.</summary>
        private sealed class DiscoveryConfigScope : IDisposable
        {
            private readonly List<GCHandle> _pins = new List<GCHandle>();
            internal RclNative.BridgeDiscoveryConfig Config;

            internal DiscoveryConfigScope(IReadOnlyList<string> peers, string? networkInterface)
            {
                Config.Mode = peers.Count == 0 ? RclNative.BridgeDiscoveryMulticast : RclNative.BridgeDiscoveryUnicast;
                if (peers.Count > 0)
                {
                    var array = new IntPtr[peers.Count + 1];
                    for (int i = 0; i < peers.Count; i++) array[i] = Pin(RclNative.Utf8(peers[i])!);
                    Config.UnicastPeers = (byte**)Pin(array);
                    Config.PeerCount = peers.Count;
                }
                if (networkInterface != null) Config.NetworkInterface = (byte*)Pin(RclNative.Utf8(networkInterface)!);
            }

            private IntPtr Pin(object array)
            {
                var h = GCHandle.Alloc(array, GCHandleType.Pinned);
                _pins.Add(h);
                return h.AddrOfPinnedObject();
            }

            public void Dispose()
            {
                foreach (var h in _pins) h.Free();
                _pins.Clear();
            }
        }

        /// <summary>Lazily create (or reuse) the route-(b) sibling participant, matched to the context's discovery.</summary>
        private IntPtr EnsureRawSession()
        {
            int domain;
            IReadOnlyList<string> peers;
            string? iface;
            lock (_lock)
            {
                if (_rawSession != IntPtr.Zero) return _rawSession;
                domain = _ctxDomainId;
                peers = _ctxUnicastPeerAddresses;
                iface = _ctxNetworkInterface;
            }
            IntPtr s;
            using (var cfg = new DiscoveryConfigScope(peers, iface))
            {
                var config = cfg.Config;
                s = RclNative.dds_bridge_create_session(domain, &config);
            }
            if (s == IntPtr.Zero)
                throw TransportException.PublisherCreationFailed($"route-b raw session create failed: {RclNative.DdsLastError()}");
            lock (_lock)
            {
                // Another thread may have created one meanwhile: keep the winner.
                if (_rawSession != IntPtr.Zero)
                {
                    var existing = _rawSession;
                    RclNative.dds_bridge_destroy_session(s);
                    return existing;
                }
                _rawSession = s;
                return s;
            }
        }

        private IRclPublisherHandle CreateRawWriterPublisher(string typeName, string? typeHash, string topic, TransportQoS qos)
        {
            var session = EnsureRawSession();
            var ddsTopic = new DDSWireCodec().DdsTopic(topic);
            var ddsType = TypeNameConverter.ToDDSTypeName(typeName);
            var userData = typeHash != null ? $"typehash={typeHash};" : null;
            var cQos = MakeBridgeQoS(qos);
            IntPtr writer;
            fixed (byte* t = RclNative.Utf8(ddsTopic))
            fixed (byte* ty = RclNative.Utf8(ddsType))
            fixed (byte* ud = RclNative.Utf8(userData))
            {
                writer = RclNative.dds_bridge_create_raw_writer(session, t, ty, &cQos, ud);
            }
            if (writer == IntPtr.Zero)
                throw TransportException.PublisherCreationFailed(
                    $"route-b raw writer create failed for {typeName}: {RclNative.DdsLastError()}");
            return new RclRawPublisherBox(writer);
        }

        private IRclSubscriptionHandle CreateRawReaderSubscription(string typeName, string? typeHash, string topic,
            TransportQoS qos, Action<byte[], ulong> handler)
        {
            var session = EnsureRawSession();
            var ddsTopic = new DDSWireCodec().DdsTopic(topic);
            var ddsType = TypeNameConverter.ToDDSTypeName(typeName);
            var userData = typeHash != null ? $"typehash={typeHash};" : null;
            var cQos = MakeBridgeQoS(qos);
            var context = GCHandle.Alloc(new RclSubscriptionContext(handler));
            IntPtr reader;
            fixed (byte* t = RclNative.Utf8(ddsTopic))
            fixed (byte* ty = RclNative.Utf8(ddsType))
            fixed (byte* ud = RclNative.Utf8(userData))
            {
                reader = RclNative.dds_bridge_create_raw_reader(session, t, ty, &cQos, ud, RclCallbacks.RawReaderPtr,
                    GCHandle.ToIntPtr(context));
            }
            if (reader == IntPtr.Zero)
            {
                context.Free();
                throw TransportException.SubscriberCreationFailed(
                    $"route-b raw reader create failed for {typeName}: {RclNative.DdsLastError()}");
            }
            // The samples of this process's transient-local writers the reader got while created.
            RclNative.dds_bridge_drain_reader(reader);
            return new RclRawSubscriptionBox(reader, context);
        }

        // MARK: Subscription

        public IRclSubscriptionHandle CreateSubscription(IRclNodeHandle node, string typeName, string? typeHash,
            string topic, TransportQoS qos, Action<byte[], ulong> handler)
        {
            RequireBundledTypesupportIfZenohBacked(typeName);
            if (!(node is RclNodeBox b)) throw TransportException.SubscriberCreationFailed("invalid node handle");
            if (ResolvesTypesupport(typeName))
            {
                var q = MakeCrclQoS(qos);
                var context = GCHandle.Alloc(new RclSubscriptionContext(handler));
                IntPtr s;
                fixed (byte* pt = RclNative.Utf8(typeName))
                fixed (byte* ptopic = RclNative.Utf8(topic))
                {
                    s = RclNative.crcl_subscription_create(b.Ptr, pt, ptopic, &q, RclCallbacks.TakePtr,
                        GCHandle.ToIntPtr(context));
                }
                if (s == IntPtr.Zero)
                {
                    var error = RclNative.LastError();
                    context.Free();
                    throw TransportException.SubscriberCreationFailed(error);
                }
                return new RclSubscriptionBox(s, context);
            }
            return CreateRawReaderSubscription(typeName, typeHash, topic, qos, handler);
        }

        public void DestroySubscription(IRclSubscriptionHandle subscription)
        {
            if (subscription is RclSubscriptionBox box) box.Close();
            else if (subscription is RclRawSubscriptionBox raw) raw.Close();
        }

        // MARK: Service server / client

        private static IntPtr CreateWithContext(object contextObject, Func<IntPtr, IntPtr> create, out GCHandle context)
        {
            context = GCHandle.Alloc(contextObject);
            var ptr = create(GCHandle.ToIntPtr(context));
            if (ptr == IntPtr.Zero)
            {
                var error = RclNative.LastError();
                context.Free();
                throw TransportException.SubscriberCreationFailed(error);
            }
            return ptr;
        }

        public IRclServiceHandle CreateServiceServer(IRclNodeHandle node, string srvTypeName, string serviceName,
            TransportQoS qos, Action<byte[], byte[]> onRequest)
        {
            RequireBundledServiceTypesupport(srvTypeName);
            if (!(node is RclNodeBox b)) throw TransportException.SubscriberCreationFailed("invalid node handle");
            var q = MakeCrclQoS(qos);
            var ptr = CreateWithContext(new RclServiceContext(onRequest), ctx =>
            {
                var lq = q;
                fixed (byte* pt = RclNative.Utf8(srvTypeName))
                fixed (byte* pn = RclNative.Utf8(serviceName))
                    return RclNative.crcl_service_create(b.Ptr, pt, pn, &lq, RclCallbacks.RequestPtr, ctx);
            }, out var context);
            return new RclServiceBox(ptr, context);
        }

        private static void CheckRequestId(byte[] requestId)
        {
            if (requestId.Length != RclNative.RequestIdSize)
                throw TransportException.PublishFailed(
                    $"request id must be {RclNative.RequestIdSize} bytes, got {requestId.Length}");
        }

        public void SendResponse(IRclServiceHandle service, byte[] requestId, byte[] data)
        {
            if (!(service is RclServiceBox box)) throw TransportException.PublishFailed("invalid service handle");
            CheckRequestId(requestId);
            var rc = box.WithPtr(p =>
            {
                fixed (byte* id = requestId)
                fixed (byte* d = data)
                    return RclNative.crcl_service_send_response(p, id, d, (UIntPtr)data.Length);
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void DestroyServiceServer(IRclServiceHandle service)
        {
            if (service is RclServiceBox box) box.Close();
        }

        public IRclClientHandle CreateServiceClient(IRclNodeHandle node, string srvTypeName, string serviceName,
            TransportQoS qos, Action<long, byte[]> onResponse)
        {
            RequireBundledServiceTypesupport(srvTypeName);
            if (!(node is RclNodeBox b)) throw TransportException.SubscriberCreationFailed("invalid node handle");
            var q = MakeCrclQoS(qos);
            var ptr = CreateWithContext(new RclServiceClientContext(onResponse), ctx =>
            {
                var lq = q;
                fixed (byte* pt = RclNative.Utf8(srvTypeName))
                fixed (byte* pn = RclNative.Utf8(serviceName))
                    return RclNative.crcl_client_create(b.Ptr, pt, pn, &lq, RclCallbacks.ResponsePtr, ctx);
            }, out var context);
            return new RclServiceClientBox(ptr, context);
        }

        public long SendRequest(IRclClientHandle client, byte[] data)
        {
            if (!(client is RclServiceClientBox box)) throw TransportException.PublishFailed("invalid service client handle");
            long seq = 0;
            var rc = box.WithPtr(p =>
            {
                long s = 0;
                int r;
                fixed (byte* d = data) r = RclNative.crcl_client_send_request(p, d, (UIntPtr)data.Length, &s);
                seq = s;
                return r;
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
            return seq;
        }

        public bool ServerAvailable(IRclClientHandle client)
        {
            if (!(client is RclServiceClientBox box)) return false;
            return box.WithPtr(RclNative.crcl_client_server_available) == 1;
        }

        public void DestroyServiceClient(IRclClientHandle client)
        {
            if (client is RclServiceClientBox box) box.Close();
        }

        // MARK: Actions

        public IRclActionServerHandle CreateActionServer(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionServerCallbacks callbacks)
        {
            RequireBundledActionTypesupport(actionTypeName);
            if (!(node is RclNodeBox b)) throw TransportException.SubscriberCreationFailed("invalid node handle");
            var q = MakeCrclQoS(qos);
            var ptr = CreateWithContext(callbacks, ctx =>
            {
                var lq = q;
                fixed (byte* pt = RclNative.Utf8(actionTypeName))
                fixed (byte* pn = RclNative.Utf8(actionName))
                    return RclNative.crcl_action_server_create(b.Ptr, pt, pn, &lq, RclCallbacks.ActionServerPtr, ctx);
            }, out var context);
            return new RclActionServerBox(ptr, context);
        }

        private delegate int ActionResponseSend(IntPtr server, byte* requestId, byte* buf, UIntPtr len);

        private static void SendActionResponse(IRclActionServerHandle server, byte[] requestId, byte[] data,
            ActionResponseSend send)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            CheckRequestId(requestId);
            var rc = box.WithPtr(p =>
            {
                fixed (byte* id = requestId)
                fixed (byte* d = data)
                    return send(p, id, d, (UIntPtr)data.Length);
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void SendGoalResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            SendActionResponse(server, requestId, data, RclNative.crcl_action_server_send_goal_response);

        public void SendCancelResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            SendActionResponse(server, requestId, data, RclNative.crcl_action_server_send_cancel_response);

        public void SendResultResponse(IRclActionServerHandle server, byte[] requestId, byte[] data) =>
            SendActionResponse(server, requestId, data, RclNative.crcl_action_server_send_result_response);

        public void PublishActionFeedback(IRclActionServerHandle server, byte[] data)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            var rc = box.WithPtr(p =>
            {
                fixed (byte* d = data) return RclNative.crcl_action_server_publish_feedback(p, d, (UIntPtr)data.Length);
            });
            if (rc == null) throw TransportException.PublisherClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void PublishActionStatus(IRclActionServerHandle server)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            var rc = box.WithPtr(RclNative.crcl_action_server_publish_status);
            if (rc == null) throw TransportException.PublisherClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        private static void CheckGoalId(byte[] goalId)
        {
            if (goalId.Length != 16) throw TransportException.PublishFailed($"goal id must be 16 bytes, got {goalId.Length}");
        }

        public void AcceptGoal(IRclActionServerHandle server, byte[] goalId, int stampSec, uint stampNanosec)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            CheckGoalId(goalId);
            var rc = box.WithPtr(p =>
            {
                fixed (byte* id = goalId) return RclNative.crcl_action_server_accept_goal(p, id, stampSec, stampNanosec);
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void UpdateGoalState(IRclActionServerHandle server, byte[] goalId, RclGoalEvent @event)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            CheckGoalId(goalId);
            var rc = box.WithPtr(p =>
            {
                fixed (byte* id = goalId) return RclNative.crcl_action_server_update_goal_state(p, id, (int)@event);
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void NotifyGoalDone(IRclActionServerHandle server)
        {
            if (!(server is RclActionServerBox box)) throw TransportException.PublishFailed("invalid action server handle");
            var rc = box.WithPtr(RclNative.crcl_action_server_notify_goal_done);
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
        }

        public void DestroyActionServer(IRclActionServerHandle server)
        {
            if (server is RclActionServerBox box) box.Close();
        }

        public IRclActionClientHandle CreateActionClient(IRclNodeHandle node, string actionTypeName, string actionName,
            TransportQoS qos, RclActionClientCallbacks callbacks)
        {
            RequireBundledActionTypesupport(actionTypeName);
            if (!(node is RclNodeBox b)) throw TransportException.SubscriberCreationFailed("invalid node handle");
            var q = MakeCrclQoS(qos);
            var ptr = CreateWithContext(callbacks, ctx =>
            {
                var lq = q;
                fixed (byte* pt = RclNative.Utf8(actionTypeName))
                fixed (byte* pn = RclNative.Utf8(actionName))
                    return RclNative.crcl_action_client_create(b.Ptr, pt, pn, &lq, RclCallbacks.ActionClientPtr, ctx);
            }, out var context);
            return new RclActionClientBox(ptr, context);
        }

        private delegate int ActionRequestSend(IntPtr client, byte* buf, UIntPtr len, long* outSeq);

        private static long SendActionRequest(IRclActionClientHandle client, byte[] data, ActionRequestSend send)
        {
            if (!(client is RclActionClientBox box)) throw TransportException.PublishFailed("invalid action client handle");
            long seq = 0;
            var rc = box.WithPtr(p =>
            {
                long s = 0;
                int r;
                fixed (byte* d = data) r = send(p, d, (UIntPtr)data.Length, &s);
                seq = s;
                return r;
            });
            if (rc == null) throw TransportException.SessionClosed();
            if (rc.Value != 0) throw TransportException.PublishFailed(RclNative.LastError());
            return seq;
        }

        public long SendGoalRequest(IRclActionClientHandle client, byte[] data) =>
            SendActionRequest(client, data, RclNative.crcl_action_client_send_goal_request);

        public long SendCancelRequest(IRclActionClientHandle client, byte[] data) =>
            SendActionRequest(client, data, RclNative.crcl_action_client_send_cancel_request);

        public long SendResultRequest(IRclActionClientHandle client, byte[] data) =>
            SendActionRequest(client, data, RclNative.crcl_action_client_send_result_request);

        public bool ActionServerAvailable(IRclActionClientHandle client)
        {
            if (!(client is RclActionClientBox box)) return false;
            return box.WithPtr(RclNative.crcl_action_client_server_available) == 1;
        }

        public void DestroyActionClient(IRclActionClientHandle client)
        {
            if (client is RclActionClientBox box) box.Close();
        }

        // MARK: Helpers

        /// <summary>Parse the flattened status records of <c>CRCL_ACTION_CLIENT_STATUS</c>.</summary>
        internal static List<RclGoalStatusRecord> ParseStatusRecords(byte[] buf)
        {
            const int stride = RclNative.GoalStatusRecordSize;
            var output = new List<RclGoalStatusRecord>();
            if (buf.Length < stride) return output;
            var count = buf.Length / stride;
            for (int i = 0; i < count; i++)
            {
                var rec = i * stride;
                var goalId = new byte[16];
                Array.Copy(buf, rec, goalId, 0, 16);
                uint sec = 0, nsec = 0;
                for (int b = 0; b < 4; b++)
                {
                    sec |= (uint)buf[rec + 16 + b] << (8 * b);
                    nsec |= (uint)buf[rec + 20 + b] << (8 * b);
                }
                output.Add(new RclGoalStatusRecord(goalId, unchecked((int)sec), nsec, unchecked((sbyte)buf[rec + 24])));
            }
            return output;
        }

        private static RclNative.CrclQos MakeCrclQoS(TransportQoS qos)
        {
            var q = new RclNative.CrclQos
            {
                Reliability = qos.Reliability == TransportReliability.Reliable ? 1 : 0,
                Durability = qos.Durability == TransportDurability.TransientLocal ? 1 : 0,
            };
            if (qos.History.IsKeepAll)
            {
                q.History = 1;
                q.Depth = UIntPtr.Zero;
            }
            else
            {
                q.History = 0;
                q.Depth = (UIntPtr)(uint)qos.History.Depth;
            }
            return q;
        }

        /// <summary>
        /// TransportQoS as the DDS bridge's QoS config for route-(b) entities (the pure DDS backend's
        /// mapping), so an unbundled-type entity honours the same knobs as a bundled one.
        /// </summary>
        internal RclNative.BridgeQosConfig MakeBridgeQoS(TransportQoS qos)
        {
            var c = new RclNative.BridgeQosConfig
            {
                Reliability = qos.Reliability == TransportReliability.Reliable
                    ? RclNative.BridgeReliabilityReliable : RclNative.BridgeReliabilityBestEffort,
                Durability = qos.Durability == TransportDurability.TransientLocal
                    ? RclNative.BridgeDurabilityTransientLocal : RclNative.BridgeDurabilityVolatile,
            };
            if (qos.History.IsKeepAll)
            {
                c.HistoryKind = RclNative.BridgeHistoryKeepAll;
                c.HistoryDepth = 0;
            }
            else
            {
                c.HistoryKind = RclNative.BridgeHistoryKeepLast;
                c.HistoryDepth = qos.History.Depth;
            }
            return c;
        }
    }
}
