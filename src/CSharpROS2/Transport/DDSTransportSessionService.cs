// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Service.swift
// Service Server / Client implementation for the DDS transport.
//
// rmw_cyclonedds_cpp pairs each service with two topics:
// - rq/<service>Request (client → server)
// - rr/<service>Reply   (server → client)
//
// The wire payload on each topic is `[CDR header (4) | RMWRequestId (16) | user CDR body]`. The
// 16-byte request header (`guid`, `seq`) is rmw_cyclonedds_cpp's `cdds_request_header_t`; the
// server echoes it verbatim, which is what correlates a reply to the original request.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class DDSTransportSession
    {
        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, Func<byte[], Task<byte[]>> handler)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Service name cannot be empty");
            if (string.IsNullOrEmpty(serviceTypeName))
                throw TransportException.InvalidConfiguration("Service type name cannot be empty");
            EnsureOpen();

            var codec = new DDSWireCodec();
            var names = codec.GetServiceTopicNames(name, serviceTypeName);
            var cfg = BridgeQoS(qos);

            // Reply writer (server → client).
            var replyWriter = Client.CreateRawWriter(names.ReplyTopic, names.ReplyTypeName, cfg,
                codec.UserDataString(responseTypeHash));

            var server = new DDSTransportServiceServerImpl(Client, replyWriter, names.ReplyTopic, name, handler);

            // Request reader (client → server). Hand each incoming sample to the server.
            var serverRef = new StrongReference<DDSTransportServiceServerImpl>(server);
            IDDSReaderHandle requestReader;
            try
            {
                requestReader = Client.CreateRawReader(names.RequestTopic, names.RequestTypeName, cfg,
                    codec.UserDataString(requestTypeHash), (data, timestamp) =>
                    {
                        if (serverRef.TryGetTarget(out var s)) s.HandleIncomingRequest(data, timestamp);
                    });
            }
            catch (Exception e)
            {
                Client.DestroyWriter(replyWriter);
                throw SubscriberCreationError(e);
            }
            server.AttachRequestReader(requestReader);

            lock (_lock) _serviceServers.Add(server);
            return server;
        }

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Service name cannot be empty");
            if (string.IsNullOrEmpty(serviceTypeName))
                throw TransportException.InvalidConfiguration("Service type name cannot be empty");
            EnsureOpen();

            var codec = new DDSWireCodec();
            var names = codec.GetServiceTopicNames(name, serviceTypeName);
            var cfg = BridgeQoS(qos);

            // Both client endpoints carry the same `clientid`, so an rmw_cyclonedds_cpp server waits for its
            // reply writer to match our reply reader before it answers a request (see DDSClientServiceID).
            var clientId = DDSClientServiceID.Make();

            // Request writer (client → server).
            var requestWriter = Client.CreateRawWriter(names.RequestTopic, names.RequestTypeName, cfg,
                DDSClientServiceID.ClientUserData(clientId, codec.UserDataString(requestTypeHash)));

            // 8 random bytes: rmw_cyclonedds_cpp echoes `guid` verbatim and we only use it to recognise our
            // own replies.
            var writerGuid = GIDManager.RandomGid().Take(RMWRequestId.GuidByteCount).ToArray();
            var serviceClient = new DDSTransportServiceClientImpl(Client, requestWriter, name, writerGuid);

            // Reply reader (server → client).
            var clientRef = new StrongReference<DDSTransportServiceClientImpl>(serviceClient);
            IDDSReaderHandle replyReader;
            try
            {
                replyReader = Client.CreateRawReader(names.ReplyTopic, names.ReplyTypeName, cfg,
                    DDSClientServiceID.ClientUserData(clientId, codec.UserDataString(responseTypeHash)),
                    (data, timestamp) =>
                    {
                        if (clientRef.TryGetTarget(out var c)) c.HandleIncomingReply(data, timestamp);
                    });
            }
            catch (Exception e)
            {
                Client.DestroyWriter(requestWriter);
                throw SubscriberCreationError(e);
            }
            serviceClient.AttachReplyReader(replyReader);

            lock (_lock) _serviceClients.Add(serviceClient);
            return serviceClient;
        }
    }

    // MARK: - DDS Transport Service Server

    internal sealed class DDSTransportServiceServerImpl : ITransportService
    {
        private readonly IDDSClient _client;
        private IDDSWriterHandle? _replyWriter;
        private IDDSReaderHandle? _requestReader;
        private readonly string _replyTopic;
        private readonly Func<byte[], Task<byte[]>> _handler;
        private readonly object _lock = new object();
        private bool _closed;

        public string Name { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock)
                    return !_closed && (_replyWriter?.IsActive ?? false) && (_requestReader?.IsActive ?? false);
            }
        }

        internal DDSTransportServiceServerImpl(IDDSClient client, IDDSWriterHandle replyWriter, string replyTopic,
            string name, Func<byte[], Task<byte[]>> handler)
        {
            _client = client;
            _replyWriter = replyWriter;
            _replyTopic = replyTopic;
            Name = name;
            _handler = handler;
        }

        internal void AttachRequestReader(IDDSReaderHandle reader)
        {
            lock (_lock) _requestReader = reader;
        }

        /// <summary>
        /// Called from the DDS reader thread. Decodes the sample-identity prefix, hands the user CDR to the
        /// user handler on the thread pool, and writes the reply with the same <see cref="RMWRequestId"/>.
        /// </summary>
        internal void HandleIncomingRequest(byte[] data, ulong timestamp)
        {
            RMWRequestId parsedId;
            byte[] userRequestCDR;
            try
            {
                (parsedId, userRequestCDR) = SampleIdentityPrefix.Decode(data);
            }
            catch
            {
                // Drop malformed request silently; the wire layer is best-effort.
                return;
            }

            var client = _client;
            var writer = ReplyWriterSnapshot();
            var handler = _handler;
            Task.Run(async () =>
            {
                try
                {
                    var userReplyCDR = await handler(userRequestCDR).ConfigureAwait(false);
                    var wire = SampleIdentityPrefix.Encode(parsedId, userReplyCDR);
                    if (writer != null)
                    {
                        try
                        {
                            client.WriteRawCDR(writer, wire, 0);
                        }
                        catch
                        {
                        }
                    }
                }
                catch
                {
                    // User handler threw — best-effort drop.
                }
            });
        }

        private IDDSWriterHandle? ReplyWriterSnapshot()
        {
            lock (_lock) return _closed ? null : _replyWriter;
        }

        public void Close()
        {
            IDDSWriterHandle? w;
            IDDSReaderHandle? r;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                w = _replyWriter;
                r = _requestReader;
                _replyWriter = null;
                _requestReader = null;
            }
            if (r != null) _client.DestroyReader(r);
            if (w != null) _client.DestroyWriter(w);
        }
    }

    // MARK: - DDS Transport Service Client

    internal sealed class DDSTransportServiceClientImpl : ITransportClient
    {
        private readonly IDDSClient _client;
        private IDDSWriterHandle? _requestWriter;
        private IDDSReaderHandle? _replyReader;
        private readonly byte[] _writerGuid;
        private readonly ClientPendingTable _pending = new ClientPendingTable();
        private long _nextSeq;
        private readonly object _lock = new object();
        private bool _closed;

        public string Name { get; }

        public bool IsActive
        {
            get
            {
                lock (_lock)
                    return !_closed && (_requestWriter?.IsActive ?? false) && (_replyReader?.IsActive ?? false);
            }
        }

        internal DDSTransportServiceClientImpl(IDDSClient client, IDDSWriterHandle requestWriter, string name,
            byte[] writerGuid)
        {
            _client = client;
            _requestWriter = requestWriter;
            Name = name;
            _writerGuid = writerGuid;
        }

        internal void AttachReplyReader(IDDSReaderHandle reader)
        {
            lock (_lock) _replyReader = reader;
        }

        /// <summary>
        /// Returns once the server is reachable both ways: our request writer has matched its request
        /// reader and our reply reader has matched its reply writer — the check rmw_cyclonedds_cpp's
        /// <c>rmw_service_server_is_available</c> makes.
        /// </summary>
        public async Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var matched = await _client.WaitUntilMatchedAsync(timeout, () =>
            {
                lock (_lock)
                {
                    if (_closed || _requestWriter == null || _replyReader == null) return null;
                    return ((IReadOnlyList<IDDSWriterHandle>)new[] { _requestWriter },
                        (IReadOnlyList<IDDSReaderHandle>)new[] { _replyReader });
                }
            }, cancellationToken).ConfigureAwait(false);
            if (!matched) throw TransportException.RequestTimeout(timeout);
        }

        public async Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout,
            CancellationToken cancellationToken = default)
        {
            if (requestCDR.Length < 4)
                throw TransportException.InvalidConfiguration("requestCDR missing 4-byte CDR encapsulation header");

            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _requestWriter;
            if (writer == null) throw TransportException.SessionClosed();

            var seq = Interlocked.Increment(ref _nextSeq);
            var id = new RMWRequestId(_writerGuid, seq);
            var wire = SampleIdentityPrefix.Encode(id, requestCDR);

            return await _pending.AwaitReplyAsync(seq, timeout, () => _client.WriteRawCDR(writer, wire, 0),
                cancellationToken).ConfigureAwait(false);
        }

        /// <summary>Called from the DDS reader thread.</summary>
        internal void HandleIncomingReply(byte[] data, ulong timestamp)
        {
            RMWRequestId parsedId;
            byte[] userReplyCDR;
            try
            {
                (parsedId, userReplyCDR) = SampleIdentityPrefix.Decode(data);
            }
            catch
            {
                return;
            }
            // Filter on writerGuid so this client only consumes its own replies.
            if (!parsedId.WriterGuid.AsSpanEquals(_writerGuid)) return;
            _pending.Resolve(parsedId.SequenceNumber, userReplyCDR);
        }

        public void Close()
        {
            IDDSWriterHandle? w;
            IDDSReaderHandle? r;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                w = _requestWriter;
                r = _replyReader;
                _requestWriter = null;
                _replyReader = null;
            }

            _pending.FailAll(TransportException.SessionClosed());

            if (r != null) _client.DestroyReader(r);
            if (w != null) _client.DestroyWriter(w);
        }
    }
}
