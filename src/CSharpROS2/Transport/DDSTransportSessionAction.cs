// Port of swift-ros2 Sources/SwiftROS2Transport/DDSTransportSession+Action.swift
// Action Server / Client implementation for the DDS transport.
//
// rmw_cyclonedds_cpp materializes a single ROS 2 action under <ns>/<name>/_action/ as 3 service
// pairs (send_goal, cancel_goal, get_result) plus 2 topics (feedback, status). Reuses the existing
// rq/rr/rt primitives. The service pairs carry the same 16-byte `RMWRequestId` as plain services;
// goal / feedback / result frames carry a single CDR encapsulation header (see `ActionFrameDecoder`).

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
        /// <summary>
        /// Creates writers and readers under a rollback guard: a partial failure tears down every entity
        /// already created, and a <see cref="DDSException"/> becomes <c>SubscriberCreationFailed</c>.
        /// </summary>
        private sealed class EntityBuilder
        {
            private readonly IDDSClient _client;
            private readonly List<IDDSWriterHandle> _writers = new List<IDDSWriterHandle>();
            private readonly List<IDDSReaderHandle> _readers = new List<IDDSReaderHandle>();

            public EntityBuilder(IDDSClient client) => _client = client;

            private Exception Rollback(Exception error)
            {
                foreach (var r in _readers) _client.DestroyReader(r);
                foreach (var w in _writers) _client.DestroyWriter(w);
                return SubscriberCreationError(error);
            }

            public IDDSWriterHandle Writer(string topic, string type, DDSBridgeQoSConfig qos, string? userData)
            {
                try
                {
                    var w = _client.CreateRawWriter(topic, type, qos, userData);
                    _writers.Add(w);
                    return w;
                }
                catch (Exception e)
                {
                    throw Rollback(e);
                }
            }

            public IDDSReaderHandle Reader(string topic, string type, DDSBridgeQoSConfig qos, string? userData,
                Action<byte[], ulong> handler)
            {
                try
                {
                    var r = _client.CreateRawReader(topic, type, qos, userData, handler);
                    _readers.Add(r);
                    return r;
                }
                catch (Exception e)
                {
                    throw Rollback(e);
                }
            }
        }

        private static DDSBridgeQoSConfig StatusQoS(TransportQoS qos) =>
            // status topic: transient_local depth 1 (matches rclcpp).
            BridgeQoS(new TransportQoS(qos.Reliability, TransportDurability.TransientLocal, TransportHistory.KeepLast(1)));

        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, TransportActionServerHandlers handlers)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Action name cannot be empty");
            if (string.IsNullOrEmpty(actionTypeName))
                throw TransportException.InvalidConfiguration("Action type name cannot be empty");
            EnsureOpen();

            var codec = new DDSWireCodec();
            var names = codec.GetActionTopicNames(ExtractNamespace(name), ExtractTopicName(name), actionTypeName);
            var cfg = BridgeQoS(qos);
            var statusQoS = StatusQoS(qos);
            var b = new EntityBuilder(Client);

            // Reply writers for the three services, then feedback and status.
            var sendGoalReplyWriter = b.Writer(names.SendGoalReplyTopic, names.SendGoalReplyTypeName, cfg,
                codec.UserDataString(roleTypeHashes.SendGoalResponse));
            var cancelGoalReplyWriter = b.Writer(names.CancelGoalReplyTopic, names.CancelGoalReplyTypeName, cfg,
                codec.UserDataString(roleTypeHashes.CancelGoalResponse));
            var getResultReplyWriter = b.Writer(names.GetResultReplyTopic, names.GetResultReplyTypeName, cfg,
                codec.UserDataString(roleTypeHashes.GetResultResponse));
            var feedbackWriter = b.Writer(names.FeedbackTopic, names.FeedbackTypeName, cfg,
                codec.UserDataString(roleTypeHashes.FeedbackMessage));
            var statusWriter = b.Writer(names.StatusTopic, names.StatusTypeName, statusQoS,
                codec.UserDataString(roleTypeHashes.StatusArray));

            var server = new DDSTransportActionServerImpl(Client, name, names, handlers, sendGoalReplyWriter,
                cancelGoalReplyWriter, getResultReplyWriter, feedbackWriter, statusWriter);
            var target = new StrongReference<DDSTransportActionServerImpl>(server);

            var sendGoalReader = b.Reader(names.SendGoalRequestTopic, names.SendGoalRequestTypeName, cfg,
                codec.UserDataString(roleTypeHashes.SendGoalRequest),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleSendGoal(data);
                });
            var cancelGoalReader = b.Reader(names.CancelGoalRequestTopic, names.CancelGoalRequestTypeName, cfg,
                codec.UserDataString(roleTypeHashes.CancelGoalRequest),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleCancelGoal(data);
                });
            var getResultReader = b.Reader(names.GetResultRequestTopic, names.GetResultRequestTypeName, cfg,
                codec.UserDataString(roleTypeHashes.GetResultRequest),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleGetResult(data);
                });
            server.AttachReaders(sendGoalReader, cancelGoalReader, getResultReader);

            lock (_lock) _actionServers.Add(server);
            return server;
        }

        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos)
        {
            if (string.IsNullOrEmpty(name)) throw TransportException.InvalidConfiguration("Action name cannot be empty");
            if (string.IsNullOrEmpty(actionTypeName))
                throw TransportException.InvalidConfiguration("Action type name cannot be empty");
            EnsureOpen();

            var codec = new DDSWireCodec();
            var names = codec.GetActionTopicNames(ExtractNamespace(name), ExtractTopicName(name), actionTypeName);
            var cfg = BridgeQoS(qos);
            var statusQoS = StatusQoS(qos);
            var b = new EntityBuilder(Client);

            // Each of the three service pairs is its own rmw_cyclonedds_cpp client: its request writer and
            // reply reader share one `clientid`, so the server waits for the reply path before it answers.
            var sendGoalId = DDSClientServiceID.Make();
            var cancelGoalId = DDSClientServiceID.Make();
            var getResultId = DDSClientServiceID.Make();
            string ClientUserData(byte[] id, string? typeHash) =>
                DDSClientServiceID.ClientUserData(id, codec.UserDataString(typeHash));

            var sendGoalWriter = b.Writer(names.SendGoalRequestTopic, names.SendGoalRequestTypeName, cfg,
                ClientUserData(sendGoalId, roleTypeHashes.SendGoalRequest));
            var cancelGoalWriter = b.Writer(names.CancelGoalRequestTopic, names.CancelGoalRequestTypeName, cfg,
                ClientUserData(cancelGoalId, roleTypeHashes.CancelGoalRequest));
            var getResultWriter = b.Writer(names.GetResultRequestTopic, names.GetResultRequestTypeName, cfg,
                ClientUserData(getResultId, roleTypeHashes.GetResultRequest));

            // 8 random bytes: rmw_cyclonedds_cpp echoes `guid` verbatim and we only use it to recognise our
            // own replies.
            var writerGuid = GIDManager.RandomGid().Take(RMWRequestId.GuidByteCount).ToArray();
            var cli = new DDSTransportActionClientImpl(Client, name, names, writerGuid, sendGoalWriter,
                cancelGoalWriter, getResultWriter);
            var target = new StrongReference<DDSTransportActionClientImpl>(cli);

            var sendGoalReplyReader = b.Reader(names.SendGoalReplyTopic, names.SendGoalReplyTypeName, cfg,
                ClientUserData(sendGoalId, roleTypeHashes.SendGoalResponse),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleSendGoalReply(data);
                });
            var cancelGoalReplyReader = b.Reader(names.CancelGoalReplyTopic, names.CancelGoalReplyTypeName, cfg,
                ClientUserData(cancelGoalId, roleTypeHashes.CancelGoalResponse),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleCancelGoalReply(data);
                });
            var getResultReplyReader = b.Reader(names.GetResultReplyTopic, names.GetResultReplyTypeName, cfg,
                ClientUserData(getResultId, roleTypeHashes.GetResultResponse),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleGetResultReply(data);
                });
            var feedbackReader = b.Reader(names.FeedbackTopic, names.FeedbackTypeName, cfg,
                codec.UserDataString(roleTypeHashes.FeedbackMessage),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleFeedbackSample(data);
                });
            var statusReader = b.Reader(names.StatusTopic, names.StatusTypeName, statusQoS,
                codec.UserDataString(roleTypeHashes.StatusArray),
                (data, _) =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleStatusSample(data);
                });
            cli.AttachReaders(sendGoalReplyReader, cancelGoalReplyReader, getResultReplyReader, feedbackReader,
                statusReader);

            lock (_lock) _actionClients.Add(cli);
            return cli;
        }

        // namespace / topic helpers — local to the DDS action / service paths.
        internal static string ExtractNamespace(string name)
        {
            var stripped = name.StartsWith("/", StringComparison.Ordinal) ? name.Substring(1) : name;
            var lastSlash = stripped.LastIndexOf('/');
            return lastSlash < 0 ? "" : "/" + stripped.Substring(0, lastSlash);
        }

        internal static string ExtractTopicName(string name)
        {
            var stripped = name.StartsWith("/", StringComparison.Ordinal) ? name.Substring(1) : name;
            var lastSlash = stripped.LastIndexOf('/');
            return lastSlash < 0 ? stripped : stripped.Substring(lastSlash + 1);
        }
    }

    // MARK: - DDS Transport Action Server

    internal sealed class DDSTransportActionServerImpl : ITransportActionServer
    {
        private readonly IDDSClient _client;
        internal DDSWireCodec.ActionTopicNames Names { get; }
        private readonly TransportActionServerHandlers _handlers;

        private IDDSWriterHandle? _sendGoalReplyWriter;
        private IDDSWriterHandle? _cancelGoalReplyWriter;
        private IDDSWriterHandle? _getResultReplyWriter;
        private IDDSWriterHandle? _feedbackWriter;
        private IDDSWriterHandle? _statusWriter;

        private IDDSReaderHandle? _sendGoalReader;
        private IDDSReaderHandle? _cancelGoalReader;
        private IDDSReaderHandle? _getResultReader;

        private readonly object _lock = new object();
        private bool _closed;

        public string Name { get; }

        internal DDSTransportActionServerImpl(IDDSClient client, string name, DDSWireCodec.ActionTopicNames names,
            TransportActionServerHandlers handlers, IDDSWriterHandle sendGoalReplyWriter,
            IDDSWriterHandle cancelGoalReplyWriter, IDDSWriterHandle getResultReplyWriter,
            IDDSWriterHandle feedbackWriter, IDDSWriterHandle statusWriter)
        {
            _client = client;
            Name = name;
            Names = names;
            _handlers = handlers;
            _sendGoalReplyWriter = sendGoalReplyWriter;
            _cancelGoalReplyWriter = cancelGoalReplyWriter;
            _getResultReplyWriter = getResultReplyWriter;
            _feedbackWriter = feedbackWriter;
            _statusWriter = statusWriter;
        }

        internal void AttachReaders(IDDSReaderHandle sendGoal, IDDSReaderHandle cancelGoal, IDDSReaderHandle getResult)
        {
            lock (_lock)
            {
                _sendGoalReader = sendGoal;
                _cancelGoalReader = cancelGoal;
                _getResultReader = getResult;
            }
        }

        /// <summary>
        /// Every wire-level entity must still be live for the server to be considered active: the full
        /// action surface (3 services × {request reader, reply writer} + feedback + status writers).
        /// </summary>
        public bool IsActive
        {
            get
            {
                lock (_lock)
                {
                    if (_closed) return false;
                    var writers = new[] { _sendGoalReplyWriter, _cancelGoalReplyWriter, _getResultReplyWriter, _feedbackWriter, _statusWriter };
                    var readers = new[] { _sendGoalReader, _cancelGoalReader, _getResultReader };
                    return writers.All(w => w?.IsActive ?? false) && readers.All(r => r?.IsActive ?? false);
                }
            }
        }

        // Test-helper accessors for the topic strings — used by the unit tests.
        internal string SendGoalRequestTopic => Names.SendGoalRequestTopic;
        internal string SendGoalReplyTopic => Names.SendGoalReplyTopic;
        internal string CancelGoalRequestTopic => Names.CancelGoalRequestTopic;
        internal string CancelGoalReplyTopic => Names.CancelGoalReplyTopic;
        internal string FeedbackTopic => Names.FeedbackTopic;
        internal string StatusTopic => Names.StatusTopic;

        internal void HandleSendGoal(byte[] data) =>
            Serve(data, () => _sendGoalReplyWriter, async (request, handlers) =>
            {
                var (goalId, goalCDR) = ActionFrameDecoder.DecodeSendGoalRequest(request);
                var (accepted, sec, nsec) = await handlers.OnSendGoal(goalId, goalCDR).ConfigureAwait(false);
                return ActionFrameDecoder.EncodeSendGoalResponse(accepted, sec, nsec);
            });

        internal void HandleCancelGoal(byte[] data) =>
            Serve(data, () => _cancelGoalReplyWriter, (request, handlers) => handlers.OnCancelGoal(request));

        internal void HandleGetResult(byte[] data) =>
            Serve(data, () => _getResultReplyWriter, async (request, handlers) =>
            {
                var goalId = ActionFrameDecoder.DecodeGetResultRequest(request);
                var ack = await handlers.OnGetResult(goalId).ConfigureAwait(false);
                return ActionFrameDecoder.EncodeGetResultResponse(ack.Status, ack.ResultCDR);
            });

        /// <summary>
        /// Answers one request sample: strips its sample-identity prefix, runs <paramref name="respond"/> on
        /// the request CDR off the DDS reader thread, and writes the response under the same
        /// <see cref="RMWRequestId"/> on the reply writer. A malformed sample or a throwing
        /// <paramref name="respond"/> gets no reply.
        /// </summary>
        private void Serve(byte[] data, Func<IDDSWriterHandle?> replyWriter,
            Func<byte[], TransportActionServerHandlers, Task<byte[]>> respond)
        {
            RMWRequestId requestId;
            byte[] request;
            try
            {
                (requestId, request) = SampleIdentityPrefix.Decode(data);
            }
            catch
            {
                return;
            }
            var handlers = _handlers;
            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : replyWriter();
            var client = _client;
            Task.Run(async () =>
            {
                byte[] response;
                try
                {
                    response = await respond(request, handlers).ConfigureAwait(false);
                }
                catch
                {
                    return;
                }
                if (writer == null) return;
                var wire = SampleIdentityPrefix.Encode(requestId, response);
                try
                {
                    client.WriteRawCDR(writer, wire, 0);
                }
                catch
                {
                }
            });
        }

        /// <summary>Server-side: publish a feedback frame for a specific goal.</summary>
        public void PublishFeedback(byte[] goalId, byte[] feedbackCDR)
        {
            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _feedbackWriter;
            if (writer == null) throw TransportException.PublisherClosed();
            _client.WriteRawCDR(writer, ActionFrameDecoder.EncodeFeedbackMessage(goalId, feedbackCDR), 0);
        }

        /// <summary>Server-side: publish a full status array (one entry per active goal).</summary>
        public void PublishStatus(IReadOnlyList<ActionStatusEntry> entries)
        {
            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _statusWriter;
            if (writer == null) throw TransportException.PublisherClosed();
            _client.WriteRawCDR(writer, ActionFrameDecoder.EncodeStatusArray(entries), 0);
        }

        public void Close()
        {
            List<IDDSWriterHandle> writers;
            List<IDDSReaderHandle> readers;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                writers = new[] { _sendGoalReplyWriter, _cancelGoalReplyWriter, _getResultReplyWriter, _feedbackWriter, _statusWriter }
                    .Where(w => w != null).Select(w => w!).ToList();
                readers = new[] { _sendGoalReader, _cancelGoalReader, _getResultReader }
                    .Where(r => r != null).Select(r => r!).ToList();
                _sendGoalReplyWriter = null;
                _cancelGoalReplyWriter = null;
                _getResultReplyWriter = null;
                _feedbackWriter = null;
                _statusWriter = null;
                _sendGoalReader = null;
                _cancelGoalReader = null;
                _getResultReader = null;
            }
            foreach (var r in readers) _client.DestroyReader(r);
            foreach (var w in writers) _client.DestroyWriter(w);
        }
    }

    // MARK: - DDS Transport Action Client

    /// <summary>
    /// Action client over DDS. Deviation from Swift (as in the Zenoh port): feedback and status samples are
    /// applied to the lock-based <see cref="ActionPendingTable"/> synchronously on the reader callback,
    /// under one inbound lock, instead of through Swift's inbound event pump. Arrival order is kept, and
    /// <see cref="DrainInbound"/> (Swift's barrier) waits for an application in progress by taking that lock.
    /// </summary>
    internal sealed class DDSTransportActionClientImpl : ITransportActionClient
    {
        private readonly IDDSClient _client;
        internal DDSWireCodec.ActionTopicNames Names { get; }
        private readonly byte[] _writerGuid;

        private IDDSWriterHandle? _sendGoalWriter;
        private IDDSWriterHandle? _cancelGoalWriter;
        private IDDSWriterHandle? _getResultWriter;
        private IDDSReaderHandle? _sendGoalReplyReader;
        private IDDSReaderHandle? _cancelGoalReplyReader;
        private IDDSReaderHandle? _getResultReplyReader;
        private IDDSReaderHandle? _feedbackReader;
        private IDDSReaderHandle? _statusReader;

        private readonly object _lock = new object();
        private bool _closed;
        private long _nextSeq;

        private readonly ClientPendingTable _sendGoalPending = new ClientPendingTable();
        private readonly ClientPendingTable _cancelGoalPending = new ClientPendingTable();
        private readonly ClientPendingTable _getResultPending = new ClientPendingTable();

        /// <summary>Shared per-goal stream tracker.</summary>
        internal readonly ActionPendingTable Pending = new ActionPendingTable();

        /// <summary>Serializes the feedback / status samples applied to <see cref="Pending"/>.</summary>
        private readonly object _inboundLock = new object();

        /// <summary>Set by <see cref="Close"/>: later samples are dropped (Swift's finished inbound stream).</summary>
        private bool _inboundFinished;

        public string Name { get; }
        internal string FeedbackTopic => Names.FeedbackTopic;
        internal string StatusTopic => Names.StatusTopic;

        /// <summary>Every wire-level entity must still be live, mirroring the server's check.</summary>
        public bool IsActive
        {
            get
            {
                lock (_lock)
                {
                    if (_closed) return false;
                    var writers = new[] { _sendGoalWriter, _cancelGoalWriter, _getResultWriter };
                    var readers = new[] { _sendGoalReplyReader, _cancelGoalReplyReader, _getResultReplyReader, _feedbackReader, _statusReader };
                    return writers.All(w => w?.IsActive ?? false) && readers.All(r => r?.IsActive ?? false);
                }
            }
        }

        internal DDSTransportActionClientImpl(IDDSClient client, string name, DDSWireCodec.ActionTopicNames names,
            byte[] writerGuid, IDDSWriterHandle sendGoalWriter, IDDSWriterHandle cancelGoalWriter,
            IDDSWriterHandle getResultWriter)
        {
            _client = client;
            Name = name;
            Names = names;
            _writerGuid = writerGuid;
            _sendGoalWriter = sendGoalWriter;
            _cancelGoalWriter = cancelGoalWriter;
            _getResultWriter = getResultWriter;
        }

        internal void AttachReaders(IDDSReaderHandle sendGoalReply, IDDSReaderHandle cancelGoalReply,
            IDDSReaderHandle getResultReply, IDDSReaderHandle feedback, IDDSReaderHandle status)
        {
            lock (_lock)
            {
                _sendGoalReplyReader = sendGoalReply;
                _cancelGoalReplyReader = cancelGoalReply;
                _getResultReplyReader = getResultReply;
                _feedbackReader = feedback;
                _statusReader = status;
            }
        }

        /// <summary>
        /// Each of the three service pairs must be matched both ways: the request writer to the server's
        /// request reader, and the reply reader to the server's reply writer (rmw_cyclonedds_cpp's
        /// <c>rmw_service_server_is_available</c> check).
        /// </summary>
        public async Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var matched = await _client.WaitUntilMatchedAsync(timeout, () =>
            {
                lock (_lock)
                {
                    if (_closed || _sendGoalWriter == null || _cancelGoalWriter == null || _getResultWriter == null
                        || _sendGoalReplyReader == null || _cancelGoalReplyReader == null || _getResultReplyReader == null)
                        return null;
                    return ((IReadOnlyList<IDDSWriterHandle>)new[] { _sendGoalWriter, _cancelGoalWriter, _getResultWriter },
                        (IReadOnlyList<IDDSReaderHandle>)new[] { _sendGoalReplyReader, _cancelGoalReplyReader, _getResultReplyReader });
                }
            }, cancellationToken).ConfigureAwait(false);
            if (matched) return;
            throw TransportException.ActionServerUnavailable();
        }

        public async Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));

            // Pre-register the per-goal feedback / status streams before we issue the request — the server
            // may publish a status update the instant it accepts, and we'd lose it otherwise.
            var feedback = new AsyncQueue<byte[]>();
            var status = new AsyncQueue<ActionStatusUpdate>();
            Pending.RegisterStreams(goalId, feedback, status);

            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _sendGoalWriter;
            if (writer == null)
            {
                // Roll back the streams just registered, or a racing sample would be routed to a goal the
                // caller never received a handle for.
                Pending.Cancel(goalId);
                throw TransportException.SessionClosed();
            }

            var frame = ActionFrameDecoder.EncodeSendGoalRequest(goalId, goalCDR);
            var seq = NextSequence();
            var wire = SampleIdentityPrefix.Encode(new RMWRequestId(_writerGuid, seq), frame);

            byte[] replyCDR;
            try
            {
                replyCDR = await _sendGoalPending.AwaitReplyAsync(seq, acceptanceTimeout,
                    () => _client.WriteRawCDR(writer, wire, 0), cancellationToken).ConfigureAwait(false);
            }
            catch
            {
                Pending.Cancel(goalId);
                throw;
            }

            (bool Accepted, int StampSec, uint StampNanosec) resp;
            try
            {
                resp = ActionFrameDecoder.DecodeSendGoalResponse(replyCDR);
            }
            catch
            {
                Pending.Cancel(goalId);
                throw;
            }
            if (!resp.Accepted) Pending.Cancel(goalId);
            return new SendGoalAck(resp.Accepted, resp.StampSec, resp.StampNanosec, feedback, status);
        }

        public async Task<GetResultAck> GetResultAsync(byte[] goalId, TimeSpan timeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));
            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _getResultWriter;
            if (writer == null) throw TransportException.SessionClosed();

            var frame = ActionFrameDecoder.EncodeGetResultRequest(goalId);
            var seq = NextSequence();
            var wire = SampleIdentityPrefix.Encode(new RMWRequestId(_writerGuid, seq), frame);

            var replyCDR = await _getResultPending.AwaitReplyAsync(seq, timeout,
                () => _client.WriteRawCDR(writer, wire, 0), cancellationToken).ConfigureAwait(false);
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(replyCDR);
            // Drain the per-goal entry from the pending table — the result has been delivered and any
            // future feedback / status samples for this goal are stale. The server can send the reply right
            // behind its last feedback, so first let the samples received before the reply reach the table.
            DrainInbound();
            Pending.Cancel(goalId);
            return new GetResultAck(status, resultCDR);
        }

        public async Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            IDDSWriterHandle? writer;
            lock (_lock) writer = _closed ? null : _cancelGoalWriter;
            if (writer == null) throw TransportException.SessionClosed();

            var frame = ActionFrameDecoder.EncodeCancelGoalRequest(goalId, beforeStampSec, beforeStampNanosec);
            var seq = NextSequence();
            var wire = SampleIdentityPrefix.Encode(new RMWRequestId(_writerGuid, seq), frame);

            var replyCDR = await _cancelGoalPending.AwaitReplyAsync(seq, timeout,
                () => _client.WriteRawCDR(writer, wire, 0), cancellationToken).ConfigureAwait(false);
            return ActionFrameDecoder.DecodeCancelGoalResponse(replyCDR);
        }

        public void Close()
        {
            List<IDDSWriterHandle> writers;
            List<IDDSReaderHandle> readers;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                writers = new[] { _sendGoalWriter, _cancelGoalWriter, _getResultWriter }
                    .Where(w => w != null).Select(w => w!).ToList();
                readers = new[] { _sendGoalReplyReader, _cancelGoalReplyReader, _getResultReplyReader, _feedbackReader, _statusReader }
                    .Where(r => r != null).Select(r => r!).ToList();
                _sendGoalWriter = null;
                _cancelGoalWriter = null;
                _getResultWriter = null;
                _sendGoalReplyReader = null;
                _cancelGoalReplyReader = null;
                _getResultReplyReader = null;
                _feedbackReader = null;
                _statusReader = null;
            }

            lock (_inboundLock) _inboundFinished = true;
            Pending.FinishAll();
            foreach (var r in readers) _client.DestroyReader(r);
            foreach (var w in writers) _client.DestroyWriter(w);
        }

        // MARK: Internal — reply / sample handlers

        internal void HandleSendGoalReply(byte[] data) => ResolveReply(_sendGoalPending, data);

        internal void HandleCancelGoalReply(byte[] data) => ResolveReply(_cancelGoalPending, data);

        internal void HandleGetResultReply(byte[] data) => ResolveReply(_getResultPending, data);

        private void ResolveReply(ClientPendingTable table, byte[] data)
        {
            RMWRequestId rid;
            byte[] body;
            try
            {
                (rid, body) = SampleIdentityPrefix.Decode(data);
            }
            catch
            {
                return;
            }
            if (!rid.WriterGuid.AsSpanEquals(_writerGuid)) return;
            table.Resolve(rid.SequenceNumber, body);
        }

        internal void HandleFeedbackSample(byte[] data)
        {
            byte[] goalId;
            byte[] fbCDR;
            try
            {
                (goalId, fbCDR) = ActionFrameDecoder.DecodeFeedbackMessage(data);
            }
            catch
            {
                return;
            }
            lock (_inboundLock)
            {
                if (_inboundFinished) return;
                Pending.YieldFeedback(goalId, fbCDR);
            }
        }

        internal void HandleStatusSample(byte[] data)
        {
            List<ActionStatusEntry> entries;
            try
            {
                entries = ActionFrameDecoder.DecodeStatusArray(data);
            }
            catch
            {
                return;
            }
            lock (_inboundLock)
            {
                if (_inboundFinished) return;
                foreach (var e in entries) Pending.YieldStatus(e.Uuid, e.Status);
            }
        }

        /// <summary>Waits until every sample received so far has reached <see cref="Pending"/>.</summary>
        internal void DrainInbound()
        {
            lock (_inboundLock)
            {
            }
        }

        private long NextSequence() => Interlocked.Increment(ref _nextSeq);
    }
}
