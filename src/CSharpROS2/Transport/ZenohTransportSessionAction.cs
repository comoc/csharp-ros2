// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Action.swift
// Action Server / Client for the Zenoh transport.
//
// rmw_zenoh_cpp has no action entity: an action is three services (`send_goal`,
// `cancel_goal`, `get_result`, keyed by their service types and service type hashes) and
// two topics (`feedback`, `status`). The server declares 3 queryables, announces them with
// `SS` tokens and its two topics with `MP` tokens; the client sends `get`s with the 33-byte
// attachment, subscribes to the two topics, and announces `SC` and `MS` tokens.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using CSharpROS2.Messages;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        private static readonly ZenohActionRole[] ServiceRoles =
            { ZenohActionRole.SendGoal, ZenohActionRole.CancelGoal, ZenohActionRole.GetResult };

        private static readonly ZenohActionRole[] TokenRoleOrder =
        {
            ZenohActionRole.SendGoal, ZenohActionRole.CancelGoal, ZenohActionRole.GetResult,
            ZenohActionRole.Feedback, ZenohActionRole.Status,
        };

        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, TransportActionServerHandlers handlers) =>
            CreateActionServer(name, actionTypeName, roleTypeHashes, qos, null, null, handlers);

        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace,
            TransportActionServerHandlers handlers)
        {
            var endpoints = MakeActionEndpoints(name, actionTypeName, roleTypeHashes);
            var node = NodeIdentity(nodeName, nodeNamespace);

            // Feedback and status each go out through one declared publisher. Both block on
            // congestion whatever the action's QoS (zenoh-pico's DROP fails a put that meets
            // another send in progress). Status is transient-local keep-last 1, as rcl_action's.
            var feedbackOptions = new ZenohPublisherOptions(true);
            var statusOptions = ZenohPublisherOptionsFor(ActionStatusQoS);
            IZenohPublisherHandle feedbackPublisher;
            IZenohPublisherHandle statusPublisher;
            try
            {
                feedbackPublisher = Client.DeclarePublisher(endpoints.KeyExpr(ZenohActionRole.Feedback), feedbackOptions);
            }
            catch (ZenohException e)
            {
                throw TransportException.PublisherCreationFailed(e.Message);
            }
            try
            {
                statusPublisher = Client.DeclarePublisher(endpoints.KeyExpr(ZenohActionRole.Status), statusOptions);
            }
            catch (ZenohException e)
            {
                TryIgnore(feedbackPublisher.Close);
                throw TransportException.PublisherCreationFailed(e.Message);
            }
            catch
            {
                TryIgnore(feedbackPublisher.Close);
                throw;
            }

            // Every entity is announced with its own token; the feedback and status publishers
            // send the GIDs rmw_zenoh_cpp derives from theirs.
            var tokenKeyExprs = MakeActionTokens(endpoints, ServiceEntityKind.ServiceServer, "MP", qos, node);
            byte[] PublisherGid(ZenohActionRole role) =>
                GidManager?.GetOrCreateGid() ?? ZenohWireCodec.EntityGid(tokenKeyExprs[role]);

            var server = new ZenohTransportActionServerImpl(
                Client, name, handlers,
                endpoints.KeyExpr(ZenohActionRole.SendGoal),
                endpoints.KeyExpr(ZenohActionRole.CancelGoal),
                endpoints.KeyExpr(ZenohActionRole.GetResult),
                endpoints.KeyExpr(ZenohActionRole.Feedback),
                endpoints.KeyExpr(ZenohActionRole.Status),
                endpoints.Codec,
                new ZenohActionSampleWriter(feedbackPublisher, endpoints.Codec, PublisherGid(ZenohActionRole.Feedback)),
                new ZenohActionSampleWriter(statusPublisher, endpoints.Codec, PublisherGid(ZenohActionRole.Status)));

            // Track every queryable / token so a partial failure tears them all down.
            var createdQueryables = new List<IZenohQueryableHandle>();
            var createdTokens = new List<IZenohLivelinessTokenHandle>();
            var target = new StrongReference<ZenohTransportActionServerImpl>(server);
            try
            {
                createdQueryables.Add(Client.DeclareQueryable(endpoints.KeyExpr(ZenohActionRole.SendGoal), q =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleSendGoalQuery(q);
                }));
                createdQueryables.Add(Client.DeclareQueryable(endpoints.KeyExpr(ZenohActionRole.CancelGoal), q =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleCancelGoalQuery(q);
                }));
                createdQueryables.Add(Client.DeclareQueryable(endpoints.KeyExpr(ZenohActionRole.GetResult), q =>
                {
                    if (target.TryGetTarget(out var s)) s.HandleGetResultQuery(q);
                }));
                // Announce the services only once all three queryables exist, then the two
                // publishers: rcl_action_server_is_available needs all five.
                createdTokens = DeclareActionTokens(tokenKeyExprs);
            }
            catch (Exception e)
            {
                foreach (var t in createdTokens) TryIgnore(t.Close);
                foreach (var q in createdQueryables) TryIgnore(q.Close);
                server.CloseSampleWriters();
                if (e is ZenohException ze) throw TransportException.SubscriberCreationFailed(ze.Message);
                throw;
            }
            server.Attach(createdQueryables, createdTokens);

            lock (_publishersLock) _actionServers.Add(server);
            return server;
        }

        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos) =>
            CreateActionClient(name, actionTypeName, roleTypeHashes, qos, null, null);

        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, string? nodeName, string? nodeNamespace)
        {
            var endpoints = MakeActionEndpoints(name, actionTypeName, roleTypeHashes);
            var node = NodeIdentity(nodeName, nodeNamespace);
            var tokenKeyExprs = MakeActionTokens(endpoints, ServiceEntityKind.ServiceClient, "MS", qos, node);

            var cli = new ZenohTransportActionClientImpl(
                Client, name,
                endpoints.KeyExpr(ZenohActionRole.SendGoal),
                endpoints.KeyExpr(ZenohActionRole.CancelGoal),
                endpoints.KeyExpr(ZenohActionRole.GetResult),
                endpoints.KeyExpr(ZenohActionRole.Feedback),
                endpoints.KeyExpr(ZenohActionRole.Status),
                endpoints.Codec,
                // Its requests go out under the GID of its send_goal client.
                ZenohWireCodec.EntityGid(tokenKeyExprs[ZenohActionRole.SendGoal]),
                ServiceRoles.Select(role => endpoints.Codec.MakeServiceServerLivelinessQuery(
                    endpoints.DomainId, endpoints.Name(role), endpoints.DdsTypeName(role))).ToList());

            var createdSubs = new List<IZenohSubscriberHandle>();
            var createdTokens = new List<IZenohLivelinessTokenHandle>();
            var target = new StrongReference<ZenohTransportActionClientImpl>(cli);
            IZenohSubscriberHandle fbSub, stSub;
            try
            {
                fbSub = Client.Subscribe(endpoints.KeyExpr(ZenohActionRole.Feedback), sample =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleFeedbackSample(sample.Payload);
                });
                createdSubs.Add(fbSub);
                stSub = Client.Subscribe(endpoints.KeyExpr(ZenohActionRole.Status), sample =>
                {
                    if (target.TryGetTarget(out var c)) c.HandleStatusSample(sample.Payload);
                });
                createdSubs.Add(stSub);
                createdTokens = DeclareActionTokens(tokenKeyExprs);
            }
            catch (Exception e)
            {
                foreach (var t in createdTokens) TryIgnore(t.Close);
                foreach (var s in createdSubs) TryIgnore(s.Close);
                if (e is ZenohException ze) throw TransportException.SubscriberCreationFailed(ze.Message);
                throw;
            }
            cli.Attach(fbSub, stSub, createdTokens);

            lock (_publishersLock) _actionClients.Add(cli);
            return cli;
        }

        // MARK: - Naming helpers

        /// <summary>The key expressions and types of the five entities of one action.</summary>
        internal sealed class ActionEndpoints
        {
            public ZenohWireCodec Codec { get; }
            public int DomainId { get; }
            public string ActionName { get; }
            public string ActionTypeName { get; }
            public IReadOnlyDictionary<ZenohActionRole, ZenohServiceNaming> Namings { get; }

            public ActionEndpoints(ZenohWireCodec codec, int domainId, string actionName, string actionTypeName,
                IReadOnlyDictionary<ZenohActionRole, ZenohServiceNaming> namings)
            {
                Codec = codec;
                DomainId = domainId;
                ActionName = actionName;
                ActionTypeName = actionTypeName;
                Namings = namings;
            }

            public string Name(ZenohActionRole role) => ZenohWireCodec.ActionRoleName("", ActionName, role);
            public string DdsTypeName(ZenohActionRole role) => Namings[role].DdsTypeName;
            public string? TypeHash(ZenohActionRole role) => Namings[role].TypeHash;

            public string KeyExpr(ZenohActionRole role) =>
                Codec.MakeEntityKeyExpr(DomainId, Name(role), DdsTypeName(role), TypeHash(role));
        }

        internal ActionEndpoints MakeActionEndpoints(string name, string actionTypeName, ActionRoleTypeHashes h)
        {
            if (string.IsNullOrEmpty(name))
                throw TransportException.InvalidConfiguration("Action name cannot be empty");
            if (string.IsNullOrEmpty(actionTypeName))
                throw TransportException.InvalidConfiguration("Action type name cannot be empty");
            var (cfg, codec) = OpenState();
            var distro = codec.Distro;

            ZenohServiceNaming Service(ZenohActionRole role, string? serviceHash, string? requestHash) =>
                ZenohServiceNaming.Resolve(
                    distro,
                    ZenohWireCodec.DdsTypeName(role, actionTypeName),
                    serviceHash,
                    ZenohWireCodec.LegacyRequestDDSTypeName(role, actionTypeName) ?? "",
                    requestHash);

            ZenohServiceNaming Topic(ZenohActionRole role, string? hash) =>
                new ZenohServiceNaming(ZenohWireCodec.DdsTypeName(role, actionTypeName),
                    distro.SupportsTypeHash() ? hash : null, false);

            var namings = new Dictionary<ZenohActionRole, ZenohServiceNaming>
            {
                [ZenohActionRole.SendGoal] = Service(ZenohActionRole.SendGoal, h.SendGoalService, h.SendGoalRequest),
                [ZenohActionRole.CancelGoal] = Service(ZenohActionRole.CancelGoal, h.CancelGoalService, h.CancelGoalRequest),
                [ZenohActionRole.GetResult] = Service(ZenohActionRole.GetResult, h.GetResultService, h.GetResultRequest),
                [ZenohActionRole.Feedback] = Topic(ZenohActionRole.Feedback, h.FeedbackMessage),
                [ZenohActionRole.Status] = Topic(ZenohActionRole.Status, h.StatusArray),
            };
            if (namings.Values.Any(n => n.IsLegacy))
                ZenohServiceHashFallbackLog.Shared.ReportOnce(actionTypeName);
            return new ActionEndpoints(codec, cfg.DomainId, name, actionTypeName, namings);
        }

        /// <summary>
        /// The QoS of an action's status topic: reliable, transient-local, keep-last 1, as
        /// rcl_action's <c>rcl_action_qos_profile_status_default</c>.
        /// </summary>
        internal static readonly TransportQoS ActionStatusQoS =
            new TransportQoS(TransportReliability.Reliable, TransportDurability.TransientLocal, TransportHistory.KeepLast(1));

        /// <summary>
        /// The tokens of an action, each with a new entity id: <paramref name="serviceKind"/> for its three
        /// services, <paramref name="topicKind"/> (<c>MP</c> / <c>MS</c>) for its feedback and status.
        /// </summary>
        internal Dictionary<ZenohActionRole, string> MakeActionTokens(ActionEndpoints endpoints,
            ServiceEntityKind serviceKind, string topicKind, TransportQoS qos, ZenohNodeIdentity node)
        {
            var tokens = new Dictionary<ZenohActionRole, string>();
            foreach (var role in TokenRoleOrder)
            {
                tokens[role] = MakeEntityToken(
                    role.IsService() ? serviceKind.RawValue() : topicKind, endpoints.Codec, endpoints.DomainId,
                    endpoints.Name(role), endpoints.DdsTypeName(role), endpoints.TypeHash(role),
                    role == ZenohActionRole.Status ? ActionStatusQoS : qos, node);
            }
            return tokens;
        }

        /// <summary>
        /// Declare the tokens of an action, its three services first, then its feedback and status
        /// topics. On a failure, closes the tokens already declared and rethrows.
        /// </summary>
        internal List<IZenohLivelinessTokenHandle> DeclareActionTokens(Dictionary<ZenohActionRole, string> tokens)
        {
            var handles = new List<IZenohLivelinessTokenHandle>();
            try
            {
                foreach (var role in TokenRoleOrder) handles.Add(DeclareToken(tokens[role]));
            }
            catch
            {
                foreach (var handle in handles) TryIgnore(handle.Close);
                throw;
            }
            return handles;
        }

        // MARK: - Internal lock helpers

        private List<ZenohTransportActionServerImpl> TakeAllActionServers()
        {
            lock (_publishersLock)
            {
                var output = _actionServers.ToList();
                _actionServers.Clear();
                return output;
            }
        }

        private List<ZenohTransportActionClientImpl> TakeAllActionClients()
        {
            lock (_publishersLock)
            {
                var output = _actionClients.ToList();
                _actionClients.Clear();
                return output;
            }
        }
    }

    // MARK: - Zenoh Transport Action Server

    internal sealed class ZenohTransportActionServerImpl : ITransportActionServer
    {
        private readonly IZenohClient _client;
        public string Name { get; }
        private readonly TransportActionServerHandlers _handlers;
        internal string SendGoalKeyExpr { get; }
        internal string CancelGoalKeyExpr { get; }
        internal string GetResultKeyExpr { get; }
        internal string FeedbackKeyExpr { get; }
        internal string StatusKeyExpr { get; }
        private readonly ZenohActionSampleWriter _feedbackWriter;
        private readonly ZenohActionSampleWriter _statusWriter;
        private readonly ZenohWireCodec _replyCodec;

        private List<IZenohQueryableHandle> _queryables = new List<IZenohQueryableHandle>();
        private List<IZenohLivelinessTokenHandle> _livelinessTokens = new List<IZenohLivelinessTokenHandle>();
        private readonly object _lock = new object();
        private bool _closed;

        public bool IsActive
        {
            get { lock (_lock) return !_closed && _queryables.Count > 0; }
        }

        internal ZenohTransportActionServerImpl(IZenohClient client, string name, TransportActionServerHandlers handlers,
            string sendGoalKeyExpr, string cancelGoalKeyExpr, string getResultKeyExpr, string feedbackKeyExpr,
            string statusKeyExpr, ZenohWireCodec replyCodec, ZenohActionSampleWriter feedbackWriter,
            ZenohActionSampleWriter statusWriter)
        {
            _client = client;
            Name = name;
            _handlers = handlers;
            SendGoalKeyExpr = sendGoalKeyExpr;
            CancelGoalKeyExpr = cancelGoalKeyExpr;
            GetResultKeyExpr = getResultKeyExpr;
            FeedbackKeyExpr = feedbackKeyExpr;
            StatusKeyExpr = statusKeyExpr;
            _replyCodec = replyCodec;
            _feedbackWriter = feedbackWriter;
            _statusWriter = statusWriter;
        }

        internal void Attach(List<IZenohQueryableHandle> queryables, List<IZenohLivelinessTokenHandle> livelinessTokens)
        {
            lock (_lock)
            {
                _queryables = queryables;
                _livelinessTokens = livelinessTokens;
            }
        }

        /// <summary>Runs <paramref name="work"/> on the thread pool, then replies (or replies with the error).</summary>
        private void Answer(IZenohQueryHandle query, Func<byte[], Task<byte[]>> work)
        {
            var payload = query.Payload;
            var replyAttachment = ZenohServiceAttachment.Reply(query.Attachment, _replyCodec);
            Task.Run(async () =>
            {
                try
                {
                    var reply = await work(payload).ConfigureAwait(false);
                    ZenohTransportSession.TryIgnore(() => query.Reply(reply, replyAttachment));
                }
                catch (Exception e)
                {
                    ZenohTransportSession.TryIgnore(() => query.ReplyError(e.Message));
                }
            });
        }

        internal void HandleSendGoalQuery(IZenohQueryHandle query)
        {
            var captured = _handlers;
            Answer(query, async payload =>
            {
                var (goalId, goalCDR) = ActionFrameDecoder.DecodeSendGoalRequest(payload);
                var (accepted, sec, nsec) = await captured.OnSendGoal(goalId, goalCDR).ConfigureAwait(false);
                return ActionFrameDecoder.EncodeSendGoalResponse(accepted, sec, nsec);
            });
        }

        internal void HandleCancelGoalQuery(IZenohQueryHandle query)
        {
            var captured = _handlers;
            Answer(query, payload => captured.OnCancelGoal(payload));
        }

        internal void HandleGetResultQuery(IZenohQueryHandle query)
        {
            var captured = _handlers;
            Answer(query, async payload =>
            {
                var goalId = ActionFrameDecoder.DecodeGetResultRequest(payload);
                var ack = await captured.OnGetResult(goalId).ConfigureAwait(false);
                return ActionFrameDecoder.EncodeGetResultResponse(ack.Status, ack.ResultCDR);
            });
        }

        public void PublishFeedback(byte[] goalId, byte[] feedbackCDR) =>
            _feedbackWriter.Put(ActionFrameDecoder.EncodeFeedbackMessage(goalId, feedbackCDR));

        public void PublishStatus(IReadOnlyList<ActionStatusEntry> entries) =>
            _statusWriter.Put(ActionFrameDecoder.EncodeStatusArray(entries));

        public void Close()
        {
            List<IZenohQueryableHandle> qs;
            List<IZenohLivelinessTokenHandle> tokens;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                qs = _queryables;
                tokens = _livelinessTokens;
                _queryables = new List<IZenohQueryableHandle>();
                _livelinessTokens = new List<IZenohLivelinessTokenHandle>();
            }
            foreach (var token in tokens) ZenohTransportSession.TryIgnore(token.Close);
            foreach (var q in qs) ZenohTransportSession.TryIgnore(q.Close);
            CloseSampleWriters();
        }

        internal void CloseSampleWriters()
        {
            _feedbackWriter.Close();
            _statusWriter.Close();
        }
    }

    // MARK: - Action Sample Writer

    /// <summary>
    /// Sends the samples of one action server topic (feedback or status) through a declared publisher.
    /// Every sample carries the 33-byte rmw_zenoh attachment: rmw_zenoh_cpp drops a sample without one.
    /// </summary>
    internal sealed class ZenohActionSampleWriter
    {
        private readonly object _lock = new object();
        private IZenohPublisherHandle? _publisher;
        private readonly ZenohWireCodec _codec;
        private readonly byte[] _gid;
        private long _sequenceNumber;

        public ZenohActionSampleWriter(IZenohPublisherHandle publisher, ZenohWireCodec codec, byte[] gid)
        {
            _publisher = publisher;
            _codec = codec;
            _gid = gid;
        }

        /// <summary>Sends under the lock so that sequence numbers go out in order.</summary>
        public void Put(byte[] payload)
        {
            lock (_lock)
            {
                if (_publisher == null) throw TransportException.PublisherClosed();
                var attachment = _codec.BuildAttachment(_sequenceNumber, ZenohServiceAttachment.NowNsec(), _gid);
                _sequenceNumber += 1;
                _publisher.Put(payload, attachment);
            }
        }

        public void Close()
        {
            IZenohPublisherHandle? p;
            lock (_lock)
            {
                p = _publisher;
                _publisher = null;
            }
            if (p != null) ZenohTransportSession.TryIgnore(p.Close);
        }
    }

    // MARK: - Zenoh Transport Action Client

    /// <summary>
    /// Action client over Zenoh. Deviation from Swift: feedback and status samples are applied to the
    /// pending table synchronously on the subscriber callback (the table is lock-based), which keeps
    /// their arrival order without the Swift inbound event pump (so no drain barrier is needed).
    /// </summary>
    internal sealed class ZenohTransportActionClientImpl : ITransportActionClient
    {
        private readonly IZenohClient _client;
        public string Name { get; }
        internal string SendGoalKeyExpr { get; }
        internal string CancelGoalKeyExpr { get; }
        internal string GetResultKeyExpr { get; }
        internal string FeedbackKeyExpr { get; }
        internal string StatusKeyExpr { get; }

        private readonly ZenohWireCodec _codec;
        private readonly byte[] _gid;
        private readonly IReadOnlyList<string> _serverQueryKeyExprs;

        private IZenohSubscriberHandle? _feedbackSub;
        private IZenohSubscriberHandle? _statusSub;
        private List<IZenohLivelinessTokenHandle> _livelinessTokens = new List<IZenohLivelinessTokenHandle>();
        private readonly object _lock = new object();
        private bool _closed;
        private long _nextSeq;

        internal readonly ActionPendingTable Pending = new ActionPendingTable();

        public bool IsActive
        {
            get { lock (_lock) return !_closed; }
        }

        internal ZenohTransportActionClientImpl(IZenohClient client, string name, string sendGoalKeyExpr,
            string cancelGoalKeyExpr, string getResultKeyExpr, string feedbackKeyExpr, string statusKeyExpr,
            ZenohWireCodec codec, byte[] gid, IReadOnlyList<string> serverQueryKeyExprs)
        {
            _client = client;
            Name = name;
            SendGoalKeyExpr = sendGoalKeyExpr;
            CancelGoalKeyExpr = cancelGoalKeyExpr;
            GetResultKeyExpr = getResultKeyExpr;
            FeedbackKeyExpr = feedbackKeyExpr;
            StatusKeyExpr = statusKeyExpr;
            _codec = codec;
            _gid = gid;
            _serverQueryKeyExprs = serverQueryKeyExprs;
        }

        internal void Attach(IZenohSubscriberHandle feedbackSub, IZenohSubscriberHandle statusSub,
            List<IZenohLivelinessTokenHandle> livelinessTokens)
        {
            lock (_lock)
            {
                _feedbackSub = feedbackSub;
                _statusSub = statusSub;
                _livelinessTokens = livelinessTokens;
            }
        }

        /// <summary>
        /// Wait until a server announces all three action services (<c>SS</c> tokens), as
        /// rcl_action_server_is_available does.
        /// </summary>
        public async Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            if (await ZenohServiceDiscovery.WaitForServersAsync(_client, _serverQueryKeyExprs, timeout,
                    cancellationToken: cancellationToken).ConfigureAwait(false))
                return;
            throw TransportException.ActionServerUnavailable();
        }

        public async Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));
            var feedback = new AsyncQueue<byte[]>();
            var status = new AsyncQueue<ActionStatusUpdate>();
            Pending.RegisterStreams(goalId, feedback, status);

            var frame = ActionFrameDecoder.EncodeSendGoalRequest(goalId, goalCDR);
            (bool Accepted, int StampSec, uint StampNanosec) resp;
            try
            {
                var replyCDR = await GetOnceAsync(SendGoalKeyExpr, frame, acceptanceTimeout, cancellationToken)
                    .ConfigureAwait(false);
                resp = ActionFrameDecoder.DecodeSendGoalResponse(replyCDR);
            }
            catch
            {
                // The caller never received a handle for this goal: drop the pending entry.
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
            var frame = ActionFrameDecoder.EncodeGetResultRequest(goalId);
            var replyCDR = await GetOnceAsync(GetResultKeyExpr, frame, timeout, cancellationToken).ConfigureAwait(false);
            var (status, resultCDR) = ActionFrameDecoder.DecodeGetResultResponse(replyCDR);
            // Samples are applied synchronously on arrival, so everything received before the reply
            // has already reached the table: drop the per-goal entry.
            Pending.Cancel(goalId);
            return new GetResultAck(status, resultCDR);
        }

        public async Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            var frame = ActionFrameDecoder.EncodeCancelGoalRequest(goalId, beforeStampSec, beforeStampNanosec);
            var replyCDR = await GetOnceAsync(CancelGoalKeyExpr, frame, timeout, cancellationToken).ConfigureAwait(false);
            return ActionFrameDecoder.DecodeCancelGoalResponse(replyCDR);
        }

        public void Close()
        {
            IZenohSubscriberHandle? fb, st;
            List<IZenohLivelinessTokenHandle> tokens;
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
                fb = _feedbackSub;
                st = _statusSub;
                tokens = _livelinessTokens;
                _feedbackSub = null;
                _statusSub = null;
                _livelinessTokens = new List<IZenohLivelinessTokenHandle>();
            }
            Pending.FinishAll();
            if (fb != null) ZenohTransportSession.TryIgnore(fb.Close);
            if (st != null) ZenohTransportSession.TryIgnore(st.Close);
            foreach (var token in tokens) ZenohTransportSession.TryIgnore(token.Close);
        }

        internal void HandleFeedbackSample(byte[] payload)
        {
            (byte[] GoalId, byte[] FeedbackCDR) decoded;
            try
            {
                decoded = ActionFrameDecoder.DecodeFeedbackMessage(payload);
            }
            catch
            {
                return;
            }
            Pending.YieldFeedback(decoded.GoalId, decoded.FeedbackCDR);
        }

        internal void HandleStatusSample(byte[] payload)
        {
            List<ActionStatusEntry> entries;
            try
            {
                entries = ActionFrameDecoder.DecodeStatusArray(payload);
            }
            catch
            {
                return;
            }
            foreach (var e in entries) Pending.YieldStatus(e.Uuid, e.Status);
        }

        /// <summary>The 33-byte attachment of the next request.</summary>
        private byte[] NextRequestAttachment()
        {
            var seq = Interlocked.Increment(ref _nextSeq);
            return _codec.BuildAttachment(seq, ZenohServiceAttachment.NowNsec(), _gid);
        }

        private Task<byte[]> GetOnceAsync(string keyExpr, byte[] payload, TimeSpan timeout,
            CancellationToken cancellationToken)
        {
            var timeoutMs = timeout.ZenohQueryTimeoutMs();
            var attachment = NextRequestAttachment();
            var state = new ActionGetOnceState(timeout);
            if (cancellationToken.IsCancellationRequested)
            {
                state.Fail(TransportException.RequestCancelled());
                return state.Task;
            }
            var registration = cancellationToken.Register(() => state.Fail(TransportException.RequestCancelled()));
            try
            {
                _client.Get(keyExpr, payload, attachment, timeoutMs,
                    reply =>
                    {
                        if (reply.IsSuccess) state.CaptureReply(reply.Sample!.Payload);
                    },
                    state.Finish);
            }
            catch (Exception e)
            {
                state.Fail(e);
            }
            return AwaitAndDispose(state.Task, registration);
        }

        private static async Task<byte[]> AwaitAndDispose(Task<byte[]> task, CancellationTokenRegistration registration)
        {
            try
            {
                return await task.ConfigureAwait(false);
            }
            finally
            {
                registration.Dispose();
            }
        }

        /// <summary>
        /// Coordinates one in-flight get so reply / finish / fail resolve once. The first reply is
        /// captured; finish resolves with it, or with <c>RequestTimeout</c> when none came.
        /// </summary>
        private sealed class ActionGetOnceState
        {
            private readonly object _lock = new object();
            private readonly TimeSpan _timeout;
            private byte[]? _receivedPayload;
            private bool _resolved;
            private readonly TaskCompletionSource<byte[]> _tcs =
                new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);

            public ActionGetOnceState(TimeSpan timeout) => _timeout = timeout;

            public Task<byte[]> Task => _tcs.Task;

            public void CaptureReply(byte[] payload)
            {
                lock (_lock)
                {
                    if (_receivedPayload == null) _receivedPayload = payload;
                }
            }

            public void Finish()
            {
                byte[]? payload;
                lock (_lock)
                {
                    if (_resolved) return;
                    _resolved = true;
                    payload = _receivedPayload;
                }
                if (payload != null) _tcs.TrySetResult(payload);
                else _tcs.TrySetException(TransportException.RequestTimeout(_timeout));
            }

            public void Fail(Exception error)
            {
                lock (_lock)
                {
                    if (_resolved) return;
                    _resolved = true;
                }
                _tcs.TrySetException(error);
            }
        }
    }
}
