// Port of swift-ros2 Sources/SwiftROS2Transport/ZenohTransportSession+Graph.swift
// The topic graph of a wire Zenoh session: the publishers rmw_zenoh_cpp announces.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport.Internal;
using CSharpROS2.Wire;

namespace CSharpROS2.Transport
{
    internal sealed partial class ZenohTransportSession
    {
        /// <summary>
        /// Every publisher of the domain, read from the <c>MP</c> liveliness tokens (one liveliness query per
        /// call), merged with the session's own publisher tokens and deduplicated by token.
        /// </summary>
        public async Task<IReadOnlyList<GraphPublisherEndpoint>> PublisherEndpointsAsync(
            CancellationToken cancellationToken = default)
        {
            var (config, codec) = OpenState();
            var keyExpr = codec.MakePublisherLivelinessQuery(config.DomainId);
            var timeoutMs = GraphLimits.Deadline.ZenohQueryTimeoutMs();
            var client = Client;
            var remote = await GraphQueries.TokensAsync((onReply, onFinish) =>
                client.LivelinessGet(keyExpr, timeoutMs,
                    reply =>
                    {
                        if (reply.IsSuccess) onReply(reply.Sample!.KeyExpr);
                    },
                    onFinish)).ConfigureAwait(false);
            var tokens = new HashSet<string>(remote);
            tokens.UnionWith(OwnPublisherTokens.Snapshot);
            return tokens
                .Select(ZenohWireCodec.ParsePublisherToken)
                .Where(info => info != null)
                .Select(info => FromZenohToken(info!))
                .ToList();
        }

        internal static GraphPublisherEndpoint FromZenohToken(ZenohPublisherTokenInfo info) =>
            new GraphPublisherEndpoint(
                info.TopicName,
                info.TypeName,
                info.Reliability == QoSPolicy.ReliabilityKind.Reliable ? TransportReliability.Reliable : TransportReliability.BestEffort,
                info.Durability == QoSPolicy.DurabilityKind.TransientLocal ? TransportDurability.TransientLocal : TransportDurability.Volatile,
                info.NodeName,
                info.NodeNamespace);
    }
}
