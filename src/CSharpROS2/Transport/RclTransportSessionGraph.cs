// Port of swift-ros2 Sources/SwiftROS2Transport/RclTransportSession+Graph.swift
// The topic graph of an RCL session: the publishers in rmw's graph cache.

using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace CSharpROS2.Transport
{
    internal sealed partial class RclTransportSession : ITopicGraphSession
    {
        /// <summary>The internal node the graph is read through; the leading underscore hides it from <c>ros2 node list</c>.</summary>
        internal const string GraphNodeName = "_swift_ros2_graph";

        /// <summary>The graph node's namespace, the root.</summary>
        internal const string GraphNodeNamespace = "/";

        /// <summary>
        /// Every publisher in rmw's graph cache, read through rcl's graph API. The first call creates
        /// the session's graph node; <see cref="Close"/> destroys it before the context. Each call runs
        /// on the thread pool under <see cref="GraphLock"/>. rmw fills the cache asynchronously after
        /// the context opens, so early results can be partial.
        /// </summary>
        public Task<IReadOnlyList<GraphPublisherEndpoint>> PublisherEndpointsAsync(CancellationToken cancellationToken = default) =>
            Task.Run(SnapshotPublishers, cancellationToken);

        private IReadOnlyList<GraphPublisherEndpoint> SnapshotPublishers()
        {
            lock (GraphLock)
            {
                if (!IsConnected) throw TransportException.NotConnected();
                IRclNodeHandle node;
                if (GraphNode != null)
                {
                    node = GraphNode;
                }
                else
                {
                    try
                    {
                        node = Client.CreateNode(GraphNodeName, GraphNodeNamespace);
                    }
                    catch (TransportException e) when (e.Kind == TransportErrorKind.NotConnected)
                    {
                        throw;
                    }
                    catch (System.Exception e)
                    {
                        throw TransportException.SessionUnhealthy($"cannot create the graph node: {e.Message}");
                    }
                    GraphNode = node;
                }
                IReadOnlyList<RclGraphPublisherRecord> records;
                try
                {
                    records = Client.GraphPublishers(node);
                }
                catch (TransportException)
                {
                    throw;
                }
                catch (System.Exception e)
                {
                    throw TransportException.SessionUnhealthy($"rcl graph query failed: {e.Message}");
                }
                return records.Select(FromRclRecord).ToList();
            }
        }

        /// <summary>
        /// Maps rmw's QoS policy values: only RELIABLE reads as reliable and only TRANSIENT_LOCAL as
        /// transient-local; everything else reads as best effort and volatile.
        /// </summary>
        internal static GraphPublisherEndpoint FromRclRecord(RclGraphPublisherRecord record) =>
            new GraphPublisherEndpoint(
                record.TopicName,
                record.TypeName,
                record.Reliability == RclGraphPublisherRecord.RmwReliabilityReliable
                    ? TransportReliability.Reliable : TransportReliability.BestEffort,
                record.Durability == RclGraphPublisherRecord.RmwDurabilityTransientLocal
                    ? TransportDurability.TransientLocal : TransportDurability.Volatile,
                record.NodeName,
                record.NodeNamespace);
    }
}
