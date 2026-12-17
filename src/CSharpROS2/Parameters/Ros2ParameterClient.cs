// Port of swift-ros2 Sources/SwiftROS2/Parameters/ROS2ParameterClient.swift
// A client that talks to a remote node's six rcl_interfaces parameter services.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Internal;
using RclInterfaces.Srv;

namespace CSharpROS2
{
    /// <summary>
    /// High-level client for a remote node's six parameter services. Construct one with
    /// <see cref="Ros2Node.CreateParameterClientAsync"/>. Thread-safe.
    /// </summary>
    /// <example><code>
    /// var pc = await node.CreateParameterClientAsync("/talker");
    /// await pc.WaitForServiceAsync(TimeSpan.FromSeconds(2));
    /// await pc.SetParametersAsync(new[] { new Ros2Parameter("rate", 60L) });
    /// </code></example>
    public sealed class Ros2ParameterClient : IAsyncDisposable
    {
        public string RemoteNodeName { get; }
        public TimeSpan DefaultTimeout { get; }

        private readonly Ros2Client<GetParameters_Request, GetParameters_Response> _getParametersClient;
        private readonly Ros2Client<SetParameters_Request, SetParameters_Response> _setParametersClient;
        private readonly Ros2Client<SetParametersAtomically_Request, SetParametersAtomically_Response> _setParametersAtomicallyClient;
        private readonly Ros2Client<ListParameters_Request, ListParameters_Response> _listParametersClient;
        private readonly Ros2Client<DescribeParameters_Request, DescribeParameters_Response> _describeParametersClient;
        private readonly Ros2Client<GetParameterTypes_Request, GetParameterTypes_Response> _getParameterTypesClient;

        private readonly object _lock = new object();
        private bool _closed;
        private readonly TeardownQueue _teardownQueue;

        private Ros2ParameterClient(string remoteNodeName, TimeSpan defaultTimeout, TeardownQueue teardownQueue,
            Ros2Client<GetParameters_Request, GetParameters_Response> get,
            Ros2Client<SetParameters_Request, SetParameters_Response> set,
            Ros2Client<SetParametersAtomically_Request, SetParametersAtomically_Response> setAtomically,
            Ros2Client<ListParameters_Request, ListParameters_Response> list,
            Ros2Client<DescribeParameters_Request, DescribeParameters_Response> describe,
            Ros2Client<GetParameterTypes_Request, GetParameterTypes_Response> getTypes)
        {
            RemoteNodeName = remoteNodeName;
            DefaultTimeout = defaultTimeout;
            _teardownQueue = teardownQueue;
            _getParametersClient = get;
            _setParametersClient = set;
            _setParametersAtomicallyClient = setAtomically;
            _listParametersClient = list;
            _describeParametersClient = describe;
            _getParameterTypesClient = getTypes;
        }

        /// <summary>Creates the six service clients on <paramref name="node"/>.</summary>
        public static async Task<Ros2ParameterClient> CreateAsync(Ros2Node node, string remoteNodeName, TimeSpan? defaultTimeout = null)
        {
            var get = await node.CreateClientAsync(GetParameters.Descriptor, $"{remoteNodeName}/get_parameters").ConfigureAwait(false);
            var set = await node.CreateClientAsync(SetParameters.Descriptor, $"{remoteNodeName}/set_parameters").ConfigureAwait(false);
            var setAtomically = await node.CreateClientAsync(SetParametersAtomically.Descriptor,
                $"{remoteNodeName}/set_parameters_atomically").ConfigureAwait(false);
            var list = await node.CreateClientAsync(ListParameters.Descriptor, $"{remoteNodeName}/list_parameters").ConfigureAwait(false);
            var describe = await node.CreateClientAsync(DescribeParameters.Descriptor,
                $"{remoteNodeName}/describe_parameters").ConfigureAwait(false);
            var getTypes = await node.CreateClientAsync(GetParameterTypes.Descriptor,
                $"{remoteNodeName}/get_parameter_types").ConfigureAwait(false);
            return new Ros2ParameterClient(remoteNodeName, defaultTimeout ?? TimeSpan.FromSeconds(5),
                node.Context.TeardownQueue, get, set, setAtomically, list, describe, getTypes);
        }

        /// <summary>
        /// Closes the six service clients and completes once they are closed. The closes run on the context's
        /// serial teardown thread. A later call returns at once.
        /// </summary>
        public Task CloseAsync()
        {
            lock (_lock)
            {
                if (_closed) return Task.CompletedTask;
                _closed = true;
            }
            return _teardownQueue.RunAsync(CancelClients);
        }

        /// <summary>Same as <see cref="CloseAsync"/>.</summary>
        public ValueTask DisposeAsync() => new ValueTask(CloseAsync());

        private void CancelClients()
        {
            _teardownQueue.AssertOnQueue();
            _getParametersClient.Cancel();
            _setParametersClient.Cancel();
            _setParametersAtomicallyClient.Cancel();
            _listParametersClient.Cancel();
            _describeParametersClient.Cancel();
            _getParameterTypesClient.Cancel();
        }

        public async Task<IReadOnlyList<Ros2ParameterValue>> GetParametersAsync(IReadOnlyList<string> names,
            TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new GetParameters_Request { Names = names.ToArray() };
            var resp = await _getParametersClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken).ConfigureAwait(false);
            return resp.Values.Select(WireBridge.FromWire).ToList();
        }

        public async Task<IReadOnlyList<Ros2SetParametersResult>> SetParametersAsync(IReadOnlyList<Ros2Parameter> ps,
            TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new SetParameters_Request { Parameters = ps.Select(p => p.ToWire()).ToArray() };
            var resp = await _setParametersClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken).ConfigureAwait(false);
            return resp.Results.Select(r => new Ros2SetParametersResult(r.Successful, r.Reason)).ToList();
        }

        public async Task<Ros2SetParametersResult> SetParametersAtomicallyAsync(IReadOnlyList<Ros2Parameter> ps,
            TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new SetParametersAtomically_Request { Parameters = ps.Select(p => p.ToWire()).ToArray() };
            var resp = await _setParametersAtomicallyClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken)
                .ConfigureAwait(false);
            return new Ros2SetParametersResult(resp.Result.Successful, resp.Result.Reason);
        }

        public async Task<Ros2ListParametersResult> ListParametersAsync(IReadOnlyList<string>? prefixes = null,
            ulong depth = 0, TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new ListParameters_Request { Prefixes = (prefixes ?? Array.Empty<string>()).ToArray(), Depth = depth };
            var resp = await _listParametersClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken).ConfigureAwait(false);
            return new Ros2ListParametersResult(resp.Result.Names, resp.Result.Prefixes);
        }

        public async Task<IReadOnlyList<Ros2ParameterDescriptor>> DescribeParametersAsync(IReadOnlyList<string> names,
            TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new DescribeParameters_Request { Names = names.ToArray() };
            var resp = await _describeParametersClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken)
                .ConfigureAwait(false);
            return resp.Descriptors.Select(WireBridge.FromWire).ToList();
        }

        public async Task<IReadOnlyList<Ros2ParameterType>> GetParameterTypesAsync(IReadOnlyList<string> names,
            TimeSpan? timeout = null, CancellationToken cancellationToken = default)
        {
            var req = new GetParameterTypes_Request { Names = names.ToArray() };
            var resp = await _getParameterTypesClient.CallAsync(req, timeout ?? DefaultTimeout, cancellationToken)
                .ConfigureAwait(false);
            return resp.Types.Select(t => t <= 9 ? (Ros2ParameterType)t : Ros2ParameterType.NotSet).ToList();
        }

        /// <summary>
        /// Wait until every one of the six underlying clients reports that a matching service is reachable,
        /// or until <paramref name="timeout"/> elapses. Each wait sees the same budget; the first failure
        /// cancels the rest and is rethrown.
        /// </summary>
        public async Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            using (var cts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken))
            {
                var tasks = new List<Task>
                {
                    _getParametersClient.WaitForServiceAsync(timeout, cts.Token),
                    _setParametersClient.WaitForServiceAsync(timeout, cts.Token),
                    _setParametersAtomicallyClient.WaitForServiceAsync(timeout, cts.Token),
                    _listParametersClient.WaitForServiceAsync(timeout, cts.Token),
                    _describeParametersClient.WaitForServiceAsync(timeout, cts.Token),
                    _getParameterTypesClient.WaitForServiceAsync(timeout, cts.Token),
                };
                var pending = new List<Task>(tasks);
                while (pending.Count > 0)
                {
                    var done = await Task.WhenAny(pending).ConfigureAwait(false);
                    pending.Remove(done);
                    if (done.IsFaulted || done.IsCanceled)
                    {
                        cts.Cancel();
                        await done.ConfigureAwait(false); // rethrows the first failure
                    }
                }
            }
        }
    }
}
