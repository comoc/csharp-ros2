// Port of swift-ros2 Sources/SwiftROS2/Service.swift
// ROS 2 Service Server (typed wrapper around ITransportService)

using System;
using CSharpROS2.Messages;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// ROS 2 service server. Construct one with <see cref="Ros2Node.CreateServiceAsync{TRequest,TResponse}(IRos2ServiceType{TRequest,TResponse}, string, Func{TRequest, System.Threading.Tasks.Task{TResponse}}, QosProfile?)"/>;
    /// the node closes it on <see cref="Ros2Node.DestroyAsync"/>.
    /// </summary>
    /// <example><code>
    /// var svc = await node.CreateServiceAsync(Trigger.Descriptor, "/trigger",
    ///     req => new Trigger_Response { Success = true, Message = "ok" });
    /// </code></example>
    public sealed class Ros2Service<TRequest, TResponse> : INodeEntity, IDisposable
        where TRequest : ICdrSerializable, new()
        where TResponse : ICdrSerializable, new()
    {
        private readonly ITransportService _transport;
        private readonly object _lock = new object();
        private bool _closed;

        internal Ros2Service(ITransportService transport)
        {
            _transport = transport;
        }

        /// <summary>The service name supplied at construction (e.g. <c>/trigger</c>).</summary>
        public string Name => _transport.Name;

        /// <summary>Whether the service is still active.</summary>
        public bool IsActive
        {
            get
            {
                lock (_lock) return !_closed && _transport.IsActive;
            }
        }

        /// <summary>Cancel the service, closing the underlying transport handle.</summary>
        public void Cancel() => Close();

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.Service;

        void INodeEntity.CloseEntity() => Close();

        private void Close()
        {
            lock (_lock)
            {
                if (_closed) return;
                _closed = true;
            }
            try
            {
                _transport.Close();
            }
            catch
            {
                // Swift `try?`.
            }
        }

        /// <summary>Same as <see cref="Cancel"/>.</summary>
        public void Dispose() => Close();
    }
}
