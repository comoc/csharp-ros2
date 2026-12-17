// Port of swift-ros2 Sources/SwiftROS2/Client.swift
// ROS 2 Service Client (typed wrapper around ITransportClient)

using System;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>
    /// ROS 2 service client. Encodes the typed request into CDR, calls the underlying transport, and
    /// decodes the CDR response. Thread-safe.
    /// </summary>
    /// <example><code>
    /// var cli = await node.CreateClientAsync(Trigger.Descriptor, "/trigger");
    /// await cli.WaitForServiceAsync(TimeSpan.FromSeconds(2));
    /// var resp = await cli.CallAsync(new Trigger_Request(), TimeSpan.FromSeconds(5));
    /// </code></example>
    public sealed class Ros2Client<TRequest, TResponse> : INodeEntity, IDisposable
        where TRequest : ICdrSerializable, new()
        where TResponse : ICdrSerializable, new()
    {
        private readonly ITransportClient _transport;
        private readonly Ros2Distro _distro;
        private readonly object _lock = new object();
        private bool _closed;

        internal Ros2Client(ITransportClient transport, Ros2Distro distro)
        {
            _transport = transport;
            _distro = distro;
        }

        /// <summary>The service name supplied at construction.</summary>
        public string Name => _transport.Name;

        /// <summary>Whether the client is still active.</summary>
        public bool IsActive
        {
            get
            {
                lock (_lock) return !_closed && _transport.IsActive;
            }
        }

        /// <summary>Wait until a matching service is reachable, or throw if <paramref name="timeout"/> elapses.</summary>
        public async Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            try
            {
                await _transport.WaitForServiceAsync(timeout, cancellationToken).ConfigureAwait(false);
            }
            catch (Exception e)
            {
                throw ServiceException.Mapping(e);
            }
        }

        /// <summary>Send <paramref name="request"/> and await the typed response.</summary>
        /// <exception cref="ServiceException">On timeout, cancellation, transport or codec failure.</exception>
        public async Task<TResponse> CallAsync(TRequest request, TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            lock (_lock)
            {
                if (_closed) throw ServiceException.ClientClosed();
            }

            byte[] requestCDR;
            try
            {
                var encoder = new CdrEncoder(_distro);
                encoder.WriteEncapsulationHeader();
                request.Encode(encoder);
                requestCDR = encoder.ToArray();
            }
            catch (Exception e)
            {
                throw ServiceException.RequestEncodingFailed(e.Message);
            }

            byte[] responseCDR;
            try
            {
                responseCDR = await _transport.CallAsync(requestCDR, timeout, cancellationToken).ConfigureAwait(false);
            }
            catch (Exception e)
            {
                throw ServiceException.Mapping(e);
            }

            try
            {
                var decoder = new CdrDecoder(responseCDR, _distro);
                var response = new TResponse();
                response.Decode(decoder);
                return response;
            }
            catch (Exception e)
            {
                throw ServiceException.ResponseDecodingFailed(e.Message);
            }
        }

        /// <summary>Cancel the client, closing the underlying transport handle.</summary>
        public void Cancel() => Close();

        NodeEntityKind INodeEntity.NodeEntityKind => NodeEntityKind.Client;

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
