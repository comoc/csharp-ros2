// Port of swift-ros2 Sources/SwiftROS2/ServiceError.swift
// Public error type for the service-call surface.

using System;
using System.Globalization;
using CSharpROS2.Transport;

namespace CSharpROS2
{
    /// <summary>The cases of Swift's <c>ServiceError</c>.</summary>
    public enum ServiceErrorKind
    {
        /// <summary>The call did not complete within the supplied deadline.</summary>
        Timeout,
        /// <summary>The service was not reachable.</summary>
        ServiceUnavailable,
        /// <summary>The remote service handler threw.</summary>
        HandlerFailed,
        /// <summary>Encoding the typed request to CDR failed (client side).</summary>
        RequestEncodingFailed,
        /// <summary>Decoding the CDR request bytes into the typed request failed (server side).</summary>
        RequestDecodingFailed,
        /// <summary>Decoding the CDR response into the typed response failed (client side).</summary>
        ResponseDecodingFailed,
        /// <summary>Encoding the typed response to CDR failed (server side).</summary>
        ResponseEncodingFailed,
        /// <summary>The client was closed before / during the call.</summary>
        ClientClosed,
        /// <summary>The server was closed before / during the call.</summary>
        ServerClosed,
        /// <summary>The call was cancelled.</summary>
        TaskCancelled,
        /// <summary>Any other transport-level error (<see cref="Exception.InnerException"/> is the <see cref="TransportException"/>).</summary>
        TransportError,
        /// <summary>An unexpected error that is not a <see cref="TransportException"/> (kept as <see cref="Exception.InnerException"/>).</summary>
        Underlying,
    }

    /// <summary>
    /// Errors thrown by <see cref="Ros2Service{TRequest,TResponse}"/> and <see cref="Ros2Client{TRequest,TResponse}"/>.
    /// Lower-level <see cref="TransportException"/>s are mapped into the service-shaped kinds.
    /// </summary>
    public sealed class ServiceException : Exception
    {
        public ServiceErrorKind Kind { get; }

        /// <summary>The message of the kinds that carry one, else null.</summary>
        public string? Detail { get; }

        /// <summary>The deadline of <see cref="ServiceErrorKind.Timeout"/>, else null.</summary>
        public TimeSpan? Timeout { get; }

        private ServiceException(ServiceErrorKind kind, string message, string? detail = null, TimeSpan? timeout = null,
            Exception? inner = null) : base(message, inner)
        {
            Kind = kind;
            Detail = detail;
            Timeout = timeout;
        }

        public static ServiceException TimedOut(TimeSpan d) => new ServiceException(ServiceErrorKind.Timeout,
            $"Service call timed out after {d.TotalSeconds.ToString(CultureInfo.InvariantCulture)} seconds", timeout: d);

        public static ServiceException ServiceUnavailable(string n) =>
            new ServiceException(ServiceErrorKind.ServiceUnavailable, $"Service unavailable: {n}", n);

        public static ServiceException HandlerFailed(string m) =>
            new ServiceException(ServiceErrorKind.HandlerFailed, $"Service handler failed: {m}", m);

        public static ServiceException RequestEncodingFailed(string m) =>
            new ServiceException(ServiceErrorKind.RequestEncodingFailed, $"Request encoding failed: {m}", m);

        public static ServiceException RequestDecodingFailed(string m) =>
            new ServiceException(ServiceErrorKind.RequestDecodingFailed, $"Request decoding failed: {m}", m);

        public static ServiceException ResponseDecodingFailed(string m) =>
            new ServiceException(ServiceErrorKind.ResponseDecodingFailed, $"Response decoding failed: {m}", m);

        public static ServiceException ResponseEncodingFailed(string m) =>
            new ServiceException(ServiceErrorKind.ResponseEncodingFailed, $"Response encoding failed: {m}", m);

        public static ServiceException ClientClosed() =>
            new ServiceException(ServiceErrorKind.ClientClosed, "Service client is closed");

        public static ServiceException ServerClosed() =>
            new ServiceException(ServiceErrorKind.ServerClosed, "Service server is closed");

        public static ServiceException TaskCancelled() =>
            new ServiceException(ServiceErrorKind.TaskCancelled, "Service call was cancelled");

        public static ServiceException FromTransport(TransportException e) =>
            new ServiceException(ServiceErrorKind.TransportError, e.Message, inner: e);

        public static ServiceException Underlying(Exception e) =>
            new ServiceException(ServiceErrorKind.Underlying, e.Message, inner: e);

        /// <summary>
        /// Map an error thrown by the underlying transport into the closest matching kind. Errors that are
        /// not <see cref="TransportException"/> are wrapped as <see cref="ServiceErrorKind.Underlying"/>.
        /// </summary>
        internal static ServiceException Mapping(Exception error)
        {
            if (error is ServiceException svc) return svc;
            if (!(error is TransportException transport)) return Underlying(error);
            switch (transport.Kind)
            {
                case TransportErrorKind.RequestTimeout: return TimedOut(transport.Duration ?? TimeSpan.Zero);
                case TransportErrorKind.RequestCancelled: return TaskCancelled();
                case TransportErrorKind.ServiceHandlerFailed: return HandlerFailed(transport.Detail ?? "");
                case TransportErrorKind.ConnectionTimeout:
                    return ServiceUnavailable($"connection timed out after {(long)(transport.Duration ?? TimeSpan.Zero).TotalSeconds}s");
                case TransportErrorKind.NotConnected: return ServiceUnavailable("not connected");
                case TransportErrorKind.SessionClosed: return ClientClosed();
                default: return FromTransport(transport);
            }
        }
    }
}
