// Port of swift-ros2 Sources/SwiftROS2/Parameters/Node+Parameters.swift, Node+ParameterCallbacks.swift,
// Node+ParameterServices.swift and Node+ParameterClient.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using RclInterfaces.Srv;

namespace CSharpROS2
{
    public sealed partial class Ros2Node
    {
        // MARK: - Declare / get / set / list / describe

        /// <summary>
        /// Declares <paramref name="name"/> with <paramref name="defaultValue"/> and returns the stored value.
        /// Throws <see cref="Ros2ParameterErrorKind.AlreadyDeclared"/> when the name is taken and
        /// <see cref="Ros2ParameterErrorKind.InvalidValue"/> when the value does not satisfy the descriptor (type
        /// or range). A read-only descriptor still accepts the declared value. The descriptor's name is pinned
        /// to <paramref name="name"/>, and its type, when not set, to <typeparamref name="T"/>'s.
        /// </summary>
        /// <typeparam name="T">
        /// <c>bool</c>, <c>int</c>, <c>long</c>, <c>double</c>, <c>string</c>, <c>byte[]</c>, <c>bool[]</c>,
        /// <c>long[]</c>, <c>double[]</c>, <c>string[]</c> or <see cref="Ros2ParameterValue"/>.
        /// </typeparam>
        public Task<T> DeclareParameterAsync<T>(string name, T defaultValue, Ros2ParameterDescriptor? descriptor = null)
        {
            try
            {
                var d = (descriptor ?? new Ros2ParameterDescriptor()).Clone();
                d.Name = name;
                var value = Ros2ParameterConvertible.ToParameterValue(defaultValue);
                if (d.Type == Ros2ParameterType.NotSet)
                {
                    d.Type = typeof(T) == typeof(Ros2ParameterValue) ? value.Type : Ros2ParameterConvertible.ParameterType<T>();
                }
                var stored = ParameterStore.Declare(name, value, d);
                return Task.FromResult(Ros2ParameterConvertible.FromParameterValue<T>(stored));
            }
            catch (Exception e)
            {
                return Task.FromException<T>(e);
            }
        }

        /// <summary>Undeclares <paramref name="name"/>; throws <see cref="Ros2ParameterErrorKind.NotDeclared"/>.</summary>
        public Task UndeclareParameterAsync(string name)
        {
            try
            {
                ParameterStore.Undeclare(name);
                return Task.CompletedTask;
            }
            catch (Exception e)
            {
                return Task.FromException(e);
            }
        }

        public Task<bool> HasParameterAsync(string name) => Task.FromResult(ParameterStore.Has(name));

        /// <summary>
        /// The declared names (sorted) matching <paramref name="prefixes"/> (each name equal to a prefix or
        /// below it after a dot) and within <paramref name="depth"/> dot levels (0: unlimited), plus their prefixes.
        /// </summary>
        public Task<Ros2ListParametersResult> ListParametersAsync(IReadOnlyList<string>? prefixes = null, ulong depth = 0) =>
            Task.FromResult(ParameterStore.List(prefixes ?? Array.Empty<string>(), depth));

        /// <summary>The parameter; throws <see cref="Ros2ParameterErrorKind.NotDeclared"/>.</summary>
        public Task<Ros2Parameter> GetParameterAsync(string name)
        {
            try
            {
                return Task.FromResult(ParameterStore.Get(name));
            }
            catch (Exception e)
            {
                return Task.FromException<Ros2Parameter>(e);
            }
        }

        /// <summary>The value of <paramref name="name"/> as <typeparamref name="T"/>, or <paramref name="defaultValue"/>
        /// when it is not declared or has a different type.</summary>
        public Task<T> GetParameterOrDefaultAsync<T>(string name, T defaultValue)
        {
            try
            {
                var p = ParameterStore.Get(name);
                return Task.FromResult(Ros2ParameterConvertible.FromParameterValue<T>(p.Value));
            }
            catch
            {
                return Task.FromResult(defaultValue);
            }
        }

        /// <summary>Sets one parameter; failures are reported in the result, never thrown.</summary>
        public Task<Ros2SetParametersResult> SetParameterAsync(Ros2Parameter p) => Task.FromResult(ParameterStore.Set(p));

        /// <summary>Sets each parameter independently; one result per parameter (after pre-set callbacks).</summary>
        public Task<IReadOnlyList<Ros2SetParametersResult>> SetParametersAsync(IReadOnlyList<Ros2Parameter> ps) =>
            Task.FromResult(ParameterStore.SetMany(ps));

        /// <summary>Sets all parameters or none.</summary>
        public Task<Ros2SetParametersResult> SetParametersAtomicallyAsync(IReadOnlyList<Ros2Parameter> ps) =>
            Task.FromResult(ParameterStore.SetAtomically(ps));

        /// <summary>The descriptor of <paramref name="name"/>; throws <see cref="Ros2ParameterErrorKind.NotDeclared"/>.</summary>
        public Task<Ros2ParameterDescriptor> DescribeParameterAsync(string name)
        {
            try
            {
                return Task.FromResult(ParameterStore.Describe(name));
            }
            catch (Exception e)
            {
                return Task.FromException<Ros2ParameterDescriptor>(e);
            }
        }

        // MARK: - Callbacks (rclcpp's pre-set / on-set / post-set)

        /// <summary>
        /// Register a pre-set callback. Runs first, before validation, and may rewrite the proposed list (e.g.
        /// inject co-dependent parameters). Callbacks of one node never run concurrently.
        /// </summary>
        public Task<Ros2ParameterCallbackHandle> SetPreSetParametersCallbackAsync(Action<List<Ros2Parameter>> callback) =>
            Task.FromResult(ParameterStore.RegisterPreSet(callback));

        /// <summary>
        /// Register an on-set callback. Runs after descriptor validation; returning a failure vetoes the batch.
        /// Vetoed batches emit no <c>ParameterEvent</c>.
        /// </summary>
        public Task<Ros2ParameterCallbackHandle> SetOnSetParametersCallbackAsync(
            Func<IReadOnlyList<Ros2Parameter>, Ros2SetParametersResult> callback) =>
            Task.FromResult(ParameterStore.RegisterOnSet(callback));

        /// <summary>Register a post-set callback. Runs after a successful write with the parameters applied.</summary>
        public Task<Ros2ParameterCallbackHandle> SetPostSetParametersCallbackAsync(Action<IReadOnlyList<Ros2Parameter>> callback) =>
            Task.FromResult(ParameterStore.RegisterPostSet(callback));

        /// <summary>Detach a callback. True if it was found and removed. Idempotent.</summary>
        public Task<bool> RemoveParameterCallbackAsync(Ros2ParameterCallbackHandle handle) =>
            Task.FromResult(ParameterStore.UnregisterCallback(handle));

        // MARK: - Parameter client

        /// <summary>
        /// A client of a remote node's six parameter services. <paramref name="remoteNode"/> is the fully
        /// qualified node name (e.g. <c>/talker</c>). <paramref name="defaultTimeout"/> null: 5 s.
        /// </summary>
        public Task<Ros2ParameterClient> CreateParameterClientAsync(string remoteNode, TimeSpan? defaultTimeout = null) =>
            Ros2ParameterClient.CreateAsync(this, remoteNode, defaultTimeout ?? TimeSpan.FromSeconds(5));

        // MARK: - Parameter services

        /// <summary>
        /// Register the six standard parameter services on <c>&lt;FullyQualifiedName&gt;/&lt;service&gt;</c>.
        /// <see cref="Ros2Context.CreateNodeAsync"/> calls this when <see cref="Ros2NodeOptions.StartParameterServices"/>
        /// is true (the default). A repeated call after a successful registration is a no-op; a call after a
        /// failed attempt re-runs the registration. Also installs the <c>/parameter_events</c> emitter.
        /// </summary>
        public async Task StartParameterServicesAsync()
        {
            if (!ParameterStore.MarkServicesStarted()) return;

            var store = ParameterStore;
            var fqn = FullyQualifiedName;
            try
            {
                await CreateServiceAsync(GetParameters.Descriptor, $"{fqn}/get_parameters",
                    req => HandleGetParameters(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
                await CreateServiceAsync(SetParameters.Descriptor, $"{fqn}/set_parameters",
                    req => HandleSetParameters(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
                await CreateServiceAsync(SetParametersAtomically.Descriptor, $"{fqn}/set_parameters_atomically",
                    req => HandleSetParametersAtomically(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
                await CreateServiceAsync(ListParameters.Descriptor, $"{fqn}/list_parameters",
                    req => HandleListParameters(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
                await CreateServiceAsync(DescribeParameters.Descriptor, $"{fqn}/describe_parameters",
                    req => HandleDescribeParameters(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
                await CreateServiceAsync(GetParameterTypes.Descriptor, $"{fqn}/get_parameter_types",
                    req => HandleGetParameterTypes(req, store), QosProfile.ServicesDefault).ConfigureAwait(false);
            }
            catch
            {
                // Release the latch so a future call can retry. The partially-registered services stay on the
                // node; DestroyAsync closes them.
                ParameterStore.ResetServicesStarted();
                throw;
            }

            InstallParameterEventEmitter();
        }

        internal static GetParameters_Response HandleGetParameters(GetParameters_Request request, ParameterStore store) =>
            new GetParameters_Response
            {
                Values = request.Names.Select(n => (store.Entry(n)?.Value ?? Ros2ParameterValue.NotSet).ToWire()).ToArray(),
            };

        internal static SetParameters_Response HandleSetParameters(SetParameters_Request request, ParameterStore store) =>
            new SetParameters_Response
            {
                Results = request.Parameters.Select(w =>
                {
                    var r = store.Set(WireBridge.FromWire(w));
                    return new RclInterfaces.Msg.SetParametersResult { Successful = r.Successful, Reason = r.Reason };
                }).ToArray(),
            };

        internal static SetParametersAtomically_Response HandleSetParametersAtomically(
            SetParametersAtomically_Request request, ParameterStore store)
        {
            var r = store.SetAtomically(request.Parameters.Select(WireBridge.FromWire).ToList());
            return new SetParametersAtomically_Response
            {
                Result = new RclInterfaces.Msg.SetParametersResult { Successful = r.Successful, Reason = r.Reason },
            };
        }

        internal static ListParameters_Response HandleListParameters(ListParameters_Request request, ParameterStore store)
        {
            var r = store.List(request.Prefixes, request.Depth);
            return new ListParameters_Response
            {
                Result = new RclInterfaces.Msg.ListParametersResult { Names = r.Names.ToArray(), Prefixes = r.Prefixes.ToArray() },
            };
        }

        internal static DescribeParameters_Response HandleDescribeParameters(DescribeParameters_Request request,
            ParameterStore store) =>
            new DescribeParameters_Response
            {
                Descriptors = request.Names.Select(name =>
                {
                    var entry = store.Entry(name);
                    if (entry != null) return entry.Value.Descriptor.ToWire();
                    // rclcpp returns a descriptor whose name echoes the request and whose type is NOT_SET.
                    return new RclInterfaces.Msg.ParameterDescriptor { Name = name, Type = 0 };
                }).ToArray(),
            };

        internal static GetParameterTypes_Response HandleGetParameterTypes(GetParameterTypes_Request request,
            ParameterStore store) =>
            new GetParameterTypes_Response
            {
                Types = request.Names.Select(n => (byte)(store.Entry(n)?.Descriptor.Type ?? Ros2ParameterType.NotSet)).ToArray(),
            };
    }
}
