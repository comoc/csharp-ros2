// Port of swift-ros2 Tests/SwiftROS2Tests/Mocks/GatedTeardownSession.swift

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Api.Mocks
{
    /// <summary>Ordered record of the teardown calls a <see cref="GatedTeardownSession"/> received.</summary>
    internal sealed class TeardownLog
    {
        private readonly object _lock = new object();
        private readonly List<string> _events = new List<string>();

        public List<string> Events { get { lock (_lock) return _events.ToList(); } }

        public void Append(string e)
        {
            lock (_lock) _events.Add(e);
        }
    }

    /// <summary>Holds every caller of <see cref="Pass"/> until <see cref="Open"/> is called.</summary>
    internal sealed class TeardownGate
    {
        private readonly object _lock = new object();
        private bool _isOpen;
        private int _arrivals;

        public int Arrivals { get { lock (_lock) return _arrivals; } }

        public void Pass()
        {
            lock (_lock)
            {
                _arrivals++;
                Monitor.PulseAll(_lock);
                while (!_isOpen) Monitor.Wait(_lock);
            }
        }

        public void Open()
        {
            lock (_lock)
            {
                _isOpen = true;
                Monitor.PulseAll(_lock);
            }
        }

        public bool WaitForArrivals(int count, TimeSpan timeout)
        {
            var deadline = DateTime.UtcNow + timeout;
            lock (_lock)
            {
                while (_arrivals < count)
                {
                    var left = deadline - DateTime.UtcNow;
                    if (left <= TimeSpan.Zero || !Monitor.Wait(_lock, left)) return _arrivals >= count;
                }
                return true;
            }
        }
    }

    /// <summary>Counts calls that have finished.</summary>
    internal sealed class CompletionCounter
    {
        private readonly object _lock = new object();
        private int _count;

        public int Count { get { lock (_lock) return _count; } }

        public void Increment()
        {
            lock (_lock)
            {
                _count++;
                Monitor.PulseAll(_lock);
            }
        }

        public bool WaitFor(int target, TimeSpan timeout)
        {
            var deadline = DateTime.UtcNow + timeout;
            lock (_lock)
            {
                while (_count < target)
                {
                    var left = deadline - DateTime.UtcNow;
                    if (left <= TimeSpan.Zero || !Monitor.Wait(_lock, left)) return _count >= target;
                }
                return true;
            }
        }
    }

    /// <summary>An ITransportSession that records its teardown calls in order and can make them block.</summary>
    internal sealed class GatedTeardownSession : ITransportSession
    {
        public enum Step { Publisher, Subscriber, Service, Client, ActionServer, ActionClient, Session }

        public static string Raw(Step s) => s switch
        {
            Step.Publisher => "publisher",
            Step.Subscriber => "subscriber",
            Step.Service => "service",
            Step.Client => "client",
            Step.ActionServer => "actionServer",
            Step.ActionClient => "actionClient",
            _ => "session",
        };

        public TeardownLog Log { get; }
        private readonly TeardownGate? _gate;
        private readonly HashSet<Step> _gated;
        private readonly object _lock = new object();
        private bool _isConnected = true;
        private readonly List<GatedTransportEntity> _entities = new List<GatedTransportEntity>();
        private int? _servicesLeftBeforeFailure;

        public GatedTeardownSession(TeardownLog? log = null, TeardownGate? gate = null, IEnumerable<Step>? gated = null)
        {
            Log = log ?? new TeardownLog();
            _gate = gate;
            _gated = new HashSet<Step>(gated ?? Array.Empty<Step>());
        }

        public List<GatedTransportEntity> Entities { get { lock (_lock) return _entities.ToList(); } }

        /// <summary>Records the managed thread id of each teardown step.</summary>
        public List<(string Event, Thread Thread)> Threads { get; } = new List<(string, Thread)>();

        public void FailServiceCreation(int after)
        {
            lock (_lock) _servicesLeftBeforeFailure = after;
        }

        public void Teardown(Step step, string e)
        {
            lock (Threads) Threads.Add((e, Thread.CurrentThread));
            if (_gated.Contains(step)) _gate?.Pass();
            Log.Append(e);
        }

        public TransportType TransportType => TransportType.Zenoh;
        public string SessionId => "gated-teardown-session";
        public bool IsConnected { get { lock (_lock) return _isConnected; } }

        public Task OpenAsync(TransportConfig config, CancellationToken cancellationToken = default) => Task.CompletedTask;

        public void Close()
        {
            Teardown(Step.Session, "session.close");
            lock (_lock) _isConnected = false;
        }

        public void RegisterNode(string name, string @namespace) { }

        public void UnregisterNode(string name, string @namespace) => Log.Append($"unregister {name}");

        public ITransportPublisher CreatePublisher(string topic, string typeName, string? typeHash, TransportQoS qos) =>
            MakeEntity(Step.Publisher, topic);

        public ITransportSubscriber CreateSubscriber(string topic, string typeName, string? typeHash, TransportQoS qos,
            Action<byte[], ulong> handler) => MakeEntity(Step.Subscriber, topic);

        public ITransportService CreateServiceServer(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos, Func<byte[], Task<byte[]>> handler)
        {
            lock (_lock)
            {
                if (_servicesLeftBeforeFailure is int left)
                {
                    if (left <= 0) throw TransportException.ConnectionFailed("simulated service creation failure");
                    _servicesLeftBeforeFailure = left - 1;
                }
            }
            return MakeEntity(Step.Service, name);
        }

        public ITransportClient CreateServiceClient(string name, string serviceTypeName, string? requestTypeHash,
            string? responseTypeHash, TransportQoS qos) => MakeEntity(Step.Client, name);

        public ITransportActionServer CreateActionServer(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos, TransportActionServerHandlers handlers) =>
            MakeEntity(Step.ActionServer, name);

        public ITransportActionClient CreateActionClient(string name, string actionTypeName,
            ActionRoleTypeHashes roleTypeHashes, TransportQoS qos) => MakeEntity(Step.ActionClient, name);

        private GatedTransportEntity MakeEntity(Step step, string name)
        {
            var entity = new GatedTransportEntity(step, name, this);
            lock (_lock) _entities.Add(entity);
            return entity;
        }
    }

    internal sealed class GatedTransportEntity : ITransportPublisher, ITransportSubscriber, ITransportService,
        ITransportClient, ITransportActionServer, ITransportActionClient
    {
        public GatedTeardownSession.Step Step { get; }
        public string Topic { get; }
        public string Name => Topic;
        private readonly GatedTeardownSession _session;
        private readonly object _lock = new object();
        private bool _closed;
        private bool? _matched = true;

        public GatedTransportEntity(GatedTeardownSession.Step step, string name, GatedTeardownSession session)
        {
            Step = step;
            Topic = name;
            _session = session;
        }

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public bool? Matched { get { lock (_lock) return _matched; } set { lock (_lock) _matched = value; } }
        public bool? MatchedSubscriptions => Matched;

        public void Publish(byte[] data, ulong timestamp, long sequenceNumber) { }
        public Task WaitForServiceAsync(TimeSpan timeout, CancellationToken cancellationToken = default) => Task.CompletedTask;
        public Task<byte[]> CallAsync(byte[] requestCDR, TimeSpan timeout, CancellationToken cancellationToken = default) =>
            throw TransportException.NotConnected();
        public void PublishFeedback(byte[] goalId, byte[] feedbackCDR) { }
        public void PublishStatus(IReadOnlyList<ActionStatusEntry> entries) { }
        public Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default) => Task.CompletedTask;
        public Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default) => throw TransportException.NotConnected();
        public Task<GetResultAck> GetResultAsync(byte[] goalId, TimeSpan timeout, CancellationToken cancellationToken = default) =>
            throw TransportException.NotConnected();
        public Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default) => throw TransportException.NotConnected();

        public void Close()
        {
            _session.Teardown(Step, $"{GatedTeardownSession.Raw(Step)}.close {Topic}");
            lock (_lock) _closed = true;
        }
    }
}
