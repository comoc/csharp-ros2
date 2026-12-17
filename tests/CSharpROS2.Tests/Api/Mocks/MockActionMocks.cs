// Port of swift-ros2 Tests/SwiftROS2Tests/Mocks/MockActionClient.swift, MockActionServer.swift and
// MockTopicGraphSession.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Api.Mocks
{
    internal sealed class MockActionClient : ITransportActionClient
    {
        public enum Acceptance { Accept, Reject }

        public string Name { get; }
        private readonly object _lock = new object();
        private bool _closed;
        private readonly Acceptance _acceptance;
        private readonly byte[][] _feedbackCDRs;
        private readonly sbyte[] _statusUpdates;
        private readonly sbyte _getResultStatus;
        private readonly byte[] _getResultCDR;
        private readonly sbyte _cancelReturnCode;
        private readonly Exception? _getResultError;

        public MockActionClient(string name = "/mock_action", Acceptance acceptance = Acceptance.Accept,
            byte[][]? feedbackCDRs = null, sbyte[]? statusUpdates = null, sbyte getResultStatus = 4,
            byte[]? getResultCDR = null, sbyte cancelReturnCode = 0, Exception? getResultError = null)
        {
            Name = name;
            _acceptance = acceptance;
            _feedbackCDRs = feedbackCDRs ?? Array.Empty<byte[]>();
            _statusUpdates = statusUpdates ?? Array.Empty<sbyte>();
            _getResultStatus = getResultStatus;
            _getResultCDR = getResultCDR ?? Array.Empty<byte>();
            _cancelReturnCode = cancelReturnCode;
            _getResultError = getResultError;
        }

        public static MockActionClient MakeAccepting(byte[][]? feedbackCDRs = null, sbyte[]? statusUpdates = null,
            sbyte getResultStatus = 4, byte[]? getResultCDR = null, sbyte cancelReturnCode = 0,
            Exception? getResultError = null) =>
            new MockActionClient(acceptance: Acceptance.Accept, feedbackCDRs: feedbackCDRs, statusUpdates: statusUpdates,
                getResultStatus: getResultStatus, getResultCDR: getResultCDR, cancelReturnCode: cancelReturnCode,
                getResultError: getResultError);

        public static MockActionClient MakeRejecting() => new MockActionClient(acceptance: Acceptance.Reject);

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public Task WaitForActionServerAsync(TimeSpan timeout, CancellationToken cancellationToken = default) => Task.CompletedTask;

        public Task<SendGoalAck> SendGoalAsync(byte[] goalId, byte[] goalCDR, TimeSpan acceptanceTimeout,
            CancellationToken cancellationToken = default)
        {
            if (goalId.Length != 16) throw new InvalidOperationException("goal id must be 16 bytes");
            var feedback = new AsyncQueue<byte[]>();
            var status = new AsyncQueue<ActionStatusUpdate>();
            if (_acceptance == Acceptance.Accept)
            {
                var fbs = _feedbackCDRs;
                var sts = _statusUpdates;
                Task.Run(() =>
                {
                    foreach (var f in fbs) feedback.TryWrite(f);
                    feedback.Complete();
                });
                Task.Run(() =>
                {
                    foreach (var s in sts) status.TryWrite(new ActionStatusUpdate(s));
                    status.Complete();
                });
                return Task.FromResult(new SendGoalAck(true, 1, 2, feedback, status));
            }
            feedback.Complete();
            status.Complete();
            return Task.FromResult(new SendGoalAck(false, 0, 0, feedback, status));
        }

        public Task<GetResultAck> GetResultAsync(byte[] goalId, TimeSpan timeout, CancellationToken cancellationToken = default)
        {
            if (_getResultError != null) throw _getResultError;
            return Task.FromResult(new GetResultAck(_getResultStatus, _getResultCDR));
        }

        public Task<CancelGoalAck> CancelGoalAsync(byte[]? goalId, int? beforeStampSec, uint? beforeStampNanosec,
            TimeSpan timeout, CancellationToken cancellationToken = default) =>
            Task.FromResult(new CancelGoalAck(_cancelReturnCode, Array.Empty<CancelGoalAck.GoalEntry>()));

        public void Close()
        {
            lock (_lock) _closed = true;
        }
    }

    internal sealed class MockActionServer : ITransportActionServer
    {
        public string Name { get; }
        private readonly object _lock = new object();
        private bool _closed;
        private readonly List<List<ActionStatusEntry>> _publishedStatuses = new List<List<ActionStatusEntry>>();
        private Action<IReadOnlyList<ActionStatusEntry>>? _beforeRecordingStatus;

        public MockActionServer(string name = "/mock_action") => Name = name;

        public bool IsActive { get { lock (_lock) return !_closed; } }

        public void Close()
        {
            lock (_lock) _closed = true;
        }

        public void PublishFeedback(byte[] goalId, byte[] feedbackCDR) { }

        /// <summary>Called with each snapshot before it is recorded, outside the lock.</summary>
        public Action<IReadOnlyList<ActionStatusEntry>>? BeforeRecordingStatus
        {
            get { lock (_lock) return _beforeRecordingStatus; }
            set { lock (_lock) _beforeRecordingStatus = value; }
        }

        public void PublishStatus(IReadOnlyList<ActionStatusEntry> entries)
        {
            BeforeRecordingStatus?.Invoke(entries);
            lock (_lock) _publishedStatuses.Add(entries.ToList());
        }

        public List<List<ActionStatusEntry>> PublishedStatuses
        {
            get { lock (_lock) return _publishedStatuses.ToList(); }
        }
    }

    internal sealed class MockTopicGraphSession : MockTransportSession, ITopicGraphSession
    {
        private readonly object _graphLock = new object();
        private List<GraphPublisherEndpoint> _endpoints = new List<GraphPublisherEndpoint>();
        private TransportException? _graphError;
        private int _graphCalls;

        public List<GraphPublisherEndpoint> Endpoints
        {
            get { lock (_graphLock) return _endpoints.ToList(); }
            set { lock (_graphLock) _endpoints = value.ToList(); }
        }

        public TransportException? GraphError
        {
            get { lock (_graphLock) return _graphError; }
            set { lock (_graphLock) _graphError = value; }
        }

        public int GraphCalls { get { lock (_graphLock) return _graphCalls; } }

        public Task<IReadOnlyList<GraphPublisherEndpoint>> PublisherEndpointsAsync(CancellationToken cancellationToken = default)
        {
            List<GraphPublisherEndpoint> endpoints;
            TransportException? error;
            lock (_graphLock)
            {
                _graphCalls++;
                endpoints = _endpoints.ToList();
                error = _graphError;
            }
            if (error != null) throw error;
            return Task.FromResult<IReadOnlyList<GraphPublisherEndpoint>>(endpoints);
        }
    }
}
