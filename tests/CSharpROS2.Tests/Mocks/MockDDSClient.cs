// Port of swift-ros2 Tests/SwiftROS2TransportTests/Mocks/MockDDSClient.swift
// In-memory IDDSClient used by the DDSTransportSession unit tests. Lock-protected.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Transport;

namespace CSharpROS2.Tests.Mocks
{
    internal sealed class MockDDSClient : IDDSClient
    {
        private readonly object _lock = new object();

        // MARK: Configurable behavior

        public bool IsAvailable { get; set; } = true;
        private bool _sessionConnected;
        public string? SessionIdValue { get; set; } = "mock-dds-session";

        private byte[]? _participantGuidValue;

        /// <summary>Reported by ParticipantGUID(). Null (the default) leaves the session without a ros_discovery_info writer.</summary>
        public byte[]? ParticipantGuidValue
        {
            get { lock (_lock) return _participantGuidValue; }
            set { lock (_lock) _participantGuidValue = value; }
        }

        /// <summary>Throws from CreateRawReader once this many more readers have been created.</summary>
        public int? FailReaderAfter { get; set; }

        // MARK: Recorded invocations

        internal sealed class WriterRecord
        {
            public string Topic = "";
            public string Type = "";
            public DDSBridgeQoSConfig Qos;
            public string? UserData;
        }

        internal sealed class ReaderRecord
        {
            public string Topic = "";
            public string Type = "";
            public DDSBridgeQoSConfig Qos;
            public string? UserData;
            public Action<byte[], ulong> Handler = (_, __) => { };
        }

        internal sealed class WriteRecord
        {
            public string Topic = "";
            public byte[] Data = Array.Empty<byte>();
            public ulong Timestamp;
        }

        private readonly List<(int DomainId, DDSBridgeDiscoveryConfig Config)> _sessionCreations =
            new List<(int, DDSBridgeDiscoveryConfig)>();
        private int _sessionDestructions;
        private readonly List<WriterRecord> _writers = new List<WriterRecord>();
        private readonly List<WriteRecord> _writes = new List<WriteRecord>();
        private int _destroyedWriters;
        private readonly List<ReaderRecord> _readers = new List<ReaderRecord>();
        private int _destroyedReaders;

        public List<(int DomainId, DDSBridgeDiscoveryConfig Config)> SessionCreations
        {
            get { lock (_lock) return _sessionCreations.ToList(); }
        }

        public int SessionDestructions
        {
            get { lock (_lock) return _sessionDestructions; }
        }

        public List<WriterRecord> Writers
        {
            get { lock (_lock) return _writers.ToList(); }
        }

        public List<WriteRecord> Writes
        {
            get { lock (_lock) return _writes.ToList(); }
        }

        public int DestroyedWriters
        {
            get { lock (_lock) return _destroyedWriters; }
        }

        public List<ReaderRecord> Readers
        {
            get { lock (_lock) return _readers.ToList(); }
        }

        public int DestroyedReaders
        {
            get { lock (_lock) return _destroyedReaders; }
        }

        private readonly HashSet<string> _matchedTopics = new HashSet<string>();
        private readonly HashSet<string> _matchedReaderTopics = new HashSet<string>();
        private readonly Dictionary<string, int?> _matchedCounts = new Dictionary<string, int?>();

        // Endpoint GUIDs: a fixed 12-byte prefix plus a big-endian counter.
        private uint _nextEntityId;

        /// <summary>The default 12-byte prefix of every endpoint GUID the mock hands out.</summary>
        public static readonly byte[] GuidPrefix = Enumerable.Repeat((byte)0xAB, 12).ToArray();

        /// <summary>
        /// The 12-byte prefix of the endpoint GUIDs this mock hands out. Topic graph tests give each mock its
        /// own, because the in-process node registry is shared by every session in the test process.
        /// </summary>
        public byte[] EntityGuidPrefix { get; set; } = GuidPrefix;

        private byte[] MakeGuidLocked()
        {
            _nextEntityId += 1;
            var id = _nextEntityId;
            return EntityGuidPrefix.Concat(new[] { (byte)(id >> 24), (byte)(id >> 16), (byte)(id >> 8), (byte)id }).ToArray();
        }

        // MARK: Discovery snapshot

        private DDSDiscoverySnapshot _discoverySnapshotValue = new DDSDiscoverySnapshot();
        private Exception? _discoverySnapshotError;
        private Action? _onDiscoverySnapshot;
        private int _discoverySnapshotCalls;

        public DDSDiscoverySnapshot DiscoverySnapshotValue
        {
            get { lock (_lock) return _discoverySnapshotValue; }
            set { lock (_lock) _discoverySnapshotValue = value; }
        }

        public Exception? DiscoverySnapshotError
        {
            get { lock (_lock) return _discoverySnapshotError; }
            set { lock (_lock) _discoverySnapshotError = value; }
        }

        /// <summary>Runs inside every DiscoverySnapshot() call, before it returns.</summary>
        public Action? OnDiscoverySnapshot
        {
            get { lock (_lock) return _onDiscoverySnapshot; }
            set { lock (_lock) _onDiscoverySnapshot = value; }
        }

        public int DiscoverySnapshotCalls
        {
            get { lock (_lock) return _discoverySnapshotCalls; }
        }

        public DDSDiscoverySnapshot DiscoverySnapshot()
        {
            DDSDiscoverySnapshot value;
            Exception? error;
            Action? hook;
            lock (_lock)
            {
                _discoverySnapshotCalls += 1;
                value = _discoverySnapshotValue;
                error = _discoverySnapshotError;
                hook = _onDiscoverySnapshot;
            }
            hook?.Invoke();
            if (error != null) throw error;
            return value;
        }

        /// <summary>
        /// Test hook invoked on every write. If it returns bytes, the mock synchronously delivers them to the
        /// readers of the paired reply topic (<c>rq/&lt;path&gt;Request</c> → <c>rr/&lt;path&gt;Reply</c>).
        /// </summary>
        public Func<string, byte[], byte[]?>? ServiceReplyHandler { get; set; }

        /// <summary>Per-topic capture of every write payload.</summary>
        public Dictionary<string, List<byte[]>> WritesByTopic
        {
            get
            {
                lock (_lock)
                {
                    var output = new Dictionary<string, List<byte[]>>();
                    foreach (var w in _writes)
                    {
                        if (!output.TryGetValue(w.Topic, out var list)) output[w.Topic] = list = new List<byte[]>();
                        list.Add(w.Data);
                    }
                    return output;
                }
            }
        }

        // MARK: IDDSClient

        public void CreateSession(int domainId, DDSBridgeDiscoveryConfig discoveryConfig)
        {
            lock (_lock)
            {
                _sessionCreations.Add((domainId, discoveryConfig));
                _sessionConnected = true;
            }
        }

        public void DestroySession()
        {
            lock (_lock)
            {
                _sessionDestructions += 1;
                _sessionConnected = false;
            }
        }

        public bool IsConnected()
        {
            lock (_lock) return _sessionConnected;
        }

        public string? GetSessionId()
        {
            lock (_lock) return SessionIdValue;
        }

        public IDDSWriterHandle CreateRawWriter(string topicName, string typeName, DDSBridgeQoSConfig qos, string? userData)
        {
            lock (_lock)
            {
                var handle = new MockDDSWriterHandle(topicName, MakeGuidLocked());
                _writers.Add(new WriterRecord { Topic = topicName, Type = typeName, Qos = qos, UserData = userData });
                _writerHandles.Add(handle);
                return handle;
            }
        }

        public void WriteRawCDR(IDDSWriterHandle writer, byte[] data, ulong timestamp)
        {
            string topic;
            Func<string, byte[], byte[]?>? replyHandler;
            lock (_lock)
            {
                topic = (writer as MockDDSWriterHandle)?.Topic ?? "<unknown>";
                _writes.Add(new WriteRecord { Topic = topic, Data = data, Timestamp = timestamp });
                replyHandler = ServiceReplyHandler;
                Monitor.PulseAll(_lock);
            }

            if (replyHandler != null)
            {
                var replyBytes = replyHandler(topic, data);
                var replyTopic = ReplyTopic(topic);
                if (replyBytes != null && replyTopic != null) Deliver(replyTopic, replyBytes, 0);
            }
        }

        /// <summary>Map a <c>rq/&lt;path&gt;Request</c> topic to its paired <c>rr/&lt;path&gt;Reply</c> topic.</summary>
        private static string? ReplyTopic(string topic)
        {
            if (!topic.StartsWith("rq/", StringComparison.Ordinal) || !topic.EndsWith("Request", StringComparison.Ordinal))
                return null;
            var body = topic.Substring(3, topic.Length - 3 - "Request".Length);
            return $"rr/{body}Reply";
        }

        public void DestroyWriter(IDDSWriterHandle writer)
        {
            lock (_lock)
            {
                _destroyedWriters += 1;
                (writer as MockDDSWriterHandle)?.MarkClosed();
            }
        }

        public IDDSReaderHandle CreateRawReader(string topicName, string typeName, DDSBridgeQoSConfig qos,
            string? userData, Action<byte[], ulong> handler)
        {
            lock (_lock)
            {
                if (FailReaderAfter is int remaining)
                {
                    if (remaining <= 0) throw new DDSException(DDSErrorKind.ReaderCreationFailed, "mock");
                    FailReaderAfter = remaining - 1;
                }
                _readers.Add(new ReaderRecord { Topic = topicName, Type = typeName, Qos = qos, UserData = userData, Handler = handler });
                var handle = new MockDDSReaderHandle(topicName, MakeGuidLocked());
                _readerHandles.Add(handle);
                return handle;
            }
        }

        public void DestroyReader(IDDSReaderHandle reader)
        {
            lock (_lock)
            {
                _destroyedReaders += 1;
                (reader as MockDDSReaderHandle)?.MarkClosed();
            }
        }

        /// <summary>Deliver a sample to the readers on <paramref name="topic"/>.</summary>
        public void Deliver(string topic, byte[] data, ulong timestamp)
        {
            List<Action<byte[], ulong>> handlers;
            lock (_lock) handlers = _readers.Where(r => r.Topic == topic).Select(r => r.Handler).ToList();
            foreach (var h in handlers) h(data, timestamp);
        }

        /// <summary>
        /// Wait up to <paramref name="timeout"/> for a write on <paramref name="topic"/>; returns the latest
        /// one, or null when none arrived in time.
        /// </summary>
        public Task<byte[]?> AwaitWriteAsync(string topic, TimeSpan timeout) => Task.Run(() =>
        {
            var sw = Stopwatch.StartNew();
            lock (_lock)
            {
                while (true)
                {
                    var last = _writes.LastOrDefault(w => w.Topic == topic);
                    if (last != null) return (byte[]?)last.Data;
                    var remaining = timeout - sw.Elapsed;
                    if (remaining <= TimeSpan.Zero) return null;
                    Monitor.Wait(_lock, remaining);
                }
            }
        });

        /// <summary>Last write recorded on <paramref name="topic"/>, or null.</summary>
        public byte[]? LastWritten(string topic)
        {
            lock (_lock) return _writes.LastOrDefault(w => w.Topic == topic)?.Data;
        }

        /// <summary>Marks writers on <paramref name="topic"/> as matched.</summary>
        public void MarkPublicationsMatched(string topic)
        {
            lock (_lock) _matchedTopics.Add(topic);
        }

        public bool IsPublicationMatched(IDDSWriterHandle writer)
        {
            lock (_lock) return writer is MockDDSWriterHandle m && _matchedTopics.Contains(m.Topic);
        }

        /// <summary>Marks readers on <paramref name="topic"/> as matched.</summary>
        public void MarkSubscriptionsMatched(string topic)
        {
            lock (_lock) _matchedReaderTopics.Add(topic);
        }

        public bool IsSubscriptionMatched(IDDSReaderHandle reader)
        {
            lock (_lock) return reader is MockDDSReaderHandle m && _matchedReaderTopics.Contains(m.Topic);
        }

        /// <summary>Sets what PublicationMatchedCount returns for writers on <paramref name="topic"/>; null means unknown.</summary>
        public void SetMatchedCount(string topic, int? count)
        {
            lock (_lock) _matchedCounts[topic] = count;
        }

        public int? PublicationMatchedCount(IDDSWriterHandle writer)
        {
            lock (_lock)
            {
                if (!(writer is MockDDSWriterHandle m)) return null;
                return _matchedCounts.TryGetValue(m.Topic, out var c) ? c : null;
            }
        }

        public byte[]? ParticipantGUID() => ParticipantGuidValue;

        public byte[]? WriterGUID(IDDSWriterHandle writer) => (writer as MockDDSWriterHandle)?.Guid;

        public byte[]? ReaderGUID(IDDSReaderHandle reader) => (reader as MockDDSReaderHandle)?.Guid;

        /// <summary>Every sample written to <paramref name="topic"/>, oldest first.</summary>
        public List<byte[]> AllWrites(string topic)
        {
            lock (_lock) return _writes.Where(w => w.Topic == topic).Select(w => w.Data).ToList();
        }

        /// <summary>The writers created on <paramref name="topic"/> that are not closed yet.</summary>
        public int OpenWriterCount(string topic) => CreatedWriterHandles.Count(h => h.Topic == topic && h.IsActive);

        private readonly List<MockDDSWriterHandle> _writerHandles = new List<MockDDSWriterHandle>();
        private readonly List<MockDDSReaderHandle> _readerHandles = new List<MockDDSReaderHandle>();

        public List<MockDDSWriterHandle> CreatedWriterHandles
        {
            get { lock (_lock) return _writerHandles.ToList(); }
        }

        public List<MockDDSReaderHandle> CreatedReaderHandles
        {
            get { lock (_lock) return _readerHandles.ToList(); }
        }
    }

    internal sealed class MockDDSWriterHandle : IDDSWriterHandle
    {
        public string Topic { get; }
        public byte[] Guid { get; }
        private volatile bool _closed;

        public MockDDSWriterHandle(string topic, byte[]? guid = null)
        {
            Topic = topic;
            Guid = guid ?? Array.Empty<byte>();
        }

        public bool IsActive => !_closed;

        public void MarkClosed() => _closed = true;
    }

    internal sealed class MockDDSReaderHandle : IDDSReaderHandle
    {
        public string Topic { get; }
        public byte[] Guid { get; }
        private volatile bool _closed;

        public MockDDSReaderHandle(string topic, byte[]? guid = null)
        {
            Topic = topic;
            Guid = guid ?? Array.Empty<byte>();
        }

        public bool IsActive => !_closed;

        public void MarkClosed() => _closed = true;
    }
}
