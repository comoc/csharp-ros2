// Port of swift-ros2 Tests/SwiftROS2ZenohTests/FakeZenohRouter.swift
// A TCP listener that answers one zenoh-pico client's handshake like a router and then sends the
// batches a test hands it, byte for byte. Only what zenoh-pico's client handshake checks is
// implemented: InitAck echoes the sequence-number resolution and batch size of the InitSyn and
// announces no QoS, and OpenAck gives a 10 s lease and an initial sequence number of 0. Everything
// the client sends after the handshake is read and discarded.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;

namespace CSharpROS2.Tests.Zenoh
{
    internal sealed class FakeZenohRouter : IDisposable
    {
        public int Port { get; }
        public string Locator => $"tcp/127.0.0.1:{Port}";

        private readonly TcpListener _listener;
        private readonly object _lock = new object();
        private readonly SemaphoreSlim _opened = new SemaphoreSlim(0);
        private Socket? _connection;
        private bool _closed;
        private string? _failure;

        public FakeZenohRouter()
        {
            _listener = new TcpListener(IPAddress.Loopback, 0);
            _listener.Start(1);
            Port = ((IPEndPoint)_listener.LocalEndpoint).Port;
            new Thread(Serve) { IsBackground = true, Name = "FakeZenohRouter" }.Start();
        }

        /// <summary>Waits until a client has completed the handshake; throws with what went wrong if not.</summary>
        public void WaitForSession(double timeoutSeconds = 10)
        {
            if (!_opened.Wait(TimeSpan.FromSeconds(timeoutSeconds)))
                throw new InvalidOperationException("no client completed the handshake");
            lock (_lock)
            {
                if (_failure != null) throw new InvalidOperationException(_failure);
            }
        }

        /// <summary>Sends <paramref name="batch"/> as one TCP batch: its 16-bit little-endian length, then its bytes.</summary>
        public void Send(byte[] batch)
        {
            if (batch.Length > ushort.MaxValue) throw new ArgumentException("batch too large");
            Socket? socket;
            lock (_lock) socket = _connection;
            if (socket == null) throw new InvalidOperationException("no session");
            WriteAll(socket, LengthPrefixed(batch));
        }

        /// <summary>Stops listening and cuts the session.</summary>
        public void Dispose()
        {
            Socket? socket;
            lock (_lock)
            {
                _closed = true;
                socket = _connection;
            }
            try
            {
                _listener.Stop();
            }
            catch
            {
            }
            try
            {
                socket?.Shutdown(SocketShutdown.Both);
            }
            catch
            {
            }
        }

        private void Serve()
        {
            Socket socket;
            try
            {
                socket = _listener.AcceptSocket();
            }
            catch (Exception e)
            {
                Fail($"accept failed: {e.Message}");
                return;
            }
            lock (_lock)
            {
                if (_closed)
                {
                    socket.Dispose();
                    return;
                }
                _connection = socket;
            }
            try
            {
                Handshake(socket);
            }
            catch (Exception e)
            {
                Fail(e.Message);
                return;
            }
            _opened.Release();
            // Drain the client's declarations and keep-alives. Hang up on its CLOSE, as a router does.
            try
            {
                while (true)
                {
                    var batch = ReadBatch(socket);
                    if (batch.Length > 0 && (batch[0] & 0x1f) == MidClose) break;
                }
            }
            catch
            {
            }
            try
            {
                socket.Shutdown(SocketShutdown.Both);
            }
            catch
            {
            }
            socket.Dispose();
        }

        private static void Handshake(Socket socket)
        {
            // InitSyn: header, version, whatami and zid length, zid, then (S flag) resolution and batch size.
            var initSyn = ReadBatch(socket);
            if (initSyn.Length < 3 || (initSyn[0] & 0x1f) != MidInit || (initSyn[0] & FlagA) != 0)
                throw new InvalidOperationException($"expected InitSyn, got {BitConverter.ToString(initSyn.Take(4).ToArray())}");
            byte resolution = 0x0a;
            var batchSize = new byte[] { 0x00, 0x08 }; // 2048
            if ((initSyn[0] & FlagS) != 0)
            {
                int offset = 3 + (initSyn[2] >> 4) + 1;
                if (initSyn.Length < offset + 3) throw new InvalidOperationException("short InitSyn");
                resolution = initSyn[offset];
                batchSize = new[] { initSyn[offset + 1], initSyn[offset + 2] };
            }
            var initAck = new List<byte> { (byte)(MidInit | FlagA | FlagS), ProtocolVersion };
            initAck.Add(0xf0); // a 16-byte zid, whatami router
            initAck.AddRange(Enumerable.Range(1, 16).Select(i => (byte)i));
            initAck.Add(resolution);
            initAck.AddRange(batchSize);
            initAck.AddRange(new byte[] { 0x01, 0x2a }); // a one-byte cookie
            WriteAll(socket, LengthPrefixed(initAck.ToArray()));

            var openSyn = ReadBatch(socket);
            if (openSyn.Length == 0 || (openSyn[0] & 0x1f) != MidOpen || (openSyn[0] & FlagA) != 0)
                throw new InvalidOperationException($"expected OpenSyn, got {BitConverter.ToString(openSyn.Take(4).ToArray())}");
            // OpenAck: lease in seconds (T flag), initial sequence number.
            WriteAll(socket, LengthPrefixed(new byte[] { (byte)(MidOpen | FlagA | 0x40), 10, 0 }));
        }

        private void Fail(string message)
        {
            lock (_lock) _failure = message;
            _opened.Release();
        }

        // MARK: - Messages

        /// <summary>A FRAME header. The network messages of the frame follow it in the batch.</summary>
        public static byte[] Frame(bool reliable, ulong sn) =>
            new[] { (byte)(MidFrame | (reliable ? 0x20 : 0)) }.Concat(Zint(sn)).ToArray();

        /// <summary>A PUSH of a PUT with <paramref name="payload"/> to <paramref name="key"/> (key as suffix).</summary>
        public static byte[] Push(string key, byte[] payload)
        {
            var keyBytes = System.Text.Encoding.UTF8.GetBytes(key);
            var message = new List<byte> { (byte)(MidPush | 0x20), 0x00 };
            message.AddRange(Zint((ulong)keyBytes.Length));
            message.AddRange(keyBytes);
            message.Add(MidPut);
            message.AddRange(Zint((ulong)payload.Length));
            message.AddRange(payload);
            return message.ToArray();
        }

        public static byte[] Zint(ulong value)
        {
            var bytes = new List<byte>();
            do
            {
                var b = (byte)(value & 0x7f);
                value >>= 7;
                if (value != 0) b |= 0x80;
                bytes.Add(b);
            } while (value != 0);
            return bytes.ToArray();
        }

        private const byte ProtocolVersion = 0x09;
        private const byte MidInit = 0x01;
        private const byte MidOpen = 0x02;
        private const byte MidClose = 0x03;
        private const byte MidFrame = 0x05;
        private const byte MidPush = 0x1d;
        private const byte MidPut = 0x01;
        private const byte FlagA = 0x20;
        private const byte FlagS = 0x40;

        // MARK: - Socket I/O

        private static byte[] LengthPrefixed(byte[] batch) =>
            new[] { (byte)(batch.Length & 0xff), (byte)(batch.Length >> 8) }.Concat(batch).ToArray();

        private static byte[] ReadBatch(Socket socket)
        {
            var header = ReadExactly(socket, 2);
            return ReadExactly(socket, header[0] | header[1] << 8);
        }

        private static byte[] ReadExactly(Socket socket, int count)
        {
            var buffer = new byte[count];
            int offset = 0;
            while (offset < count)
            {
                int got = socket.Receive(buffer, offset, count - offset, SocketFlags.None);
                if (got <= 0) throw new InvalidOperationException("read: connection closed");
                offset += got;
            }
            return buffer;
        }

        private static void WriteAll(Socket socket, byte[] bytes)
        {
            int offset = 0;
            while (offset < bytes.Length)
            {
                int written = socket.Send(bytes, offset, bytes.Length - offset, SocketFlags.None);
                if (written <= 0) throw new InvalidOperationException("send failed");
                offset += written;
            }
        }
    }
}
