// Port of swift-ros2-rosidl SwiftROS2CDR/CDREncoder.swift (Apache-2.0).
// XCDR v1 little-endian encoder for ROS 2 messages.

using System;
using System.Buffers.Binary;
using System.Runtime.InteropServices;
using System.Text;
using CSharpROS2.Messages;

namespace CSharpROS2.Cdr
{
    /// <summary>
    /// XCDR v1 little-endian encoder. Alignment is relative to the end of the 4-byte
    /// encapsulation header, as rmw writes it.
    /// </summary>
    public sealed class CdrEncoder
    {
        private const int EncapsulationHeaderSize = 4;
        private static readonly UTF8Encoding Utf8 = new UTF8Encoding(false);

        private byte[] _buffer;
        private int _count;

        /// <summary>Whether the encoder writes Humble's (pre-type-hash) message schemas.</summary>
        public bool IsLegacySchema { get; }

        /// <summary>The distribution whose message schemas the encoder writes.</summary>
        public Ros2Distro SchemaDistro { get; }

        public CdrEncoder(int estimatedSize = 256, bool isLegacySchema = false)
            : this(isLegacySchema ? Ros2Distro.Humble : Ros2Distro.Jazzy, estimatedSize)
        {
        }

        public CdrEncoder(Ros2Distro distro, int estimatedSize = 256)
        {
            _buffer = new byte[Math.Max(estimatedSize, 16)];
            SchemaDistro = distro;
            IsLegacySchema = distro.IsLegacySchema();
        }

        public void Reset() => _count = 0;

        public int Count => _count;

        // MARK: - Encapsulation header

        public void WriteEncapsulationHeader()
        {
            Ensure(4);
            _buffer[_count++] = 0x00;
            _buffer[_count++] = 0x01;
            _buffer[_count++] = 0x00;
            _buffer[_count++] = 0x00;
        }

        // MARK: - Primitives

        public void WriteUInt8(byte value)
        {
            Ensure(1);
            _buffer[_count++] = value;
        }

        public void WriteInt8(sbyte value) => WriteUInt8(unchecked((byte)value));

        public void WriteBool(bool value) => WriteUInt8(value ? (byte)1 : (byte)0);

        /// <summary>A ROS <c>char</c> or <c>byte</c>, one octet.</summary>
        public void WriteByte(byte value) => WriteUInt8(value);

        public void WriteUInt16(ushort value)
        {
            AlignTo(2);
            Ensure(2);
            BinaryPrimitives.WriteUInt16LittleEndian(_buffer.AsSpan(_count), value);
            _count += 2;
        }

        public void WriteInt16(short value) => WriteUInt16(unchecked((ushort)value));

        public void WriteUInt32(uint value)
        {
            AlignTo(4);
            Ensure(4);
            BinaryPrimitives.WriteUInt32LittleEndian(_buffer.AsSpan(_count), value);
            _count += 4;
        }

        public void WriteInt32(int value) => WriteUInt32(unchecked((uint)value));

        public void WriteUInt64(ulong value)
        {
            AlignTo(8);
            Ensure(8);
            BinaryPrimitives.WriteUInt64LittleEndian(_buffer.AsSpan(_count), value);
            _count += 8;
        }

        public void WriteInt64(long value) => WriteUInt64(unchecked((ulong)value));

        public void WriteFloat32(float value) => WriteUInt32(unchecked((uint)BitConverter.SingleToInt32Bits(value)));

        public void WriteFloat64(double value) => WriteUInt64(unchecked((ulong)BitConverter.DoubleToInt64Bits(value)));

        // MARK: - Strings

        /// <summary>A <c>string</c>: uint32 length including the trailing null, UTF-8 bytes, null.</summary>
        public void WriteString(string value)
        {
            value ??= string.Empty;
            int byteCount = Utf8.GetByteCount(value);
            WriteUInt32((uint)(byteCount + 1));
            Ensure(byteCount + 1);
            Utf8.GetBytes(value, 0, value.Length, _buffer, _count);
            _count += byteCount;
            _buffer[_count++] = 0;
        }

        // MARK: - Arrays (fixed size, no length prefix). Aligned once; empty writes nothing.

        public void WriteBoolArray(ReadOnlySpan<bool> array)
        {
            Ensure(array.Length);
            foreach (var b in array) _buffer[_count++] = b ? (byte)1 : (byte)0;
        }

        public void WriteInt8Array(ReadOnlySpan<sbyte> array) => WriteScalars(array, 1);
        public void WriteUInt8Array(ReadOnlySpan<byte> array) => WriteScalars(array, 1);
        public void WriteInt16Array(ReadOnlySpan<short> array) => WriteScalars(array, 2);
        public void WriteUInt16Array(ReadOnlySpan<ushort> array) => WriteScalars(array, 2);
        public void WriteInt32Array(ReadOnlySpan<int> array) => WriteScalars(array, 4);
        public void WriteUInt32Array(ReadOnlySpan<uint> array) => WriteScalars(array, 4);
        public void WriteInt64Array(ReadOnlySpan<long> array) => WriteScalars(array, 8);
        public void WriteUInt64Array(ReadOnlySpan<ulong> array) => WriteScalars(array, 8);
        public void WriteFloat32Array(ReadOnlySpan<float> array) => WriteScalars(array, 4);
        public void WriteFloat64Array(ReadOnlySpan<double> array) => WriteScalars(array, 8);

        private void WriteScalars<T>(ReadOnlySpan<T> array, int size) where T : unmanaged
        {
            if (array.IsEmpty) return;
            if (size > 1) AlignTo(size);
            var bytes = MemoryMarshal.AsBytes(array);
            Ensure(bytes.Length);
            if (BitConverter.IsLittleEndian)
            {
                bytes.CopyTo(_buffer.AsSpan(_count));
                _count += bytes.Length;
            }
            else
            {
                // Big-endian host: byte-swap each element.
                for (int i = 0; i < bytes.Length; i += size)
                    for (int j = 0; j < size; j++)
                        _buffer[_count++] = bytes[i + size - 1 - j];
            }
        }

        // MARK: - Sequences (uint32 length prefix)

        public void WriteSequenceCount(int count) => WriteUInt32((uint)count);

        public void WriteFloat64Sequence(ReadOnlySpan<double> sequence)
        {
            WriteUInt32((uint)sequence.Length);
            WriteFloat64Array(sequence);
        }

        public void WriteFloat32Sequence(ReadOnlySpan<float> sequence)
        {
            WriteUInt32((uint)sequence.Length);
            WriteFloat32Array(sequence);
        }

        public void WriteInt32Sequence(ReadOnlySpan<int> sequence)
        {
            WriteUInt32((uint)sequence.Length);
            WriteInt32Array(sequence);
        }

        public void WriteUInt8Sequence(ReadOnlySpan<byte> sequence)
        {
            WriteUInt32((uint)sequence.Length);
            WriteRawBytes(sequence);
        }

        // MARK: - Raw bytes

        public void WriteRawBytes(ReadOnlySpan<byte> bytes)
        {
            Ensure(bytes.Length);
            bytes.CopyTo(_buffer.AsSpan(_count));
            _count += bytes.Length;
        }

        public void WritePadding(int count)
        {
            Ensure(count);
            _buffer.AsSpan(_count, count).Clear();
            _count += count;
        }

        // MARK: - Alignment

        private void AlignTo(int alignment)
        {
            int offset = (_count - EncapsulationHeaderSize) % alignment;
            if (offset < 0) offset += alignment;
            if (offset != 0) WritePadding(alignment - offset);
        }

        private void Ensure(int extra)
        {
            int needed = _count + extra;
            if (needed <= _buffer.Length) return;
            int size = _buffer.Length * 2;
            while (size < needed) size *= 2;
            Array.Resize(ref _buffer, size);
        }

        // MARK: - Output

        /// <summary>A copy of the bytes written so far.</summary>
        public byte[] ToArray() => _buffer.AsSpan(0, _count).ToArray();

        /// <summary>The bytes written so far, without copying. Valid until the next write or reset.</summary>
        public ReadOnlySpan<byte> AsSpan() => _buffer.AsSpan(0, _count);

        public ReadOnlyMemory<byte> AsMemory() => _buffer.AsMemory(0, _count);
    }
}
