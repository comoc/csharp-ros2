// Port of swift-ros2-rosidl SwiftROS2CDR/CDRDecoder.swift (Apache-2.0).
// XCDR v1 little-endian decoder for ROS 2 messages.

using System;
using System.Buffers.Binary;
using System.Runtime.InteropServices;
using System.Text;
using CSharpROS2.Messages;

namespace CSharpROS2.Cdr
{
    /// <summary>Thrown when CDR data cannot be decoded.</summary>
    public sealed class CdrDecodingException : Exception
    {
        public CdrDecodingException(string message) : base(message) { }

        internal static CdrDecodingException InvalidEncapsulationHeader() =>
            new CdrDecodingException("Invalid XCDR v1 encapsulation header (expected [0x00, 0x01, 0x00, 0x00])");

        /// <summary>A sequence declares more elements than its bound (or the decoder's maximum) allows.</summary>
        public static CdrDecodingException SequenceTooLarge(long elements, int max) =>
            new CdrDecodingException($"CDR sequence declares {elements} elements which exceeds maximum {max}");

        internal static CdrDecodingException UnexpectedEndOfData(long expected, int remaining) =>
            new CdrDecodingException(
                $"Unexpected end of CDR data: need {expected} bytes but only {remaining} remain");
    }

    /// <summary>
    /// XCDR v1 little-endian decoder over a byte buffer that starts with the encapsulation header.
    /// </summary>
    public sealed class CdrDecoder
    {
        private const int EncapsulationHeaderSize = 4;

        /// <summary>Most elements a sequence length may declare.</summary>
        public const int MaxSequenceElements = 64 * 1024 * 1024;

        /// <summary>Most bytes a <c>uint8[]</c> / <c>byte[]</c> sequence may declare.</summary>
        public const int MaxByteSequenceLength = 256 * 1024 * 1024;

        /// <summary>Longest string, in bytes with the terminator, a string may declare.</summary>
        public const int MaxStringLength = 64 * 1024;

        private static readonly UTF8Encoding Utf8Strict = new UTF8Encoding(false, true);

        private readonly ReadOnlyMemory<byte> _data;
        private int _offset;

        public bool IsLegacySchema { get; }

        public Ros2Distro SchemaDistro { get; }

        public CdrDecoder(ReadOnlyMemory<byte> data, bool isLegacySchema = false)
            : this(data, isLegacySchema ? Ros2Distro.Humble : Ros2Distro.Jazzy)
        {
        }

        public CdrDecoder(ReadOnlyMemory<byte> data, Ros2Distro distro)
        {
            var span = data.Span;
            if (span.Length < 4 || span[0] != 0x00 || span[1] != 0x01 || span[2] != 0x00 || span[3] != 0x00)
                throw CdrDecodingException.InvalidEncapsulationHeader();
            _data = data;
            _offset = EncapsulationHeaderSize;
            SchemaDistro = distro;
            IsLegacySchema = distro.IsLegacySchema();
        }

        public int RemainingBytes => _data.Length - _offset;

        private ReadOnlySpan<byte> Span => _data.Span;

        // MARK: - Primitives

        public byte ReadUInt8()
        {
            EnsureAvailable(1);
            return Span[_offset++];
        }

        public sbyte ReadInt8() => unchecked((sbyte)ReadUInt8());

        public bool ReadBool() => ReadUInt8() != 0;

        public byte ReadByte() => ReadUInt8();

        public ushort ReadUInt16()
        {
            AlignTo(2);
            EnsureAvailable(2);
            var v = BinaryPrimitives.ReadUInt16LittleEndian(Span.Slice(_offset));
            _offset += 2;
            return v;
        }

        public short ReadInt16() => unchecked((short)ReadUInt16());

        public uint ReadUInt32()
        {
            AlignTo(4);
            EnsureAvailable(4);
            var v = BinaryPrimitives.ReadUInt32LittleEndian(Span.Slice(_offset));
            _offset += 4;
            return v;
        }

        public int ReadInt32() => unchecked((int)ReadUInt32());

        public ulong ReadUInt64()
        {
            AlignTo(8);
            EnsureAvailable(8);
            var v = BinaryPrimitives.ReadUInt64LittleEndian(Span.Slice(_offset));
            _offset += 8;
            return v;
        }

        public long ReadInt64() => unchecked((long)ReadUInt64());

        public float ReadFloat32() => BitConverter.Int32BitsToSingle(unchecked((int)ReadUInt32()));

        public double ReadFloat64() => BitConverter.Int64BitsToDouble(unchecked((long)ReadUInt64()));

        // MARK: - Strings

        public string ReadString() => ReadStringBody(ReadUInt32());

        /// <summary>A bounded string, <c>string&lt;=maxLength</c>.</summary>
        public string ReadString(int maxLength)
        {
            uint length = ReadUInt32();
            // `length` counts the trailing null, which the bound does not.
            if (length > 0 && (long)length - 1 > maxLength)
                throw new CdrDecodingException(
                    $"CDR string holds {length - 1} bytes which exceeds its bound of {maxLength}");
            return ReadStringBody(length);
        }

        private string ReadStringBody(uint length)
        {
            // length == 0 is non-standard but tolerated as an empty string.
            if (length == 0) return string.Empty;
            if (length > MaxStringLength)
                throw new CdrDecodingException(
                    $"CDR string declares length {length} which exceeds maximum {MaxStringLength}");
            int byteCount = (int)length;
            EnsureAvailable(byteCount);
            var span = Span;
            if (span[_offset + byteCount - 1] != 0)
                throw new CdrDecodingException("CDR string is missing its trailing null terminator");
            string s;
            try
            {
                s = Utf8Strict.GetString(span.Slice(_offset, byteCount - 1));
            }
            catch (DecoderFallbackException)
            {
                throw new CdrDecodingException("Invalid UTF-8 string encoding in CDR data");
            }
            _offset += byteCount;
            return s;
        }

        // MARK: - Arrays (no length prefix). Aligned once; count <= 0 reads nothing.

        public bool[] ReadBoolArray(int count)
        {
            var raw = ReadUInt8Array(count);
            var result = new bool[raw.Length];
            for (int i = 0; i < raw.Length; i++) result[i] = raw[i] != 0;
            return result;
        }

        public sbyte[] ReadInt8Array(int count) => ReadScalars<sbyte>(count, 1);
        public byte[] ReadUInt8Array(int count) => ReadScalars<byte>(count, 1);
        public short[] ReadInt16Array(int count) => ReadScalars<short>(count, 2);
        public ushort[] ReadUInt16Array(int count) => ReadScalars<ushort>(count, 2);
        public int[] ReadInt32Array(int count) => ReadScalars<int>(count, 4);
        public uint[] ReadUInt32Array(int count) => ReadScalars<uint>(count, 4);
        public long[] ReadInt64Array(int count) => ReadScalars<long>(count, 8);
        public ulong[] ReadUInt64Array(int count) => ReadScalars<ulong>(count, 8);
        public float[] ReadFloat32Array(int count) => ReadScalars<float>(count, 4);
        public double[] ReadFloat64Array(int count) => ReadScalars<double>(count, 8);

        private T[] ReadScalars<T>(int count, int size) where T : unmanaged
        {
            if (count <= 0) return Array.Empty<T>();
            if (size > 1) AlignTo(size);
            long byteCount = (long)count * size;
            if (byteCount > RemainingBytes)
                throw CdrDecodingException.UnexpectedEndOfData(byteCount, RemainingBytes);
            var result = new T[count];
            var dest = MemoryMarshal.AsBytes(result.AsSpan());
            var src = Span.Slice(_offset, (int)byteCount);
            if (BitConverter.IsLittleEndian)
            {
                src.CopyTo(dest);
            }
            else
            {
                for (int i = 0; i < src.Length; i += size)
                    for (int j = 0; j < size; j++)
                        dest[i + j] = src[i + size - 1 - j];
            }
            _offset += (int)byteCount;
            return result;
        }

        // MARK: - Sequences (uint32 length prefix)

        public double[] ReadFloat64Sequence() => ReadFloat64Array(ReadSequenceCount());
        public float[] ReadFloat32Sequence() => ReadFloat32Array(ReadSequenceCount());
        public int[] ReadInt32Sequence() => ReadInt32Array(ReadSequenceCount());

        public byte[] ReadUInt8Sequence()
        {
            int count = ReadByteSequenceCount();
            EnsureAvailable(count);
            var result = Span.Slice(_offset, count).ToArray();
            _offset += count;
            return result;
        }

        /// <summary>The length of a byte sequence, bounded by <see cref="MaxByteSequenceLength"/>.</summary>
        public int ReadByteSequenceCount()
        {
            uint raw = ReadUInt32();
            if (raw > MaxByteSequenceLength)
                throw new CdrDecodingException(
                    $"CDR byte sequence declares {raw} bytes which exceeds maximum {MaxByteSequenceLength}");
            return (int)raw;
        }

        /// <summary>The length of a sequence, bounded by <see cref="MaxSequenceElements"/>.</summary>
        public int ReadSequenceCount()
        {
            uint raw = ReadUInt32();
            if (raw > MaxSequenceElements)
                throw new CdrDecodingException(
                    $"CDR sequence declares {raw} elements which exceeds maximum {MaxSequenceElements}");
            return (int)raw;
        }

        // MARK: - Raw bytes

        public byte[] ReadRawBytes(int count)
        {
            EnsureAvailable(count);
            var result = Span.Slice(_offset, count).ToArray();
            _offset += count;
            return result;
        }

        public void SkipBytes(int count)
        {
            EnsureAvailable(count);
            _offset += count;
        }

        // MARK: - Alignment

        private void AlignTo(int alignment)
        {
            int remainder = (_offset - EncapsulationHeaderSize) % alignment;
            if (remainder != 0)
            {
                int padding = alignment - remainder;
                EnsureAvailable(padding);
                _offset += padding;
            }
        }

        private void EnsureAvailable(int count)
        {
            if (count < 0 || _offset + (long)count > _data.Length)
                throw CdrDecodingException.UnexpectedEndOfData(count, _data.Length - _offset);
        }
    }
}
