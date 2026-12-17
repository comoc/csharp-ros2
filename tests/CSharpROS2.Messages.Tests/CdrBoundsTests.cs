// Port of swift-ros2-rosidl Tests/SwiftROS2CDRTests/CDRBoundsTests.swift and the codec part of
// SchemaDistroCDRTests.swift.

using System;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using Xunit;

namespace CSharpROS2.Messages.Tests
{
    public class CdrBoundsTests
    {
        private static byte[] Buffer(params byte[] body)
        {
            var bytes = new byte[4 + body.Length];
            bytes[1] = 0x01;
            body.CopyTo(bytes, 4);
            return bytes;
        }

        private static readonly byte[] Oversized = { 0xFF, 0xFF, 0xFF, 0xFF };

        [Fact]
        public void Float64SequenceRejectsOversizedLength()
        {
            var e = Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(Oversized)).ReadFloat64Sequence());
            Assert.Contains($"{uint.MaxValue} elements", e.Message);
            Assert.Contains($"maximum {CdrDecoder.MaxSequenceElements}", e.Message);
        }

        [Fact]
        public void Float32AndInt32SequencesRejectOversizedLength()
        {
            Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(Oversized)).ReadFloat32Sequence());
            Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(Oversized)).ReadInt32Sequence());
        }

        [Fact]
        public void SequenceAllowsValidSmallPayload()
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            encoder.WriteFloat64Sequence(new[] { 1.0, 2.0 });
            Assert.Equal(new[] { 1.0, 2.0 }, new CdrDecoder(encoder.ToArray()).ReadFloat64Sequence());
        }

        [Fact]
        public void SequenceAllowsEmpty() =>
            Assert.Empty(new CdrDecoder(Buffer(0, 0, 0, 0)).ReadFloat64Sequence());

        [Fact]
        public void ByteSequenceRejectsOversizedLength()
        {
            var e = Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(Oversized)).ReadUInt8Sequence());
            Assert.Contains($"{uint.MaxValue} bytes", e.Message);
            Assert.Contains($"maximum {CdrDecoder.MaxByteSequenceLength}", e.Message);
        }

        [Fact]
        public void ByteSequenceAllowsValidPayload() =>
            Assert.Equal(new byte[] { 0x41, 0x42, 0x43 }, new CdrDecoder(Buffer(3, 0, 0, 0, 0x41, 0x42, 0x43)).ReadUInt8Sequence());

        [Fact]
        public void StringRejectsOversizedLength()
        {
            var e = Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(Oversized)).ReadString());
            Assert.Contains($"length {uint.MaxValue}", e.Message);
            Assert.Contains($"maximum {CdrDecoder.MaxStringLength}", e.Message);
        }

        [Fact]
        public void StringAllowsSpecConformantEmpty() => Assert.Equal("", new CdrDecoder(Buffer(1, 0, 0, 0, 0)).ReadString());

        [Fact]
        public void StringTreatsZeroLengthAsEmpty() => Assert.Equal("", new CdrDecoder(Buffer(0, 0, 0, 0)).ReadString());

        [Fact]
        public void StringAllowsShort() => Assert.Equal("hi", new CdrDecoder(Buffer(3, 0, 0, 0, 0x68, 0x69, 0)).ReadString());

        [Fact]
        public void StringRejectsMissingNullTerminator()
        {
            var e = Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(3, 0, 0, 0, 0x41, 0x42, 0x43)).ReadString());
            Assert.Contains("null terminator", e.Message);
        }

        [Fact]
        public void Float64PreservesNaNAndInfinities()
        {
            Assert.True(double.IsNaN(new CdrDecoder(Buffer(0, 0, 0, 0, 0, 0, 0xF8, 0x7F)).ReadFloat64()));
            Assert.Equal(double.PositiveInfinity, new CdrDecoder(Buffer(0, 0, 0, 0, 0, 0, 0xF0, 0x7F)).ReadFloat64());
            Assert.Equal(double.NegativeInfinity, new CdrDecoder(Buffer(0, 0, 0, 0, 0, 0, 0xF0, 0xFF)).ReadFloat64());
        }

        [Fact]
        public void ReadStringWithBoundToleratesTheEmptyLengthPrefix() =>
            Assert.Equal("", new CdrDecoder(Buffer(0, 0, 0, 0)).ReadString(0));

        [Fact]
        public void ReadStringWithBoundChecksBeforeReadingThePayload()
        {
            // The prefix declares 1 GiB; the bound check fires, not the end-of-data check.
            var e = Assert.Throws<CdrDecodingException>(() => new CdrDecoder(Buffer(0, 0, 0, 0x40)).ReadString(8));
            Assert.Contains("exceeds its bound of 8", e.Message);
        }

        // MARK: - Schema distribution of the codec

        [Fact]
        public void LegacyCodecReportsHumbleAndDefaultJazzy()
        {
            byte[] empty = Buffer();
            Assert.Equal(Ros2Distro.Jazzy, new CdrEncoder().SchemaDistro);
            Assert.Equal(Ros2Distro.Humble, new CdrEncoder(isLegacySchema: true).SchemaDistro);
            Assert.Equal(Ros2Distro.Jazzy, new CdrDecoder(empty).SchemaDistro);
            Assert.Equal(Ros2Distro.Humble, new CdrDecoder(empty, isLegacySchema: true).SchemaDistro);
        }

        [Fact]
        public void CodecMadeForADistributionReportsItAndItsLegacyFlag()
        {
            foreach (var distro in Ros2DistroExtensions.All)
            {
                var encoder = new CdrEncoder(distro);
                Assert.Equal(distro, encoder.SchemaDistro);
                Assert.Equal(distro.IsLegacySchema(), encoder.IsLegacySchema);
                var decoder = new CdrDecoder(Buffer(), distro);
                Assert.Equal(distro, decoder.SchemaDistro);
                Assert.Equal(distro.IsLegacySchema(), decoder.IsLegacySchema);
            }
        }

        [Fact]
        public void DecoderMadeForADistributionStillValidatesTheHeader()
        {
            Assert.Throws<CdrDecodingException>(() => new CdrDecoder(new byte[] { 0, 0, 0, 0 }, Ros2Distro.Lyrical));
            Assert.Throws<CdrDecodingException>(() => new CdrDecoder(new byte[] { 0, 1 }, Ros2Distro.Jazzy));
        }
    }
}
