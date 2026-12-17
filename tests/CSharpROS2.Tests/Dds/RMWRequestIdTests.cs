// Port of swift-ros2 Tests/SwiftROS2DDSTests/RMWRequestIdTests.swift
// Round-trip + golden-byte tests for the DDS service request header
// (rmw_cyclonedds_cpp `cdds_request_header_t`).

using System.Linq;
using CSharpROS2.Cdr;
using CSharpROS2.Transport;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    public class RMWRequestIdTests
    {
        private static byte[] Encode(RMWRequestId id)
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            id.Encode(encoder);
            return encoder.ToArray();
        }

        [Fact]
        public void RoundTrip()
        {
            var original = new RMWRequestId(new byte[] { 1, 2, 3, 4, 5, 6, 7, 8 }, 0x1122_3344_5566_7788);
            Assert.Equal(original, RMWRequestId.Decode(new CdrDecoder(Encode(original))));
        }

        [Fact]
        public void GoldenBytesMatchCycloneDDSRequestHeader()
        {
            // rmw_cyclonedds_cpp: cdds_request_header_t { uint64_t guid; int64_t seq; }
            var id = new RMWRequestId(new byte[] { 1, 2, 3, 4, 5, 6, 7, 8 }, 0x0A);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00 }
                    .Concat(new byte[] { 1, 2, 3, 4, 5, 6, 7, 8, 0x0A, 0, 0, 0, 0, 0, 0, 0 }).ToArray(),
                Encode(id));
        }

        [Fact]
        public void WireWidthIs16Bytes() => Assert.Equal(16, RMWRequestId.CdrByteCount);

        [Fact]
        public void ZeroValuedRoundTrip()
        {
            var zero = new RMWRequestId(new byte[8], 0);
            Assert.Equal(zero, RMWRequestId.Decode(new CdrDecoder(Encode(zero))));
        }
    }
}
