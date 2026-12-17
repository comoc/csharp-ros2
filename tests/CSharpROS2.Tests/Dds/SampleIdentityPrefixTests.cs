// Port of swift-ros2 Tests/SwiftROS2DDSTests/SampleIdentityPrefixTests.swift
// Encode / decode of the 16-byte request-header prefix used by DDS services
// (rmw_cyclonedds_cpp `cdds_request_header_t`).

using System;
using System.Linq;
using CSharpROS2.Transport;
using CSharpROS2.Transport.Internal;
using Xunit;

namespace CSharpROS2.Tests.Dds
{
    public class SampleIdentityPrefixTests
    {
        private static readonly byte[] OneToEight = { 1, 2, 3, 4, 5, 6, 7, 8 };

        [Fact]
        public void EncodeProducesHeaderPlusPrefixPlusBody()
        {
            var id = new RMWRequestId(OneToEight, 7);
            var wire = SampleIdentityPrefix.Encode(id, new byte[] { 0x00, 0x01, 0x00, 0x00, 0xAA, 0xBB });
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00 }.Concat(OneToEight)
                .Concat(new byte[] { 7, 0, 0, 0, 0, 0, 0, 0, 0xAA, 0xBB }).ToArray(), wire);
            Assert.Equal(20, SampleIdentityPrefix.PrefixedHeaderCount);
        }

        [Fact]
        public void RoundTrip()
        {
            var id = new RMWRequestId(Enumerable.Range(0, 8).Select(i => (byte)i).ToArray(), 99);
            var userCDR = new byte[] { 0x00, 0x01, 0x00, 0x00, 0x01, 0x02, 0x03 };
            var (parsedId, parsedUserCDR) = SampleIdentityPrefix.Decode(SampleIdentityPrefix.Encode(id, userCDR));
            Assert.Equal(id, parsedId);
            Assert.Equal(userCDR, parsedUserCDR);
        }

        [Fact]
        public void DecodeRejectsTooShortPayload() =>
            Assert.ThrowsAny<Exception>(() => SampleIdentityPrefix.Decode(new byte[19]));

        [Fact]
        public void DecodeAcceptsMinimalRequestHeader()
        {
            // [header (4) | guid (8) | seq (8)] with an empty user body is the shortest accepted payload.
            var wire = new byte[] { 0x00, 0x01, 0x00, 0x00 }.Concat(OneToEight).Concat(new byte[] { 3, 0, 0, 0, 0, 0, 0, 0 }).ToArray();
            var (parsedId, parsedUserCDR) = SampleIdentityPrefix.Decode(wire);
            Assert.Equal(new RMWRequestId(OneToEight, 3), parsedId);
            Assert.Equal(new byte[] { 0x00, 0x01, 0x00, 0x00 }, parsedUserCDR);
        }

        [Fact]
        public void DecodeRejectsMissingHeader() =>
            Assert.ThrowsAny<Exception>(() => SampleIdentityPrefix.Decode(new byte[] { 0xFF, 0xFF, 0xFF, 0xFF }.Concat(new byte[16]).ToArray()));
    }
}
