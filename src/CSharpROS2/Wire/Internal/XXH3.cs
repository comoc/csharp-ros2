// Port of swift-ros2 Sources/SwiftROS2Wire/Internal/XXH3.swift
// XXH3 128-bit hash (default secret, seed 0), the function rmw_zenoh_cpp derives
// entity GIDs with. A port of rmw_zenoh_cpp's `simplified_xxhash3.cpp`, itself the
// portable scalar path of xxHash (https://github.com/Cyan4973/xxHash, BSD 2-Clause
// License, Copyright (C) 2012-2023 Yann Collet).

namespace CSharpROS2.Wire
{
    internal static class XXH3
    {
        internal struct Hash128
        {
            public ulong Low64;
            public ulong High64;

            public Hash128(ulong low64, ulong high64)
            {
                Low64 = low64;
                High64 = high64;
            }
        }

        internal static Hash128 Hash128Of(byte[] input)
        {
            int len = input.Length;
            if (len <= 16) return Len0To16(input);
            if (len <= 128) return Len17To128(input);
            if (len <= MidsizeMax) return Len129To240(input);
            return HashLong(input);
        }

        private const ulong Prime32n1 = 0x9E3779B1UL;
        private const ulong Prime32n2 = 0x85EBCA77UL;
        private const ulong Prime32n3 = 0xC2B2AE3DUL;
        private const ulong Prime64n1 = 0x9E3779B185EBCA87UL;
        private const ulong Prime64n2 = 0xC2B2AE3D27D4EB4FUL;
        private const ulong Prime64n3 = 0x165667B19E3779F9UL;
        private const ulong Prime64n4 = 0x85EBCA77C2B2AE63UL;
        private const ulong Prime64n5 = 0x27D4EB2F165667C5UL;
        private const ulong PrimeMx1 = 0x165667919E3779F9UL;
        private const ulong PrimeMx2 = 0x9FB21C651E98DF25UL;

        private const int StripeLen = 64;
        private const int SecretConsumeRate = 8;
        private const int AccNb = 8;
        private const int SecretSizeMin = 136;
        private const int MidsizeMax = 240;
        private const int MidsizeStartOffset = 3;
        private const int MidsizeLastOffset = 17;
        private const int SecretLastAccStart = 7;
        private const int SecretMergeAccsStart = 11;

        private static readonly byte[] Secret =
        {
            0xb8, 0xfe, 0x6c, 0x39, 0x23, 0xa4, 0x4b, 0xbe, 0x7c, 0x01, 0x81, 0x2c, 0xf7, 0x21, 0xad, 0x1c,
            0xde, 0xd4, 0x6d, 0xe9, 0x83, 0x90, 0x97, 0xdb, 0x72, 0x40, 0xa4, 0xa4, 0xb7, 0xb3, 0x67, 0x1f,
            0xcb, 0x79, 0xe6, 0x4e, 0xcc, 0xc0, 0xe5, 0x78, 0x82, 0x5a, 0xd0, 0x7d, 0xcc, 0xff, 0x72, 0x21,
            0xb8, 0x08, 0x46, 0x74, 0xf7, 0x43, 0x24, 0x8e, 0xe0, 0x35, 0x90, 0xe6, 0x81, 0x3a, 0x26, 0x4c,
            0x3c, 0x28, 0x52, 0xbb, 0x91, 0xc3, 0x00, 0xcb, 0x88, 0xd0, 0x65, 0x8b, 0x1b, 0x53, 0x2e, 0xa3,
            0x71, 0x64, 0x48, 0x97, 0xa2, 0x0d, 0xf9, 0x4e, 0x38, 0x19, 0xef, 0x46, 0xa9, 0xde, 0xac, 0xd8,
            0xa8, 0xfa, 0x76, 0x3f, 0xe3, 0x9c, 0x34, 0x3f, 0xf9, 0xdc, 0xbb, 0xc7, 0xc7, 0x0b, 0x4f, 0x1d,
            0x8a, 0x51, 0xe0, 0x4b, 0xcd, 0xb4, 0x59, 0x31, 0xc8, 0x9f, 0x7e, 0xc9, 0xd9, 0x78, 0x73, 0x64,
            0xea, 0xc5, 0xac, 0x83, 0x34, 0xd3, 0xeb, 0xc3, 0xc5, 0x81, 0xa0, 0xff, 0xfa, 0x13, 0x63, 0xeb,
            0x17, 0x0d, 0xdd, 0x51, 0xb7, 0xf0, 0xda, 0x49, 0xd3, 0x16, 0x55, 0x26, 0x29, 0xd4, 0x68, 0x9e,
            0x2b, 0x16, 0xbe, 0x58, 0x7d, 0x47, 0xa1, 0xfc, 0x8f, 0xf8, 0xb8, 0xd1, 0x7a, 0xd0, 0x31, 0xce,
            0x45, 0xcb, 0x3a, 0x8f, 0x95, 0x16, 0x04, 0x28, 0xaf, 0xd7, 0xfb, 0xca, 0xbb, 0x4b, 0x40, 0x7e,
        };

        // MARK: - Primitives

        private static ulong ReadLE64(byte[] bytes, int offset)
        {
            ulong value = 0;
            for (int i = 0; i < 8; i++) value |= (ulong)bytes[offset + i] << (8 * i);
            return value;
        }

        private static uint ReadLE32(byte[] bytes, int offset)
        {
            uint value = 0;
            for (int i = 0; i < 4; i++) value |= (uint)bytes[offset + i] << (8 * i);
            return value;
        }

        private static ulong Mult32To64(ulong x, ulong y) => unchecked((x & 0xFFFFFFFF) * (y & 0xFFFFFFFF));

        private static Hash128 Mult64To128(ulong lhs, ulong rhs)
        {
            unchecked
            {
                ulong loLo = Mult32To64(lhs & 0xFFFFFFFF, rhs & 0xFFFFFFFF);
                ulong hiLo = Mult32To64(lhs >> 32, rhs & 0xFFFFFFFF);
                ulong loHi = Mult32To64(lhs & 0xFFFFFFFF, rhs >> 32);
                ulong hiHi = Mult32To64(lhs >> 32, rhs >> 32);
                ulong cross = (loLo >> 32) + (hiLo & 0xFFFFFFFF) + loHi;
                ulong upper = (hiLo >> 32) + (cross >> 32) + hiHi;
                ulong lower = (cross << 32) | (loLo & 0xFFFFFFFF);
                return new Hash128(lower, upper);
            }
        }

        private static ulong Mul128Fold64(ulong lhs, ulong rhs)
        {
            var product = Mult64To128(lhs, rhs);
            return product.Low64 ^ product.High64;
        }

        private static ulong Xorshift64(ulong v, int shift) => v ^ (v >> shift);

        private static ulong Avalanche(ulong h)
        {
            unchecked
            {
                var h64 = Xorshift64(h, 37);
                h64 *= PrimeMx1;
                return Xorshift64(h64, 32);
            }
        }

        private static ulong Xxh64Avalanche(ulong h)
        {
            unchecked
            {
                var hash = h;
                hash ^= hash >> 33;
                hash *= Prime64n2;
                hash ^= hash >> 29;
                hash *= Prime64n3;
                hash ^= hash >> 32;
                return hash;
            }
        }

        private static uint ByteSwap32(uint v) =>
            (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24);

        private static ulong ByteSwap64(ulong v) =>
            ((ulong)ByteSwap32((uint)v) << 32) | ByteSwap32((uint)(v >> 32));

        // MARK: - 0 to 16 bytes

        private static Hash128 Len0To16(byte[] input)
        {
            int len = input.Length;
            if (len > 8) return Len9To16(input);
            if (len >= 4) return Len4To8(input);
            if (len > 0) return Len1To3(input);
            ulong bitflipl = ReadLE64(Secret, 64) ^ ReadLE64(Secret, 72);
            ulong bitfliph = ReadLE64(Secret, 80) ^ ReadLE64(Secret, 88);
            return new Hash128(Xxh64Avalanche(bitflipl), Xxh64Avalanche(bitfliph));
        }

        private static Hash128 Len1To3(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                uint c1 = input[0];
                uint c2 = input[len >> 1];
                uint c3 = input[len - 1];
                uint combinedl = (c1 << 16) | (c2 << 24) | c3 | ((uint)len << 8);
                uint swapped = ByteSwap32(combinedl);
                uint combinedh = (swapped << 13) | (swapped >> 19);
                ulong bitflipl = ReadLE32(Secret, 0) ^ ReadLE32(Secret, 4);
                ulong bitfliph = ReadLE32(Secret, 8) ^ ReadLE32(Secret, 12);
                return new Hash128(
                    Xxh64Avalanche(combinedl ^ bitflipl),
                    Xxh64Avalanche(combinedh ^ bitfliph));
            }
        }

        private static Hash128 Len4To8(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                ulong inputLo = ReadLE32(input, 0);
                ulong inputHi = ReadLE32(input, len - 4);
                ulong input64 = inputLo + (inputHi << 32);
                ulong bitflip = ReadLE64(Secret, 16) ^ ReadLE64(Secret, 24);
                ulong keyed = input64 ^ bitflip;

                var m128 = Mult64To128(keyed, Prime64n1 + ((ulong)len << 2));
                m128.High64 += m128.Low64 << 1;
                m128.Low64 ^= m128.High64 >> 3;
                m128.Low64 = Xorshift64(m128.Low64, 35);
                m128.Low64 *= PrimeMx2;
                m128.Low64 = Xorshift64(m128.Low64, 28);
                m128.High64 = Avalanche(m128.High64);
                return m128;
            }
        }

        private static Hash128 Len9To16(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                ulong bitflipl = ReadLE64(Secret, 32) ^ ReadLE64(Secret, 40);
                ulong bitfliph = ReadLE64(Secret, 48) ^ ReadLE64(Secret, 56);
                ulong inputLo = ReadLE64(input, 0);
                ulong inputHi = ReadLE64(input, len - 8);
                var m128 = Mult64To128(inputLo ^ inputHi ^ bitflipl, Prime64n1);
                m128.Low64 += (ulong)(len - 1) << 54;
                inputHi ^= bitfliph;
                m128.High64 = m128.High64 + inputHi + Mult32To64((uint)inputHi, Prime32n2 - 1);
                m128.Low64 ^= ByteSwap64(m128.High64);

                var h128 = Mult64To128(m128.Low64, Prime64n2);
                h128.High64 += m128.High64 * Prime64n2;
                h128.Low64 = Avalanche(h128.Low64);
                h128.High64 = Avalanche(h128.High64);
                return h128;
            }
        }

        // MARK: - 17 to 240 bytes

        private static ulong Mix16B(byte[] input, int offset, int secretOffset) =>
            Mul128Fold64(
                ReadLE64(input, offset) ^ ReadLE64(Secret, secretOffset),
                ReadLE64(input, offset + 8) ^ ReadLE64(Secret, secretOffset + 8));

        private static Hash128 Mix32B(Hash128 acc, byte[] input, int offset1, int offset2, int secretOffset)
        {
            unchecked
            {
                acc.Low64 += Mix16B(input, offset1, secretOffset);
                acc.Low64 ^= ReadLE64(input, offset2) + ReadLE64(input, offset2 + 8);
                acc.High64 += Mix16B(input, offset2, secretOffset + 16);
                acc.High64 ^= ReadLE64(input, offset1) + ReadLE64(input, offset1 + 8);
                return acc;
            }
        }

        private static Hash128 Finish(Hash128 acc, int len)
        {
            unchecked
            {
                ulong low = acc.Low64 + acc.High64;
                ulong high = (acc.Low64 * Prime64n1) + (acc.High64 * Prime64n4) + ((ulong)len * Prime64n2);
                return new Hash128(Avalanche(low), 0UL - Avalanche(high));
            }
        }

        private static Hash128 Len17To128(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                var acc = new Hash128((ulong)len * Prime64n1, 0);
                if (len > 32)
                {
                    if (len > 64)
                    {
                        if (len > 96)
                            acc = Mix32B(acc, input, 48, len - 64, 96);
                        acc = Mix32B(acc, input, 32, len - 48, 64);
                    }
                    acc = Mix32B(acc, input, 16, len - 32, 32);
                }
                acc = Mix32B(acc, input, 0, len - 16, 0);
                return Finish(acc, len);
            }
        }

        private static Hash128 Len129To240(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                var acc = new Hash128((ulong)len * Prime64n1, 0);
                int i = 32;
                while (i < 160)
                {
                    acc = Mix32B(acc, input, i - 32, i - 16, i - 32);
                    i += 32;
                }
                acc.Low64 = Avalanche(acc.Low64);
                acc.High64 = Avalanche(acc.High64);
                i = 160;
                while (i <= len)
                {
                    acc = Mix32B(acc, input, i - 32, i - 16, MidsizeStartOffset + i - 160);
                    i += 32;
                }
                acc = Mix32B(acc, input, len - 16, len - 32, SecretSizeMin - MidsizeLastOffset - 16);
                return Finish(acc, len);
            }
        }

        // MARK: - More than 240 bytes

        private static void Accumulate512(ulong[] acc, byte[] input, int offset, int secretOffset)
        {
            unchecked
            {
                for (int lane = 0; lane < AccNb; lane++)
                {
                    ulong dataVal = ReadLE64(input, offset + lane * 8);
                    ulong dataKey = dataVal ^ ReadLE64(Secret, secretOffset + lane * 8);
                    acc[lane ^ 1] += dataVal;
                    acc[lane] = Mult32To64(dataKey, dataKey >> 32) + acc[lane];
                }
            }
        }

        private static void ScrambleAcc(ulong[] acc, int secretOffset)
        {
            unchecked
            {
                for (int lane = 0; lane < AccNb; lane++)
                {
                    ulong acc64 = Xorshift64(acc[lane], 47);
                    acc64 ^= ReadLE64(Secret, secretOffset + lane * 8);
                    acc[lane] = acc64 * Prime32n1;
                }
            }
        }

        private static ulong MergeAccs(ulong[] acc, int secretOffset, ulong start)
        {
            unchecked
            {
                ulong result = start;
                for (int i = 0; i < 4; i++)
                {
                    result += Mul128Fold64(
                        acc[2 * i] ^ ReadLE64(Secret, secretOffset + 16 * i),
                        acc[2 * i + 1] ^ ReadLE64(Secret, secretOffset + 16 * i + 8));
                }
                return Avalanche(result);
            }
        }

        private static Hash128 HashLong(byte[] input)
        {
            unchecked
            {
                int len = input.Length;
                var acc = new ulong[] { Prime32n3, Prime64n1, Prime64n2, Prime64n3, Prime64n4, Prime32n2, Prime64n5, Prime32n1 };
                int stripesPerBlock = (Secret.Length - StripeLen) / SecretConsumeRate;
                int blockLen = StripeLen * stripesPerBlock;
                int blocks = (len - 1) / blockLen;
                for (int n = 0; n < blocks; n++)
                {
                    for (int s = 0; s < stripesPerBlock; s++)
                        Accumulate512(acc, input, n * blockLen + s * StripeLen, s * SecretConsumeRate);
                    ScrambleAcc(acc, Secret.Length - StripeLen);
                }
                int stripes = ((len - 1) - blockLen * blocks) / StripeLen;
                for (int s = 0; s < stripes; s++)
                    Accumulate512(acc, input, blocks * blockLen + s * StripeLen, s * SecretConsumeRate);
                Accumulate512(acc, input, len - StripeLen, Secret.Length - StripeLen - SecretLastAccStart);

                return new Hash128(
                    MergeAccs(acc, SecretMergeAccsStart, (ulong)len * Prime64n1),
                    MergeAccs(acc, Secret.Length - AccNb * 8 - SecretMergeAccsStart, ~((ulong)len * Prime64n2)));
            }
        }
    }
}
