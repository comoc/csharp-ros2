// Port of swift-ros2 Sources/SwiftROS2/ZeroValuedResult.swift
// Builds a zero-valued message by decoding it from an all-zero CDR body.

using System;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;

namespace CSharpROS2.Internal
{
    /// <summary>
    /// Builds the zero value of a CDR type without knowing its fields: decoding it from an all-zero
    /// CDR body reads every primitive as 0, every sequence and string as empty, every fixed-size array
    /// as zeros, recursively. That is the rosidl default for every field without an IDL default value.
    /// </summary>
    internal static class ZeroValuedResult
    {
        /// <summary>The largest all-zero body tried before giving up.</summary>
        public const int MaxBodySize = 64 * 1024 * 1024;

        public static T Make<T>(Ros2Distro distro = Ros2Distro.Jazzy) where T : ICdrSerializable, new()
        {
            int size = 256;
            while (true)
            {
                var zeros = new byte[4 + size];
                zeros[1] = 0x01; // CDR_LE encapsulation header: 00 01 00 00
                try
                {
                    var value = new T();
                    value.Decode(new CdrDecoder(zeros, distro));
                    return value;
                }
                catch (CdrDecodingException e) when (size < MaxBodySize
                    && e.Message.StartsWith("Unexpected end of CDR data", StringComparison.Ordinal))
                {
                    size *= 2;
                }
            }
        }
    }
}
