// Port of swift-ros2 Sources/SwiftROS2Transport/Internal/ActionFrameDecoder.swift
// Pure CDR helpers for action wrapper frames (send_goal / get_result / cancel_goal /
// feedback / status). See the Swift file for the alignment rationale: goal and feedback
// bodies start at body offset 16; the result crosses the boundary as the whole GetResult
// response `[header | status | result]`.

using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using CSharpROS2.Cdr;

namespace CSharpROS2.Transport.Internal
{
    internal enum ActionFrameDecoderErrorKind { PayloadTooShort, InvalidCount }

    internal sealed class ActionFrameDecoderException : Exception
    {
        public ActionFrameDecoderErrorKind Kind { get; }

        /// <summary>The rejected count of <c>InvalidCount</c>.</summary>
        public uint Count { get; }

        public ActionFrameDecoderException(ActionFrameDecoderErrorKind kind, uint count = 0)
            : base(kind == ActionFrameDecoderErrorKind.PayloadTooShort ? "payloadTooShort" : $"invalidCount({count})")
        {
            Kind = kind;
            Count = count;
        }

        internal static ActionFrameDecoderException PayloadTooShort() =>
            new ActionFrameDecoderException(ActionFrameDecoderErrorKind.PayloadTooShort);
    }

    /// <summary>CDR helpers for the synthesized action wrapper frames.</summary>
    internal static class ActionFrameDecoder
    {
        internal static readonly byte[] CdrHeader = { 0x00, 0x01, 0x00, 0x00 };

        private static bool HasHeader(byte[] payload) =>
            payload.Length >= 4 && payload[0] == 0 && payload[1] == 1 && payload[2] == 0 && payload[3] == 0;

        /// <summary>Strip a leading XCDR v1 encapsulation header, if any.</summary>
        internal static byte[] StripInnerEncapsulationHeader(byte[] payload) =>
            HasHeader(payload) ? payload.AsSpan(4).ToArray() : payload;

        private static byte[] WithHeader(ReadOnlySpan<byte> body)
        {
            var output = new byte[4 + body.Length];
            CdrHeader.CopyTo(output, 0);
            body.CopyTo(output.AsSpan(4));
            return output;
        }

        private static void RequireGoalId(byte[] goalId)
        {
            if (goalId.Length != 16) throw new ArgumentException("goalId must be 16 bytes", nameof(goalId));
        }

        // MARK: - SendGoal request

        /// <summary>Wire shape: <c>[header (4) | uuid[16] | bare user goal body]</c>.</summary>
        internal static byte[] EncodeSendGoalRequest(byte[] goalId, byte[] goalCDR)
        {
            RequireGoalId(goalId);
            var body = StripInnerEncapsulationHeader(goalCDR);
            var output = new byte[4 + 16 + body.Length];
            CdrHeader.CopyTo(output, 0);
            goalId.CopyTo(output, 4);
            body.CopyTo(output, 20);
            return output;
        }

        /// <summary>Returns the goal body with a leading encapsulation header.</summary>
        internal static (byte[] GoalId, byte[] GoalCDR) DecodeSendGoalRequest(byte[] data)
        {
            if (data.Length < 4 + 16) throw ActionFrameDecoderException.PayloadTooShort();
            return (data.AsSpan(4, 16).ToArray(), WithHeader(data.AsSpan(20)));
        }

        // MARK: - SendGoal response

        /// <summary>Wire shape: <c>[header | accepted (1) | pad (3) | sec (i32 LE) | nanosec (u32 LE)]</c>.</summary>
        internal static byte[] EncodeSendGoalResponse(bool accepted, int stampSec, uint stampNanosec)
        {
            var output = new byte[16];
            CdrHeader.CopyTo(output, 0);
            output[4] = accepted ? (byte)1 : (byte)0;
            BinaryPrimitives.WriteInt32LittleEndian(output.AsSpan(8), stampSec);
            BinaryPrimitives.WriteUInt32LittleEndian(output.AsSpan(12), stampNanosec);
            return output;
        }

        internal static (bool Accepted, int StampSec, uint StampNanosec) DecodeSendGoalResponse(byte[] data)
        {
            if (data.Length < 16) throw ActionFrameDecoderException.PayloadTooShort();
            return (data[4] != 0,
                BinaryPrimitives.ReadInt32LittleEndian(data.AsSpan(8)),
                BinaryPrimitives.ReadUInt32LittleEndian(data.AsSpan(12)));
        }

        // MARK: - GetResult request

        /// <summary>Wire shape: <c>[header (4) | uuid[16]]</c>.</summary>
        internal static byte[] EncodeGetResultRequest(byte[] goalId)
        {
            RequireGoalId(goalId);
            var output = new byte[20];
            CdrHeader.CopyTo(output, 0);
            goalId.CopyTo(output, 4);
            return output;
        }

        internal static byte[] DecodeGetResultRequest(byte[] data)
        {
            if (data.Length < 20) throw ActionFrameDecoderException.PayloadTooShort();
            return data.AsSpan(4, 16).ToArray();
        }

        // MARK: - GetResult response

        /// <summary>
        /// Wire shape: <c>[header (4) | status (i8) | result]</c>. <paramref name="resultCDR"/> is the complete
        /// response <c>[header | status | result]</c> (a missing header is tolerated); its status byte is
        /// replaced with <paramref name="status"/>. An empty <paramref name="resultCDR"/> yields
        /// <c>[header | status | pad (3)]</c>.
        /// </summary>
        internal static byte[] EncodeGetResultResponse(sbyte status, byte[] resultCDR)
        {
            var body = StripInnerEncapsulationHeader(resultCDR); // [status | result]
            if (body.Length == 0)
            {
                var minimal = new byte[8];
                CdrHeader.CopyTo(minimal, 0);
                minimal[4] = unchecked((byte)status);
                return minimal;
            }
            var output = new byte[4 + body.Length];
            CdrHeader.CopyTo(output, 0);
            output[4] = unchecked((byte)status);
            body.AsSpan(1).CopyTo(output.AsSpan(5));
            return output;
        }

        /// <summary>Returns the status and the whole response <c>[header | status | result]</c>.</summary>
        internal static (sbyte Status, byte[] ResultCDR) DecodeGetResultResponse(byte[] data)
        {
            if (data.Length < 5) throw ActionFrameDecoderException.PayloadTooShort();
            return (unchecked((sbyte)data[4]), (byte[])data.Clone());
        }

        // MARK: - FeedbackMessage

        /// <summary>Wire shape: <c>[header (4) | uuid[16] | bare user feedback body]</c>.</summary>
        internal static byte[] EncodeFeedbackMessage(byte[] goalId, byte[] feedbackCDR)
        {
            RequireGoalId(goalId);
            var body = StripInnerEncapsulationHeader(feedbackCDR);
            var output = new byte[20 + body.Length];
            CdrHeader.CopyTo(output, 0);
            goalId.CopyTo(output, 4);
            body.CopyTo(output, 20);
            return output;
        }

        /// <summary>Returns the feedback body with a leading encapsulation header.</summary>
        internal static (byte[] GoalId, byte[] FeedbackCDR) DecodeFeedbackMessage(byte[] data)
        {
            if (data.Length < 20) throw ActionFrameDecoderException.PayloadTooShort();
            return (data.AsSpan(4, 16).ToArray(), WithHeader(data.AsSpan(20)));
        }

        // MARK: - CancelGoal request

        /// <summary>
        /// Wire shape: <c>[header | uuid[16] | sec (i32) | nanosec (u32)]</c>. A null goal id is the
        /// all-zero UUID and a null stamp component is 0.
        /// </summary>
        internal static byte[] EncodeCancelGoalRequest(byte[]? goalId, int? stampSec, uint? stampNanosec)
        {
            var id = goalId ?? new byte[16];
            RequireGoalId(id);
            var encoder = new CdrEncoder(4 + 16 + 8);
            encoder.WriteEncapsulationHeader();
            encoder.WriteRawBytes(id);
            encoder.WriteInt32(stampSec ?? 0);
            encoder.WriteUInt32(stampNanosec ?? 0);
            return encoder.ToArray();
        }

        internal static (byte[] GoalId, int StampSec, uint StampNanosec) DecodeCancelGoalRequest(byte[] data)
        {
            if (data.Length < 4 + 16 + 8) throw ActionFrameDecoderException.PayloadTooShort();
            try
            {
                var decoder = new CdrDecoder(data);
                var goalId = decoder.ReadRawBytes(16);
                return (goalId, decoder.ReadInt32(), decoder.ReadUInt32());
            }
            catch (CdrDecodingException)
            {
                throw ActionFrameDecoderException.PayloadTooShort();
            }
        }

        // MARK: - CancelGoal response

        /// <summary>
        /// Wire shape: <c>[header | return_code (i8) | pad (3) | count (u32) | { uuid[16] | sec | nanosec } * count]</c>.
        /// </summary>
        internal static byte[] EncodeCancelGoalResponse(sbyte returnCode, IReadOnlyList<CancelGoalAck.GoalEntry> entries)
        {
            var encoder = new CdrEncoder(4 + 8 + entries.Count * 24);
            encoder.WriteEncapsulationHeader();
            encoder.WriteInt8(returnCode);
            encoder.WriteUInt32((uint)entries.Count);
            foreach (var e in entries)
            {
                if (e.Uuid.Length != 16) throw new ArgumentException("uuid must be 16 bytes");
                encoder.WriteRawBytes(e.Uuid);
                encoder.WriteInt32(e.StampSec);
                encoder.WriteUInt32(e.StampNanosec);
            }
            return encoder.ToArray();
        }

        internal static CancelGoalAck DecodeCancelGoalResponse(byte[] data)
        {
            if (data.Length < 4 + 1 + 3 + 4) throw ActionFrameDecoderException.PayloadTooShort();
            try
            {
                var decoder = new CdrDecoder(data);
                var code = decoder.ReadInt8();
                var count = decoder.ReadUInt32();
                // Every entry is 24 bytes; reject a count the payload cannot hold.
                if ((ulong)count * 24 > (ulong)decoder.RemainingBytes) throw ActionFrameDecoderException.PayloadTooShort();
                var output = new List<CancelGoalAck.GoalEntry>((int)count);
                for (int i = 0; i < (int)count; i++)
                {
                    var uuid = decoder.ReadRawBytes(16);
                    var sec = decoder.ReadInt32();
                    var nsec = decoder.ReadUInt32();
                    output.Add(new CancelGoalAck.GoalEntry(uuid, sec, nsec));
                }
                return new CancelGoalAck(code, output);
            }
            catch (CdrDecodingException)
            {
                throw ActionFrameDecoderException.PayloadTooShort();
            }
        }

        // MARK: - GoalStatusArray

        /// <summary>
        /// Wire shape: <c>[header | count (u32) | GoalStatus * count]</c>, each <c>uuid[16] | sec | nanosec | status (i8)</c>,
        /// written field by field with CDR alignment (first entry 25 bytes, later ones 28).
        /// </summary>
        internal static byte[] EncodeStatusArray(IReadOnlyList<ActionStatusEntry> entries)
        {
            var encoder = new CdrEncoder(4 + 4 + entries.Count * 28);
            encoder.WriteEncapsulationHeader();
            encoder.WriteUInt32((uint)entries.Count);
            foreach (var e in entries)
            {
                if (e.Uuid.Length != 16) throw new ArgumentException("uuid must be 16 bytes");
                encoder.WriteRawBytes(e.Uuid);
                encoder.WriteInt32(e.StampSec);
                encoder.WriteUInt32(e.StampNanosec);
                encoder.WriteInt8(e.Status);
            }
            return encoder.ToArray();
        }

        internal static List<ActionStatusEntry> DecodeStatusArray(byte[] data)
        {
            if (data.Length < 8) throw ActionFrameDecoderException.PayloadTooShort();
            try
            {
                var decoder = new CdrDecoder(data);
                var count = decoder.ReadUInt32();
                // Defensive cap mirrors CdrDecoder.MaxSequenceElements (64 MiB / 25 bytes).
                const uint maxCount = (64u * 1024 * 1024) / 25;
                if (count > maxCount) throw new ActionFrameDecoderException(ActionFrameDecoderErrorKind.InvalidCount, count);
                if ((long)count * 25 > decoder.RemainingBytes) throw ActionFrameDecoderException.PayloadTooShort();
                var output = new List<ActionStatusEntry>((int)count);
                for (int i = 0; i < (int)count; i++)
                {
                    var uuid = decoder.ReadRawBytes(16);
                    var sec = decoder.ReadInt32();
                    var nsec = decoder.ReadUInt32();
                    var status = decoder.ReadInt8();
                    output.Add(new ActionStatusEntry(uuid, sec, nsec, status));
                }
                return output;
            }
            catch (CdrDecodingException)
            {
                throw ActionFrameDecoderException.PayloadTooShort();
            }
        }
    }
}
