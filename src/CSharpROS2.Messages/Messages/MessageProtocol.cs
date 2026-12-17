// Port of swift-ros2-rosidl SwiftROS2Messages/MessageProtocol.swift (Apache-2.0).
//
// netstandard2.1 has no static abstract interface members, so where Swift asks a type
// (`T.typeInfo(for:)`, `T(from: decoder)`) C# asks an instance: generated types have a
// parameterless constructor, and the runtime keeps one default instance per type
// (Ros2Type<T>) to read its type information.

using System;
using CSharpROS2.Cdr;

namespace CSharpROS2.Messages
{
    /// <summary>The ROS name and RIHS01 type hash of a message type.</summary>
    public sealed class Ros2MessageTypeInfo
    {
        /// <summary>The ROS type name, e.g. <c>sensor_msgs/msg/Imu</c>.</summary>
        public string TypeName { get; }

        /// <summary>The RIHS01 hash (<c>RIHS01_&lt;64 hex&gt;</c>), or null where the distro has none.</summary>
        public string? TypeHash { get; }

        public Ros2MessageTypeInfo(string typeName, string? typeHash = null)
        {
            TypeName = typeName ?? throw new ArgumentNullException(nameof(typeName));
            TypeHash = typeHash;
        }

        public Ros2MessageTypeInfo WithoutTypeHashes() => new Ros2MessageTypeInfo(TypeName);

        public override string ToString() => TypeHash == null ? TypeName : $"{TypeName} ({TypeHash})";
    }

    /// <summary>The names and hashes of a service type.</summary>
    public sealed class Ros2ServiceTypeInfo
    {
        /// <summary>The ROS service type name, e.g. <c>std_srvs/srv/Trigger</c>.</summary>
        public string ServiceName { get; }
        public string RequestTypeName { get; }
        public string ResponseTypeName { get; }
        public string? RequestTypeHash { get; }
        public string? ResponseTypeHash { get; }
        public string? ServiceTypeHash { get; }

        public Ros2ServiceTypeInfo(
            string serviceName, string requestTypeName, string responseTypeName,
            string? requestTypeHash = null, string? responseTypeHash = null, string? serviceTypeHash = null)
        {
            ServiceName = serviceName;
            RequestTypeName = requestTypeName;
            ResponseTypeName = responseTypeName;
            RequestTypeHash = requestTypeHash;
            ResponseTypeHash = responseTypeHash;
            ServiceTypeHash = serviceTypeHash;
        }

        public Ros2ServiceTypeInfo WithoutTypeHashes() =>
            new Ros2ServiceTypeInfo(ServiceName, RequestTypeName, ResponseTypeName);
    }

    /// <summary>The name and hashes of an action type and of its derived messages and services.</summary>
    public sealed class Ros2ActionTypeInfo
    {
        /// <summary>The ROS action type name, e.g. <c>example_interfaces/action/Fibonacci</c>.</summary>
        public string ActionName { get; }
        public string? GoalTypeHash { get; }
        public string? ResultTypeHash { get; }
        public string? FeedbackTypeHash { get; }
        public string? SendGoalRequestTypeHash { get; }
        public string? SendGoalResponseTypeHash { get; }
        public string? GetResultRequestTypeHash { get; }
        public string? GetResultResponseTypeHash { get; }
        public string? FeedbackMessageTypeHash { get; }
        public string? SendGoalServiceTypeHash { get; }
        public string? GetResultServiceTypeHash { get; }

        public Ros2ActionTypeInfo(
            string actionName,
            string? goalTypeHash,
            string? resultTypeHash,
            string? feedbackTypeHash,
            string? sendGoalRequestTypeHash,
            string? sendGoalResponseTypeHash,
            string? getResultRequestTypeHash,
            string? getResultResponseTypeHash,
            string? feedbackMessageTypeHash,
            string? sendGoalServiceTypeHash = null,
            string? getResultServiceTypeHash = null)
        {
            ActionName = actionName;
            GoalTypeHash = goalTypeHash;
            ResultTypeHash = resultTypeHash;
            FeedbackTypeHash = feedbackTypeHash;
            SendGoalRequestTypeHash = sendGoalRequestTypeHash;
            SendGoalResponseTypeHash = sendGoalResponseTypeHash;
            GetResultRequestTypeHash = getResultRequestTypeHash;
            GetResultResponseTypeHash = getResultResponseTypeHash;
            FeedbackMessageTypeHash = feedbackMessageTypeHash;
            SendGoalServiceTypeHash = sendGoalServiceTypeHash;
            GetResultServiceTypeHash = getResultServiceTypeHash;
        }

        public Ros2ActionTypeInfo WithoutTypeHashes() =>
            new Ros2ActionTypeInfo(ActionName, null, null, null, null, null, null, null, null);
    }

    // MARK: - CDR

    /// <summary>
    /// A value that writes itself to and reads itself from CDR. <see cref="Decode"/> overwrites
    /// every field of the instance it is called on, which is freshly constructed by the runtime.
    /// </summary>
    public interface ICdrSerializable
    {
        void Encode(CdrEncoder encoder);

        void Decode(CdrDecoder decoder);
    }

    // MARK: - Messages

    /// <summary>A ROS 2 message type (generated code implements it).</summary>
    public interface IRos2Message : ICdrSerializable
    {
        /// <summary>
        /// The type name and the hash the type has on <paramref name="distro"/>. The hash is null
        /// on distributions without type hashes (Humble).
        /// </summary>
        Ros2MessageTypeInfo GetTypeInfo(Ros2Distro distro);
    }

    /// <summary>A ROS 2 service type: a descriptor for its request and response types.</summary>
    public interface IRos2ServiceType<TRequest, TResponse>
        where TRequest : ICdrSerializable, new()
        where TResponse : ICdrSerializable, new()
    {
        Ros2ServiceTypeInfo GetTypeInfo(Ros2Distro distro);
    }

    /// <summary>A ROS 2 action type: a descriptor for its goal, result and feedback types.</summary>
    public interface IRos2ActionType<TGoal, TResult, TFeedback>
        where TGoal : ICdrSerializable, new()
        where TResult : ICdrSerializable, new()
        where TFeedback : ICdrSerializable, new()
    {
        Ros2ActionTypeInfo GetTypeInfo(Ros2Distro distro);
    }

    /// <summary>Type-level helpers for a message type <typeparamref name="T"/>.</summary>
    public static class Ros2Type<T> where T : IRos2Message, new()
    {
        private static readonly T Default = new T();

        public static Ros2MessageTypeInfo GetTypeInfo(Ros2Distro distro) => Default.GetTypeInfo(distro);
    }

    /// <summary>Encoding and decoding helpers.</summary>
    public static class Cdr
    {
        /// <summary>Encodes <paramref name="value"/> with its encapsulation header.</summary>
        public static byte[] Serialize<T>(T value, Ros2Distro distro = Ros2Distro.Jazzy) where T : ICdrSerializable
        {
            var encoder = new CdrEncoder(distro);
            encoder.WriteEncapsulationHeader();
            value.Encode(encoder);
            return encoder.ToArray();
        }

        /// <summary>Decodes a <typeparamref name="T"/> from bytes that start with the encapsulation header.</summary>
        public static T Deserialize<T>(ReadOnlyMemory<byte> data, Ros2Distro distro = Ros2Distro.Jazzy)
            where T : ICdrSerializable, new()
        {
            var decoder = new CdrDecoder(data, distro);
            var value = new T();
            value.Decode(decoder);
            return value;
        }

        /// <summary>Decodes a <typeparamref name="T"/> at the decoder's position.</summary>
        public static T Read<T>(CdrDecoder decoder) where T : ICdrSerializable, new()
        {
            var value = new T();
            value.Decode(decoder);
            return value;
        }
    }

    /// <summary>A message that does not fit its type's bounds and cannot be encoded.</summary>
    public sealed class CdrSerializationException : Exception
    {
        public string Field { get; }

        private CdrSerializationException(string field, string message) : base(message) => Field = field;

        public static CdrSerializationException InvalidArrayLength(string field, int expected, int actual) =>
            new CdrSerializationException(field,
                $"Field '{field}' is a fixed-size array of {expected} elements but holds {actual}");

        public static CdrSerializationException SequenceTooLong(string field, int maximum, int actual) =>
            new CdrSerializationException(field,
                $"Field '{field}' is a sequence of at most {maximum} elements but holds {actual}");

        public static CdrSerializationException StringTooLong(string field, int maximum, int actual) =>
            new CdrSerializationException(field,
                $"Field '{field}' is a string of at most {maximum} bytes but holds {actual}");
    }
}
