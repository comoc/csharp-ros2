// Port of swift-ros2 Sources/SwiftROS2/Parameters/ROS2ParameterDescriptor.swift, ROS2ParameterError.swift,
// ROS2ParameterResults.swift and ROS2ParameterCallbackHandle.swift.

using System;
using System.Collections.Generic;
using System.Linq;

namespace CSharpROS2
{
    /// <summary>An inclusive range (Swift <c>ClosedRange</c>).</summary>
    public readonly struct ClosedRange<T> : IEquatable<ClosedRange<T>> where T : IComparable<T>
    {
        public T LowerBound { get; }
        public T UpperBound { get; }

        public ClosedRange(T lowerBound, T upperBound)
        {
            if (lowerBound.CompareTo(upperBound) > 0)
                throw new ArgumentException("lowerBound must not exceed upperBound");
            LowerBound = lowerBound;
            UpperBound = upperBound;
        }

        public bool Contains(T value) => value.CompareTo(LowerBound) >= 0 && value.CompareTo(UpperBound) <= 0;

        public bool Equals(ClosedRange<T> other) =>
            EqualityComparer<T>.Default.Equals(LowerBound, other.LowerBound)
            && EqualityComparer<T>.Default.Equals(UpperBound, other.UpperBound);

        public override bool Equals(object? obj) => obj is ClosedRange<T> o && Equals(o);
        public override int GetHashCode() => (LowerBound, UpperBound).GetHashCode();
        public override string ToString() => $"{LowerBound}...{UpperBound}";
    }

    /// <summary>
    /// Descriptor metadata that travels with a declared parameter. Mirrors
    /// <c>rcl_interfaces/msg/ParameterDescriptor</c> with ranges as <see cref="ClosedRange{T}"/> plus an
    /// optional step. The steps are advisory: they cross the wire for tools but are not enforced
    /// (matching rclcpp). A step without a range is not encoded.
    /// </summary>
    public sealed class Ros2ParameterDescriptor : IEquatable<Ros2ParameterDescriptor>
    {
        public string Name { get; set; }
        public Ros2ParameterType Type { get; set; }
        public string Description { get; set; }
        public string AdditionalConstraints { get; set; }
        public bool ReadOnly { get; set; }
        public bool DynamicTyping { get; set; }
        public ClosedRange<double>? FloatingPointRange { get; set; }
        public double? FloatingPointStep { get; set; }
        public ClosedRange<long>? IntegerRange { get; set; }
        public long? IntegerStep { get; set; }

        public Ros2ParameterDescriptor(
            string name = "",
            Ros2ParameterType type = Ros2ParameterType.NotSet,
            string description = "",
            string additionalConstraints = "",
            bool readOnly = false,
            bool dynamicTyping = false,
            ClosedRange<double>? floatingPointRange = null,
            double? floatingPointStep = null,
            ClosedRange<long>? integerRange = null,
            long? integerStep = null)
        {
            Name = name;
            Type = type;
            Description = description;
            AdditionalConstraints = additionalConstraints;
            ReadOnly = readOnly;
            DynamicTyping = dynamicTyping;
            FloatingPointRange = floatingPointRange;
            FloatingPointStep = floatingPointStep;
            IntegerRange = integerRange;
            IntegerStep = integerStep;
        }

        /// <summary>A copy (the descriptor is a value type in Swift).</summary>
        public Ros2ParameterDescriptor Clone() => (Ros2ParameterDescriptor)MemberwiseClone();

        public bool Equals(Ros2ParameterDescriptor? o) => o != null && Name == o.Name && Type == o.Type
            && Description == o.Description && AdditionalConstraints == o.AdditionalConstraints
            && ReadOnly == o.ReadOnly && DynamicTyping == o.DynamicTyping
            && Nullable.Equals(FloatingPointRange, o.FloatingPointRange) && FloatingPointStep == o.FloatingPointStep
            && Nullable.Equals(IntegerRange, o.IntegerRange) && IntegerStep == o.IntegerStep;

        public override bool Equals(object? obj) => Equals(obj as Ros2ParameterDescriptor);
        public override int GetHashCode() => (Name, Type).GetHashCode();
        public override string ToString() => $"Ros2ParameterDescriptor({Name}, {Type})";
    }

    /// <summary>The cases of Swift's <c>ROS2ParameterError</c>.</summary>
    public enum Ros2ParameterErrorKind
    {
        AlreadyDeclared,
        NotDeclared,
        InvalidType,
        InvalidValue,
    }

    /// <summary>
    /// Thrown by the throwing parameter APIs (<c>DeclareParameterAsync</c>, <c>UndeclareParameterAsync</c>,
    /// <c>GetParameterAsync</c>, <c>DescribeParameterAsync</c>). Non-throwing APIs such as
    /// <c>SetParameterAsync</c> report failures through <see cref="Ros2SetParametersResult.Reason"/>.
    /// </summary>
    public sealed class Ros2ParameterException : Exception, IEquatable<Ros2ParameterException>
    {
        public Ros2ParameterErrorKind Kind { get; }
        public string ParameterName { get; }

        /// <summary>The expected type of <see cref="Ros2ParameterErrorKind.InvalidType"/>.</summary>
        public Ros2ParameterType? Expected { get; }

        /// <summary>The actual type of <see cref="Ros2ParameterErrorKind.InvalidType"/>.</summary>
        public Ros2ParameterType? Got { get; }

        /// <summary>The reason of <see cref="Ros2ParameterErrorKind.InvalidValue"/>.</summary>
        public string? Reason { get; }

        private Ros2ParameterException(Ros2ParameterErrorKind kind, string name, string message,
            Ros2ParameterType? expected = null, Ros2ParameterType? got = null, string? reason = null) : base(message)
        {
            Kind = kind;
            ParameterName = name;
            Expected = expected;
            Got = got;
            Reason = reason;
        }

        public static Ros2ParameterException AlreadyDeclared(string name) =>
            new Ros2ParameterException(Ros2ParameterErrorKind.AlreadyDeclared, name, $"parameter '{name}' is already declared");

        public static Ros2ParameterException NotDeclared(string name) =>
            new Ros2ParameterException(Ros2ParameterErrorKind.NotDeclared, name, $"parameter '{name}' is not declared");

        public static Ros2ParameterException InvalidType(string name, Ros2ParameterType expected, Ros2ParameterType got) =>
            new Ros2ParameterException(Ros2ParameterErrorKind.InvalidType, name,
                $"parameter '{name}' expects {expected}, got {got}", expected, got);

        public static Ros2ParameterException InvalidValue(string name, string reason) =>
            new Ros2ParameterException(Ros2ParameterErrorKind.InvalidValue, name, reason, reason: reason);

        public bool Equals(Ros2ParameterException? o) => o != null && Kind == o.Kind && ParameterName == o.ParameterName
            && Expected == o.Expected && Got == o.Got && Reason == o.Reason;
    }

    /// <summary>
    /// Outcome of a single attempted parameter set (<c>rcl_interfaces/msg/SetParametersResult</c>): failures
    /// are reported via <see cref="Successful"/> false plus a human-readable <see cref="Reason"/>.
    /// </summary>
    public sealed class Ros2SetParametersResult : IEquatable<Ros2SetParametersResult>
    {
        public bool Successful { get; }
        public string Reason { get; }

        public Ros2SetParametersResult(bool successful, string reason = "")
        {
            Successful = successful;
            Reason = reason;
        }

        public static Ros2SetParametersResult Success() => new Ros2SetParametersResult(true);

        public static Ros2SetParametersResult Failure(string reason) => new Ros2SetParametersResult(false, reason);

        public bool Equals(Ros2SetParametersResult? o) => o != null && Successful == o.Successful && Reason == o.Reason;
        public override bool Equals(object? obj) => Equals(obj as Ros2SetParametersResult);
        public override int GetHashCode() => Successful.GetHashCode() ^ Reason.GetHashCode();
        public override string ToString() => Successful ? "success" : $"failure({Reason})";
    }

    /// <summary>
    /// Result of a parameter listing (<c>rcl_interfaces/msg/ListParametersResult</c>): the matched names and
    /// every distinct dotted ancestor seen across them (sorted, deduplicated).
    /// </summary>
    public sealed class Ros2ListParametersResult : IEquatable<Ros2ListParametersResult>
    {
        public IReadOnlyList<string> Names { get; }
        public IReadOnlyList<string> Prefixes { get; }

        public Ros2ListParametersResult(IReadOnlyList<string>? names = null, IReadOnlyList<string>? prefixes = null)
        {
            Names = names ?? Array.Empty<string>();
            Prefixes = prefixes ?? Array.Empty<string>();
        }

        public bool Equals(Ros2ListParametersResult? o) =>
            o != null && Names.SequenceEqual(o.Names) && Prefixes.SequenceEqual(o.Prefixes);

        public override bool Equals(object? obj) => Equals(obj as Ros2ListParametersResult);
        public override int GetHashCode() => Names.Count ^ (Prefixes.Count << 8);
        public override string ToString() => $"names=[{string.Join(", ", Names)}] prefixes=[{string.Join(", ", Prefixes)}]";
    }

    /// <summary>
    /// Opaque token returned by the callback-registration methods of <see cref="Ros2Node"/>. Callbacks stay
    /// active until removed with <see cref="Ros2Node.RemoveParameterCallbackAsync"/>; dropping the handle
    /// does not detach.
    /// </summary>
    public readonly struct Ros2ParameterCallbackHandle : IEquatable<Ros2ParameterCallbackHandle>
    {
        internal ulong Id { get; }

        internal Ros2ParameterCallbackHandle(ulong id) => Id = id;

        public bool Equals(Ros2ParameterCallbackHandle other) => Id == other.Id;
        public override bool Equals(object? obj) => obj is Ros2ParameterCallbackHandle o && Equals(o);
        public override int GetHashCode() => Id.GetHashCode();
        public static bool operator ==(Ros2ParameterCallbackHandle a, Ros2ParameterCallbackHandle b) => a.Equals(b);
        public static bool operator !=(Ros2ParameterCallbackHandle a, Ros2ParameterCallbackHandle b) => !a.Equals(b);
    }
}
