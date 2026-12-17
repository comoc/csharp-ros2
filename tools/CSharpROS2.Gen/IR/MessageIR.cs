// Port of swift-ros2-rosidl SwiftROS2Gen/IR/{MessageIR,FieldAvailability,IRMergeError,ActionIR}.swift (Apache-2.0).

using System;
using System.Collections.Generic;
using System.Linq;

namespace CSharpROS2.Gen
{
    /// <summary>The ROS 2 IDL family a <see cref="MessageIR"/> came from.</summary>
    public enum MessageKind { Msg, Srv, Action }

    public static class MessageKinds
    {
        public static readonly MessageKind[] All = { MessageKind.Msg, MessageKind.Srv, MessageKind.Action };

        public static string RawValue(this MessageKind kind) => kind switch
        {
            MessageKind.Msg => "msg",
            MessageKind.Srv => "srv",
            _ => "action",
        };
    }

    /// <summary>The resolved type of a single message field.</summary>
    public abstract record FieldType
    {
        public sealed record Primitive(PrimitiveType Type) : FieldType;

        /// <summary>A reference to another message type, always with its package resolved.</summary>
        public sealed record Nested(string Package, string TypeName) : FieldType;

        public sealed record Array(FieldType Element, int Length) : FieldType;

        public sealed record Sequence(FieldType Element, int? UpperBound) : FieldType;

        public sealed record BoundedString(bool IsWide, int UpperBound) : FieldType;

        /// <summary>The type as an IDL file writes it: <c>int32</c>, <c>string&lt;=8</c>, <c>geometry_msgs/Pose[3]</c>.</summary>
        public string IdlName() => this switch
        {
            Primitive p => p.Type.RawValue(),
            Nested n => $"{n.Package}/{n.TypeName}",
            Array a => $"{a.Element.IdlName()}[{a.Length}]",
            Sequence s => $"{s.Element.IdlName()}[{(s.UpperBound is int u ? "<=" + u : "")}]",
            BoundedString b => $"{(b.IsWide ? "wstring" : "string")}<={b.UpperBound}",
            _ => throw new InvalidOperationException(),
        };

        /// <summary>The nested type the field ultimately refers to, through arrays and sequences.</summary>
        public Nested? NestedTarget() => this switch
        {
            Nested n => n,
            Array a => a.Element.NestedTarget(),
            Sequence s => s.Element.NestedTarget(),
            _ => null,
        };
    }

    /// <summary>A typed field default or constant value.</summary>
    public abstract record DefaultValue
    {
        public sealed record Bool(bool Value) : DefaultValue;
        public sealed record Int(long Value) : DefaultValue;
        public sealed record UInt(ulong Value) : DefaultValue;
        public sealed record Float(double Value) : DefaultValue;
        public sealed record String(string Value) : DefaultValue;

        public sealed record Array(IReadOnlyList<DefaultValue> Items) : DefaultValue
        {
            public bool Equals(Array? other) => other != null && Items.SequenceEqual(other.Items);
            public override int GetHashCode() => Items.Count;
        }

        /// <summary>No value; the IR builder no longer produces it.</summary>
        public sealed record Empty : DefaultValue;
    }

    /// <summary>Which ROS 2 distros define a field of a merged message: null set means all.</summary>
    public sealed class FieldAvailability : IEquatable<FieldAvailability>
    {
        public static readonly FieldAvailability All = new FieldAvailability(null);

        /// <summary>The distros that have the field, or null for every distro the message was built against.</summary>
        public IReadOnlySet<string>? OnlyIn { get; }

        private FieldAvailability(IReadOnlySet<string>? onlyIn) => OnlyIn = onlyIn;

        public static FieldAvailability Only(IEnumerable<string> distros) => new FieldAvailability(new HashSet<string>(distros));

        public bool IsAll => OnlyIn == null;

        public bool Includes(string distro) => OnlyIn == null || OnlyIn.Contains(distro);

        public bool Equals(FieldAvailability? other) =>
            other != null && (OnlyIn == null ? other.OnlyIn == null : other.OnlyIn != null && OnlyIn.SetEquals(other.OnlyIn));

        public override bool Equals(object? obj) => Equals(obj as FieldAvailability);
        public override int GetHashCode() => OnlyIn?.Count ?? -1;
    }

    /// <summary>Intermediate representation of a single field.</summary>
    public sealed record FieldIR(
        string Ros2Name, string CamelName, FieldType Type, DefaultValue? DefaultValue = null,
        FieldAvailability? Availability = null)
    {
        public FieldAvailability Availability { get; init; } = Availability ?? FieldAvailability.All;
    }

    /// <summary>A typed, validated constant declaration.</summary>
    public sealed record ConstantIR(string Ros2Name, PrimitiveType Type, DefaultValue Value);

    /// <summary>Distro-neutral intermediate representation of a single ROS 2 message type.</summary>
    public sealed class MessageIR
    {
        public string Package { get; }
        public string TypeName { get; }
        public MessageKind Kind { get; }
        public IReadOnlyList<FieldIR> Fields { get; }
        public IReadOnlyList<ConstantIR> Constants { get; }

        /// <summary>
        /// Hash for each distro the IR was hashed for. A present key with a null value means the distro
        /// has the type but no RIHS01 (Humble).
        /// </summary>
        public Dictionary<string, string?> PerDistroHashes { get; }

        /// <summary>For each distro the IR was built against, the ROS names of the fields it has.</summary>
        public Dictionary<string, HashSet<string>> PerDistroFieldPresence { get; }

        public MessageIR(
            string package, string typeName, MessageKind kind, IReadOnlyList<FieldIR> fields,
            IReadOnlyList<ConstantIR>? constants = null, Dictionary<string, string?>? perDistroHashes = null,
            Dictionary<string, HashSet<string>>? perDistroFieldPresence = null)
        {
            Package = package;
            TypeName = typeName;
            Kind = kind;
            Fields = fields;
            Constants = constants ?? System.Array.Empty<ConstantIR>();
            PerDistroHashes = perDistroHashes ?? new Dictionary<string, string?>();
            PerDistroFieldPresence = perDistroFieldPresence ?? new Dictionary<string, HashSet<string>>();
        }

        /// <summary><c>std_msgs/msg/Bool</c> or <c>action_msgs/srv/CancelGoal_Request</c>.</summary>
        public string RosTypeName => $"{Package}/{Kind.RawValue()}/{TypeName}";

        public MessageIR With(
            IReadOnlyList<FieldIR>? fields = null, Dictionary<string, string?>? perDistroHashes = null) =>
            new MessageIR(Package, TypeName, Kind, fields ?? Fields, Constants, perDistroHashes ?? PerDistroHashes,
                PerDistroFieldPresence);
    }

    /// <summary>Failure to merge distro-specific IDLs into one IR.</summary>
    public sealed class IRMergeError : Exception
    {
        public enum ErrorKind { ConflictingFieldType, IdentityMismatch }

        public ErrorKind Kind { get; }
        public string TypeName { get; }
        public string? FieldName { get; }
        public IReadOnlyDictionary<string, FieldType>? PerDistroTypes { get; }

        public IRMergeError(ErrorKind kind, string typeName, string message, string? fieldName = null,
            IReadOnlyDictionary<string, FieldType>? perDistroTypes = null) : base(message)
        {
            Kind = kind;
            TypeName = typeName;
            FieldName = fieldName;
            PerDistroTypes = perDistroTypes;
        }
    }

    /// <summary>An error produced while validating defaults and constants.</summary>
    public sealed class IRBuildError : Exception
    {
        /// <summary>The 1-based IDL line of the field or constant the error is about, when known.</summary>
        public int? Line { get; }

        public IRBuildError(string message, int? line = null) : base(message) => Line = line;
    }

    /// <summary>Per-distro hashes for an action's eight contained types and two services.</summary>
    public sealed record ActionHashes(
        string GoalHash, string ResultHash, string FeedbackHash,
        string SendGoalRequestHash, string SendGoalResponseHash,
        string GetResultRequestHash, string GetResultResponseHash,
        string FeedbackMessageHash,
        string? SendGoalServiceHash = null, string? GetResultServiceHash = null);

    /// <summary>The RIHS01 hashes of a service for one distribution.</summary>
    public sealed record ServiceHashes(string? RequestHash, string? ResponseHash, string? ServiceHash);

    /// <summary>Distro-neutral IR of a ROS 2 action: its three parts and five wire wrappers.</summary>
    public sealed class ActionIR
    {
        public string Package { get; }
        public string TypeName { get; }
        public MessageIR Goal { get; set; }
        public MessageIR Result { get; set; }
        public MessageIR Feedback { get; set; }
        public MessageIR SendGoalRequest { get; set; }
        public MessageIR SendGoalResponse { get; set; }
        public MessageIR GetResultRequest { get; set; }
        public MessageIR GetResultResponse { get; set; }
        public MessageIR FeedbackMessage { get; set; }
        public Dictionary<string, ActionHashes> PerDistroHashes { get; } = new Dictionary<string, ActionHashes>();

        public ActionIR(
            string package, string typeName, MessageIR goal, MessageIR result, MessageIR feedback,
            MessageIR sendGoalRequest, MessageIR sendGoalResponse, MessageIR getResultRequest,
            MessageIR getResultResponse, MessageIR feedbackMessage)
        {
            Package = package;
            TypeName = typeName;
            Goal = goal;
            Result = result;
            Feedback = feedback;
            SendGoalRequest = sendGoalRequest;
            SendGoalResponse = sendGoalResponse;
            GetResultRequest = getResultRequest;
            GetResultResponse = getResultResponse;
            FeedbackMessage = feedbackMessage;
        }

        public string RosActionName => $"{Package}/action/{TypeName}";

        public IEnumerable<MessageIR> Parts => new[] { Goal, Result, Feedback };

        public IEnumerable<MessageIR> Wrappers =>
            new[] { SendGoalRequest, SendGoalResponse, GetResultRequest, GetResultResponse, FeedbackMessage };
    }
}
