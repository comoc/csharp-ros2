// Port of swift-ros2-rosidl SwiftROS2Gen/IR/ServiceDescription.swift (Apache-2.0).
//
// The types rosidl adds to the type description of a service (Iron and later), so the generator
// can compute service-level and action-level RIHS01 hashes.

using System.Collections.Generic;

namespace CSharpROS2.Gen
{
    public static class ServiceDescription
    {
        private static FieldType Prim(PrimitiveType p) => new FieldType.Primitive(p);

        /// <summary><c>builtin_interfaces/msg/Time</c>, referenced by <c>ServiceEventInfo.stamp</c>.</summary>
        public static readonly MessageIR Time = new MessageIR(
            "builtin_interfaces", "Time", MessageKind.Msg,
            new[]
            {
                new FieldIR("sec", "sec", Prim(PrimitiveType.Int32)),
                new FieldIR("nanosec", "nanosec", Prim(PrimitiveType.UInt32)),
            });

        /// <summary><c>service_msgs/msg/ServiceEventInfo</c>, the <c>info</c> field of every <c>&lt;Service&gt;_Event</c>.</summary>
        public static readonly MessageIR ServiceEventInfo = new MessageIR(
            "service_msgs", "ServiceEventInfo", MessageKind.Msg,
            new[]
            {
                new FieldIR("event_type", "eventType", Prim(PrimitiveType.UInt8)),
                new FieldIR("stamp", "stamp", new FieldType.Nested("builtin_interfaces", "Time")),
                new FieldIR("client_gid", "clientGid", new FieldType.Array(Prim(PrimitiveType.Char), 16)),
                new FieldIR("sequence_number", "sequenceNumber", Prim(PrimitiveType.Int64)),
            });

        public static MessageIR EventIR(string package, MessageKind kind, string serviceName) => new MessageIR(
            package, $"{serviceName}_Event", kind,
            new[]
            {
                new FieldIR("info", "info", new FieldType.Nested("service_msgs", "ServiceEventInfo")),
                new FieldIR("request", "request",
                    new FieldType.Sequence(new FieldType.Nested(package, $"{serviceName}_Request"), 1)),
                new FieldIR("response", "response",
                    new FieldType.Sequence(new FieldType.Nested(package, $"{serviceName}_Response"), 1)),
            });

        public static MessageIR ServiceIR(string package, MessageKind kind, string serviceName) => new MessageIR(
            package, serviceName, kind,
            new[]
            {
                new FieldIR("request_message", "requestMessage", new FieldType.Nested(package, $"{serviceName}_Request")),
                new FieldIR("response_message", "responseMessage", new FieldType.Nested(package, $"{serviceName}_Response")),
                new FieldIR("event_message", "eventMessage", new FieldType.Nested(package, $"{serviceName}_Event")),
            });

        public static MessageIR ActionLevelIR(string package, string actionName)
        {
            FieldIR Field(string name, string camel, string suffix) =>
                new FieldIR(name, camel, new FieldType.Nested(package, $"{actionName}_{suffix}"));
            return new MessageIR(package, actionName, MessageKind.Action, new[]
            {
                Field("goal", "goal", "Goal"),
                Field("result", "result", "Result"),
                Field("feedback", "feedback", "Feedback"),
                Field("send_goal_service", "sendGoalService", "SendGoal"),
                Field("get_result_service", "getResultService", "GetResult"),
                Field("feedback_message", "feedbackMessage", "FeedbackMessage"),
            });
        }

        /// <summary>
        /// Adds the <c>_Event</c> and service-level types of one service to <paramref name="registry"/>, plus
        /// <c>Time</c> and <c>ServiceEventInfo</c> when the registry has no entry for them.
        /// </summary>
        public static void Register(string package, MessageKind kind, string serviceName, Dictionary<string, MessageIR> registry)
        {
            foreach (var baseIR in new[] { Time, ServiceEventInfo })
                if (!registry.ContainsKey(baseIR.RosTypeName)) registry[baseIR.RosTypeName] = baseIR;
            foreach (var ir in new[] { EventIR(package, kind, serviceName), ServiceIR(package, kind, serviceName) })
                registry[ir.RosTypeName] = ir;
        }

        /// <summary>Adds an action's <c>_SendGoal</c> and <c>_GetResult</c> services and its action-level type.</summary>
        public static void Register(ActionIR action, Dictionary<string, MessageIR> registry)
        {
            foreach (var service in new[] { "SendGoal", "GetResult" })
                Register(action.Package, MessageKind.Action, $"{action.TypeName}_{service}", registry);
            var actionLevel = ActionLevelIR(action.Package, action.TypeName);
            registry[actionLevel.RosTypeName] = actionLevel;
        }
    }
}
