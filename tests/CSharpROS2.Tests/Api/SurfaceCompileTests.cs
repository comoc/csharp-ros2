// Port of swift-ros2 Tests/SwiftROS2Tests/DocumentationSnippetTests.swift and PublicSurfaceTests.swift.
//
// Adapted into compile-checks: each snippet is a lambda that is built but never run (it would need a live
// transport). Because this test assembly sees the library's internals (InternalsVisibleTo), compiling alone
// cannot prove the API is public, so PublicSurfaceTests also checks with reflection that the types and
// members the snippets use are public. Where Swift used the fixture `Image` as a stand-in for
// nav_msgs/msg/OccupancyGrid, the C# snippets use NavMsgs.Msg.OccupancyGrid itself.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading.Tasks;
using ActionMsgs.Msg;
using BuiltinInterfaces.Msg;
using CSharpROS2.Cdr;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using ExampleInterfaces.Action;
using GeometryMsgs.Msg;
using NavMsgs.Msg;
using SensorMsgs.Msg;
using Tf2Msgs.Msg;
using Xunit;

namespace CSharpROS2.Tests.Api
{
    /// <summary>The README / migration / guide snippets, compile-only.</summary>
    public class DocumentationSnippetTests
    {
        /// <summary>"Subscription delivery" / "Latest-only delivery".</summary>
        [Fact]
        public void LatestOnlySnippetCompiles()
        {
            Func<Ros2Node, Action<Image>, Task> snippet = async (node, render) =>
            {
                var camera = await node.CreateSubscriptionAsync<Image>("camera/image_raw", QosProfile.SensorData,
                    SubscriptionDelivery.LatestOnly, image => render(image));
                camera.Cancel();
            };
            Assert.NotNull(snippet);
        }

        /// <summary>"Stream delivery" and "Attaching the handler at creation".</summary>
        [Fact]
        public void StreamAndHandlerSnippetsCompile()
        {
            Func<Ros2Node, Action<TransformStamped[]>, Task> snippet = async (node, store) =>
            {
                var sub = await node.CreateSubscriptionAsync<Imu>("imu");
                await foreach (var imu in sub.Messages) Console.WriteLine(imu.LinearAcceleration);
                var staticTransforms = await node.CreateSubscriptionAsync<TFMessage>("/tf_static", QosProfile.Latched,
                    SubscriptionDelivery.Stream, message => store(message.Transforms));
                staticTransforms.Cancel();
            };
            Assert.NotNull(snippet);
        }

        /// <summary>"Topic graph" / "Discovering Topics".</summary>
        [Fact]
        public void TopicGraphListingSnippetsCompile()
        {
            Func<Ros2Context, Task> snippet = async context =>
            {
                foreach (var topic in await context.TopicGraphAsync())
                {
                    var latched = topic.Publishers.All(p => p.Durability == QosDurability.TransientLocal);
                    Console.WriteLine($"{topic.Name} {topic.TypeName} {topic.Publishers.Count} {(latched ? "latched" : "")}");
                }
                foreach (var topic in await context.TopicGraphAsync())
                {
                    Console.WriteLine($"{topic.Name} {topic.TypeName}");
                    foreach (var publisher in topic.Publishers)
                        Console.WriteLine($"  {publisher.NodeNamespace} {publisher.NodeName} {publisher.Reliability} {publisher.Durability}");
                }
            };
            Assert.NotNull(snippet);
        }

        /// <summary>"Choosing a subscriber QoS" and the migration recipe.</summary>
        [Fact]
        public void SubscriberQoSFromGraphSnippetCompiles()
        {
            Func<Ros2Context, Ros2Node, Action<OccupancyGrid>, Task> snippet = async (context, node, show) =>
            {
                const string ownNamespace = "/viewer";
                var graph = await context.TopicGraphAsync();
                var map = graph.FirstOrDefault(t => t.Name == "/map" && t.TypeName == "nav_msgs/msg/OccupancyGrid");
                if (map == null) return;

                // Drop this app's own publishers; the graph lists them too.
                var publishers = map.Publishers.Where(p => p.NodeNamespace != ownNamespace).ToList();
                if (publishers.Count == 0) return;

                var qos = new QosProfile(
                    publishers.All(p => p.Reliability == QosReliability.Reliable) ? QosReliability.Reliable : QosReliability.BestEffort,
                    publishers.All(p => p.Durability == QosDurability.TransientLocal) ? QosDurability.TransientLocal : QosDurability.Volatile,
                    QosHistory.KeepLast(1));
                var subscription = await node.CreateSubscriptionAsync<OccupancyGrid>(map.Name, qos,
                    SubscriptionDelivery.LatestOnly, grid => show(grid));
                subscription.Cancel();
            };
            Assert.NotNull(snippet);
        }

        /// <summary>A graph poll that keeps the last good graph on a missed poll.</summary>
        [Fact]
        public void GraphPollSnippetCompiles()
        {
            Func<Ros2Context, Task> snippet = async context =>
            {
                IReadOnlyList<TopicInfo> lastGraph = Array.Empty<TopicInfo>();
                try
                {
                    lastGraph = await context.TopicGraphAsync();
                }
                catch (TransportException e) when (e.Kind == TransportErrorKind.SessionUnhealthy)
                {
                    // A missed poll: keep lastGraph and try again on the next tick.
                }
                GC.KeepAlive(lastGraph);
            };
            Assert.NotNull(snippet);
        }

        /// <summary>"Actions" client side: the result of a goal that did not succeed.</summary>
        [Fact]
        public void ActionWrappedResultSnippetCompiles()
        {
            Func<ActionGoalHandle<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>, Task> snippet = async handle =>
            {
                var wrapped = await handle.WrappedResultAsync(TimeSpan.FromSeconds(30));
                if (wrapped.Status != ActionGoalStatus.Succeeded && wrapped.Result is { } result)
                    Console.WriteLine($"Goal {wrapped.Status}: {result}");
            };
            Assert.NotNull(snippet);
        }
    }

    public class PublicSurfaceTests
    {
        [Fact]
        public void ConnectivityProbeRecipeCompiles()
        {
            Func<Task> probe = async () =>
            {
                var ctx = await Ros2Context.CreateAsync(TransportConfig.Zenoh("tcp/127.0.0.1:1"));
                _ = ctx.IsConnected;
                _ = ctx.SessionId;
                await ctx.ShutdownAsync();
            };
            Assert.NotNull(probe);
        }

        /// <summary>The delivery modes and the CreateSubscriptionAsync parameters that take them.</summary>
        [Fact]
        public void SubscriptionDeliveryOverloadsCompile()
        {
            Func<Ros2Node, Task> subscribe = async node =>
            {
                var modes = new[] { SubscriptionDelivery.Stream, SubscriptionDelivery.LatestOnly };
                Ros2Subscription<GoalStatusArray> plain = await node.CreateSubscriptionAsync<GoalStatusArray>("plain");
                var latest = await node.CreateSubscriptionAsync<GoalStatusArray>("latest", QosProfile.SensorData, modes[1]);
                var withHandler = await node.CreateSubscriptionAsync<GoalStatusArray>("handled", QosProfile.Latched,
                    SubscriptionDelivery.Stream, status => GC.KeepAlive(status.StatusList));
                latest.OnMessage(_ => { });
                foreach (var sub in new[] { plain, latest, withHandler }) sub.Cancel();
            };
            Assert.NotNull(subscribe);
        }

        [Fact]
        public void UmbrellaReexportsRosidl()
        {
            var encoder = new CdrEncoder();
            encoder.WriteEncapsulationHeader();
            new Time { Sec = 1, Nanosec = 2 }.Encode(encoder);
            Assert.False(Ros2Distro.Jazzy.IsLegacySchema());
            Assert.Equal("action_msgs/msg/GoalStatusArray", GoalStatusArray.TypeInfo.TypeName);
            Assert.Equal("rcl_interfaces/msg/ParameterValue", RclInterfaces.Msg.ParameterValue.TypeInfo.TypeName);
            Assert.Equal(16, new UniqueIdentifierMsgs.Msg.UUID().Uuid.Length);
        }

        /// <summary>The topic graph, its result types and their public constructors; compile-only.</summary>
        [Fact]
        public void TopicGraphSurfaceCompiles()
        {
            Func<Ros2Context, Task> read = async ctx =>
            {
                IReadOnlyList<TopicInfo> graph = await ctx.TopicGraphAsync();
                foreach (var topic in graph)
                {
                    IReadOnlyList<EndpointQos> qos = topic.Publishers;
                    GC.KeepAlive((topic.Name, topic.TypeName,
                        qos.Select(q => (q.Reliability, q.Durability, q.NodeName, q.NodeNamespace)).ToList()));
                }
                var built = new TopicInfo("/map", "nav_msgs/msg/OccupancyGrid", new[]
                {
                    new EndpointQos(QosReliability.Reliable, QosDurability.TransientLocal, "map_server", "/"),
                });
                GC.KeepAlive(graph.Contains(built));
            };
            Assert.NotNull(read);
        }

        /// <summary>
        /// C# addition: the compile-checks above also compile against internal API (InternalsVisibleTo), so the
        /// types and members they use are checked to be public here.
        /// </summary>
        [Fact]
        public void SnippetApiIsPublic()
        {
            var types = new[]
            {
                typeof(Ros2Context), typeof(Ros2Node), typeof(Ros2Publisher<>), typeof(Ros2Subscription<>),
                typeof(Ros2Service<,>), typeof(Ros2Client<,>), typeof(Ros2ActionServer<,,>), typeof(Ros2ActionClient<,,>),
                typeof(ActionGoalHandle<,,>), typeof(ActionServerHandler<,,>), typeof(IActionServerHandler<,,>),
                typeof(ActionResult<>), typeof(ActionWrappedResult<>), typeof(ActionException), typeof(CancelRejection),
                typeof(QosProfile), typeof(QosHistory), typeof(SubscriptionDelivery), typeof(Ros2NodeOptions),
                typeof(ServiceException), typeof(TopicInfo), typeof(EndpointQos), typeof(TransportConfig),
                typeof(TransportException), typeof(Ros2ParameterClient), typeof(Ros2ParameterValue),
                typeof(Ros2ParameterDescriptor), typeof(Ros2SetParametersResult),
            };
            foreach (var t in types) Assert.True(t.IsPublic, $"{t.Name} is not public");

            void Member(Type t, string name)
            {
                var found = t.GetMember(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.Static);
                Assert.True(found.Length > 0, $"{t.Name}.{name} is not public");
            }
            Member(typeof(Ros2Context), nameof(Ros2Context.CreateAsync));
            Member(typeof(Ros2Context), nameof(Ros2Context.CreateNodeAsync));
            Member(typeof(Ros2Context), nameof(Ros2Context.TopicGraphAsync));
            Member(typeof(Ros2Context), nameof(Ros2Context.ShutdownAsync));
            Member(typeof(Ros2Context), nameof(Ros2Context.IsConnected));
            Member(typeof(Ros2Context), nameof(Ros2Context.SessionId));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreatePublisherAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateSubscriptionAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateServiceAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateClientAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateActionServerAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateActionClientAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.CreateParameterClientAsync));
            Member(typeof(Ros2Node), nameof(Ros2Node.DestroyAsync));
            Member(typeof(Ros2Subscription<>), "Messages");
            Member(typeof(Ros2Subscription<>), "OnMessage");
            Member(typeof(Ros2Subscription<>), "Cancel");
            Member(typeof(ActionGoalHandle<,,>), "WrappedResultAsync");
            Member(typeof(ActionGoalHandle<,,>), "ResultAsync");
            Member(typeof(TopicInfo), "Publishers");
            Assert.NotNull(typeof(TopicInfo).GetConstructor(new[] { typeof(string), typeof(string), typeof(IReadOnlyList<EndpointQos>) }));
            Assert.NotNull(typeof(EndpointQos).GetConstructor(new[] { typeof(QosReliability), typeof(QosDurability), typeof(string), typeof(string) }));
        }
    }
}
