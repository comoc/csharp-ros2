using System.Threading;
using CSharpROS2;
using CSharpROS2.Unity;
using UnityEngine;
using StringMsg = ExampleInterfaces.Msg.String;

/// <summary>Shows the newest message of a topic. The handler runs on the main thread.</summary>
public sealed class Ros2Listener : MonoBehaviour
{
    [SerializeField] private Ros2ContextBehaviour ros2 = null!;
    [SerializeField] private string topic = "chatter";

    private string _last = "(waiting)";

    private async void Start()
    {
        var node = await ros2.CreateNodeAsync("unity_listener");
        // callbackContext: Unity's main-thread SynchronizationContext, so the handler may touch Unity objects.
        await node.CreateSubscriptionAsync<StringMsg>(topic, delivery: SubscriptionDelivery.LatestOnly,
            handler: msg => _last = msg.Data, callbackContext: SynchronizationContext.Current);
    }

    private void OnGUI() => GUI.Label(new Rect(10, 10, 600, 30), $"{topic}: {_last}");
}
