using System.Collections;
using CSharpROS2;
using CSharpROS2.Unity;
using UnityEngine;
using StringMsg = ExampleInterfaces.Msg.String;

/// <summary>Publishes "Hello from Unity: N" on a topic once per <see cref="interval"/> seconds.</summary>
public sealed class Ros2Talker : MonoBehaviour
{
    [SerializeField] private Ros2ContextBehaviour ros2 = null!;
    [SerializeField] private string topic = "chatter";
    [SerializeField] private float interval = 1f;

    private Ros2Publisher<StringMsg>? _publisher;

    private async void Start()
    {
        var node = await ros2.CreateNodeAsync("unity_talker");
        _publisher = await node.CreatePublisherAsync<StringMsg>(topic);
        StartCoroutine(Publish());
    }

    private IEnumerator Publish()
    {
        for (var count = 1; ; count++)
        {
            _publisher?.Publish(new StringMsg { Data = $"Hello from Unity: {count}" });
            yield return new WaitForSeconds(interval);
        }
    }
}
