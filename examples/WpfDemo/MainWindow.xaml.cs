// WPF sample: publishes and subscribes example_interfaces/msg/String on one topic.
// The subscription's handler runs on the UI thread (callbackContext), so it updates controls directly.

using System;
using System.ComponentModel;
using System.Threading;
using System.Windows;
using CSharpROS2;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using StringMsg = ExampleInterfaces.Msg.String;

namespace WpfDemo
{
    public partial class MainWindow : Window
    {
        private const int MaxShown = 200;

        private Ros2Context? _context;
        private Ros2Publisher<StringMsg>? _publisher;

        public MainWindow() => InitializeComponent();

        private async void OnConnect(object sender, RoutedEventArgs e)
        {
            ConnectButton.IsEnabled = false;
            try
            {
                if (_context != null)
                {
                    await Disconnect();
                    return;
                }
                StatusText.Text = "Connecting…";
                var domain = int.TryParse(DomainBox.Text, out var d) ? d : 0;
                _context = await Ros2Context.CreateAsync(MakeTransport(domain), Ros2Distro.Jazzy);
                var node = await _context.CreateNodeAsync("wpf_demo");
                _publisher = await node.CreatePublisherAsync<StringMsg>(TopicBox.Text);
                await node.CreateSubscriptionAsync<StringMsg>(TopicBox.Text, handler: OnMessage,
                    callbackContext: SynchronizationContext.Current);
                StatusText.Text = $"Connected ({TransportBox.Text}, domain {domain}) on /{TopicBox.Text.TrimStart('/')}";
                ConnectButton.Content = "Disconnect";
                PublishButton.IsEnabled = true;
            }
            catch (Exception ex)
            {
                StatusText.Text = "Error: " + ex.Message;
                await Disconnect();
            }
            finally
            {
                ConnectButton.IsEnabled = true;
            }
        }

        private void OnPublish(object sender, RoutedEventArgs e) =>
            _publisher?.Publish(new StringMsg { Data = MessageText.Text });

        private void OnMessage(StringMsg msg)
        {
            ReceivedList.Items.Add($"{DateTime.Now:HH:mm:ss.fff}  {msg.Data}");
            if (ReceivedList.Items.Count > MaxShown) ReceivedList.Items.RemoveAt(0);
            ReceivedList.ScrollIntoView(ReceivedList.Items[ReceivedList.Items.Count - 1]);
        }

        private TransportConfig MakeTransport(int domain)
        {
            switch (TransportBox.SelectedIndex)
            {
                case 0:
                    return TransportConfig.Zenoh(AddressBox.Text, domain);
                case 1:
                    return TransportConfig.DdsMulticast(domain);
                default:
                    var peer = new DDSPeer(AddressBox.Text, (ushort)(7400 + domain * 250));
                    return TransportConfig.DdsUnicast(new[] { peer }, domain);
            }
        }

        private async System.Threading.Tasks.Task Disconnect()
        {
            var context = _context;
            _context = null;
            _publisher = null;
            PublishButton.IsEnabled = false;
            ConnectButton.Content = "Connect";
            if (context != null) await context.ShutdownAsync();
            StatusText.Text = "Disconnected";
        }

        protected override void OnClosing(CancelEventArgs e)
        {
            // Close the native transport before the process exits.
            _context?.Dispose();
            base.OnClosing(e);
        }
    }
}
