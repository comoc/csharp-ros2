using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using CSharpROS2.Messages;
using CSharpROS2.Transport;
using UnityEngine;

namespace CSharpROS2.Unity
{
    /// <summary>
    /// Creates <see cref="Ros2Context"/>s whose native transport is shut down before Unity tears down the
    /// scripting domain: when the application quits and, in the Editor, when play mode ends or scripts
    /// reload. A context left open across a domain reload keeps native threads that call into unloaded
    /// managed code and crash the Editor.
    /// </summary>
    public static class Ros2Unity
    {
        private static readonly object Gate = new object();
        private static readonly List<Ros2Context> Contexts = new List<Ros2Context>();
        private static bool _hooked;

        /// <summary>
        /// <see cref="Ros2Context.CreateAsync(TransportConfig, Ros2Distro, int?, CancellationToken)"/>, plus
        /// the automatic shutdown described on <see cref="Ros2Unity"/>.
        /// </summary>
        public static async Task<Ros2Context> CreateContextAsync(TransportConfig transport,
            Ros2Distro distro = Ros2Distro.Jazzy, int? domainId = null, CancellationToken cancellationToken = default)
        {
            Hook();
            var context = await Ros2Context.CreateAsync(transport, distro, domainId, cancellationToken);
            lock (Gate) Contexts.Add(context);
            return context;
        }

        /// <summary>Shuts down every context made by <see cref="CreateContextAsync"/> and still open.</summary>
        public static void ShutdownAll()
        {
            Ros2Context[] open;
            lock (Gate)
            {
                open = Contexts.ToArray();
                Contexts.Clear();
            }
            foreach (var context in open)
            {
                try
                {
                    context.Dispose();
                }
                catch (Exception e)
                {
                    Debug.LogException(e);
                }
            }
        }

        internal static void Forget(Ros2Context context)
        {
            lock (Gate) Contexts.Remove(context);
        }

        private static void Hook()
        {
            lock (Gate)
            {
                if (_hooked) return;
                _hooked = true;
            }
            Application.quitting += ShutdownAll;
#if UNITY_EDITOR
            UnityEditor.AssemblyReloadEvents.beforeAssemblyReload += ShutdownAll;
            UnityEditor.EditorApplication.playModeStateChanged += state =>
            {
                if (state == UnityEditor.PlayModeStateChange.ExitingPlayMode) ShutdownAll();
            };
#endif
        }
    }
}
