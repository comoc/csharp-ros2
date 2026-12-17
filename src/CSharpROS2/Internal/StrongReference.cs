namespace CSharpROS2.Internal
{
    /// <summary>
    /// A strong counterpart of <see cref="System.WeakReference{T}"/>, used where swift-ros2 captures
    /// <c>[weak self]</c> in a transport callback.
    /// </summary>
    /// <remarks>
    /// Swift needs <c>weak</c> there to break the callback → entity retain cycle; the .NET GC collects
    /// cycles, so a strong reference costs nothing. A weak one is harmful: an entity (and the pending
    /// reply table that roots an awaiting caller's continuation) is reachable only through the callback,
    /// so a GC during an <c>await</c> would collect it and drop the reply, hanging the call forever.
    /// Entities therefore live until they are closed (Dispose / Close, or their node or context closes).
    /// </remarks>
    internal sealed class StrongReference<T> where T : class?
    {
        private T _target;

        internal StrongReference(T target) => _target = target;

        internal bool TryGetTarget(out T target)
        {
            target = _target;
            return target != null;
        }

        internal void SetTarget(T target) => _target = target;
    }
}
