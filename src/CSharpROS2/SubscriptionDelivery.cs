// Port of swift-ros2 Sources/SwiftROS2/SubscriptionDelivery.swift
// How a subscription hands its messages to the caller.

namespace CSharpROS2
{
    /// <summary>How a subscription delivers its messages.</summary>
    public enum SubscriptionDelivery
    {
        /// <summary>
        /// Every message: decoded on the transport's receive thread, written into
        /// <see cref="Ros2Subscription{M}.Messages"/> (which keeps the newest 100), then passed to the
        /// handler. The buffer fills even when a handler is set and nobody reads <c>Messages</c>, so a
        /// stream subscription of large messages holds up to 100 of them; use <see cref="LatestOnly"/> for those.
        /// </summary>
        Stream,

        /// <summary>
        /// Only the newest message. The transport's receive thread stores the raw payload in a one-message
        /// slot, replacing an undelivered one, and returns. A serial delivery worker owned by the
        /// subscription decodes the slot's payload and calls the handler. A payload replaced before it was
        /// delivered is never decoded. <c>Messages</c> is empty and already finished. The reader keeps
        /// history keep-last 1.
        /// </summary>
        LatestOnly,
    }
}
