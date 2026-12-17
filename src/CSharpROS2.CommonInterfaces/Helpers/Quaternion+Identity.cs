// Port of swift-ros2-common-interfaces Sources/GeometryMsgs/Quaternion+Identity.swift (Apache-2.0).

namespace GeometryMsgs.Msg
{
    public sealed partial class Quaternion
    {
        /// <summary>The identity rotation (x = y = z = 0, w = 1).</summary>
        public static Quaternion Identity => new Quaternion { W = 1.0 };
    }
}
