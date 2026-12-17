// Port of swift-ros2-common-interfaces Sources/SensorMsgs/CovarianceConstants.swift (Apache-2.0).

namespace SensorMsgs
{
    /// <summary>Conventional covariance values of the ROS sensor messages.</summary>
    public static class CovarianceConstants
    {
        /// <summary>The first element of a covariance that marks it unknown (REP 145).</summary>
        public const double Unknown = -1.0;

        /// <summary>A 3x3 covariance whose every element is <see cref="Unknown"/>.</summary>
        public static double[] UnknownCovariance3x3() => Filled(Unknown);

        /// <summary>A 3x3 covariance of zeros.</summary>
        public static double[] ZeroCovariance3x3() => Filled(0.0);

        private static double[] Filled(double value)
        {
            var result = new double[9];
            for (int i = 0; i < result.Length; i++) result[i] = value;
            return result;
        }
    }
}
