// Port of swift-ros2 Tests/SwiftROS2RCLTests/MarshalRegistryResolveTests.swift
// Deviation: audio_common_msgs/msg/AudioData and point_cloud_interfaces/msg/CompressedPointCloud2
// are compiled into the registry only when the ROS install ships those packages
// (CSROS2_HAS_AUDIO_COMMON_MSGS / CSROS2_HAS_POINT_CLOUD_INTERFACES); they are checked separately.

using System.Collections.Generic;
using System.IO;
using CSharpROS2.Native.Rcl;
using Xunit;

namespace CSharpROS2.Tests.Rcl
{
    /// <summary>
    /// Registry-expansion guard: every bundled type must resolve through
    /// <c>crcl_marshal_resolve_typesupport</c>. A miss silently drops the type to the route-b
    /// raw-CDR fallback.
    /// </summary>
    [Collection(RclNativeCollection.Name)]
    public sealed class MarshalRegistryResolveTests
    {
        internal static readonly string[] FormerlyTypedTypes =
        {
            "sensor_msgs/msg/BatteryState",
            "sensor_msgs/msg/CameraInfo",
            "sensor_msgs/msg/CompressedImage",
            "sensor_msgs/msg/FluidPressure",
            "sensor_msgs/msg/Illuminance",
            "sensor_msgs/msg/Image",
            "sensor_msgs/msg/Imu",
            "sensor_msgs/msg/Joy",
            "sensor_msgs/msg/MagneticField",
            "sensor_msgs/msg/NavSatFix",
            "sensor_msgs/msg/PointCloud2",
            "sensor_msgs/msg/Range",
            "sensor_msgs/msg/Temperature",
        };

        internal static readonly string[] RegistryOnlyTypes =
        {
            "action_msgs/msg/GoalStatusArray",
            "builtin_interfaces/msg/Time",
            "example_interfaces/msg/String",
            "geometry_msgs/msg/Accel",
            "geometry_msgs/msg/Point",
            "geometry_msgs/msg/Point32",
            "geometry_msgs/msg/Pose",
            "geometry_msgs/msg/PoseStamped",
            "geometry_msgs/msg/Quaternion",
            "geometry_msgs/msg/Transform",
            "geometry_msgs/msg/TransformStamped",
            "geometry_msgs/msg/Twist",
            "geometry_msgs/msg/TwistStamped",
            "geometry_msgs/msg/Vector3",
            "geometry_msgs/msg/Vector3Stamped",
            "geometry_msgs/msg/Wrench",
            "rcl_interfaces/msg/FloatingPointRange",
            "rcl_interfaces/msg/IntegerRange",
            "rcl_interfaces/msg/ListParametersResult",
            "rcl_interfaces/msg/Parameter",
            "rcl_interfaces/msg/ParameterDescriptor",
            "rcl_interfaces/msg/ParameterEvent",
            "rcl_interfaces/msg/ParameterEventDescriptors",
            "rcl_interfaces/msg/ParameterType",
            "rcl_interfaces/msg/ParameterValue",
            "rcl_interfaces/msg/SetParametersResult",
            "sensor_msgs/msg/ChannelFloat32",
            "sensor_msgs/msg/JointState",
            "sensor_msgs/msg/JoyFeedback",
            "sensor_msgs/msg/JoyFeedbackArray",
            "sensor_msgs/msg/LaserEcho",
            "sensor_msgs/msg/LaserScan",
            "sensor_msgs/msg/MultiDOFJointState",
            "sensor_msgs/msg/MultiEchoLaserScan",
            "sensor_msgs/msg/NavSatStatus",
            "sensor_msgs/msg/PointCloud",
            "sensor_msgs/msg/PointField",
            "sensor_msgs/msg/RegionOfInterest",
            "sensor_msgs/msg/RelativeHumidity",
            "sensor_msgs/msg/TimeReference",
            "std_msgs/msg/Bool",
            "std_msgs/msg/Empty",
            "std_msgs/msg/Float64",
            "std_msgs/msg/Header",
            "std_msgs/msg/Int32",
            "std_msgs/msg/String",
            "tf2_msgs/msg/TFMessage",
        };

        /// <summary>Registry-only entries whose packages are optional in a ROS install.</summary>
        internal static readonly string[] OptionalPackageTypes =
        {
            "audio_common_msgs/msg/AudioData",
            "point_cloud_interfaces/msg/CompressedPointCloud2",
        };

        private static bool Resolves(string name) => RclClient.ResolvesTypesupport(name);

        private static bool ServiceResolves(string name) => RclClient.ResolvesServiceTypesupport(name);

        private static List<string> Missing(IEnumerable<string> names, System.Func<string, bool> resolves)
        {
            var missing = new List<string>();
            foreach (var n in names)
                if (!resolves(n)) missing.Add(n);
            return missing;
        }

        [RclFact]
        public void TestEveryFormerlyTypedTypeResolves()
        {
            Assert.Empty(Missing(FormerlyTypedTypes, Resolves));
        }

        [RclFact]
        public void TestEveryRegistryOnlyTypeResolves()
        {
            Assert.Empty(Missing(RegistryOnlyTypes, Resolves));
        }

        /// <summary>
        /// An optional-package entry resolves exactly when the install that csros2_rcl runs against
        /// ships the package (the build defines its CSROS2_HAS_* macro from the same install).
        /// </summary>
        [RclFact]
        public void TestOptionalPackageTypesResolveWhenThePackageIsInstalled()
        {
            var prefix = System.Environment.GetEnvironmentVariable("AMENT_PREFIX_PATH");
            if (string.IsNullOrEmpty(prefix)) return; // cannot tell which packages the build saw
            foreach (var name in OptionalPackageTypes)
            {
                var package = name.Substring(0, name.IndexOf('/'));
                var installed = false;
                foreach (var root in prefix!.Split(Path.PathSeparator))
                    if (Directory.Exists(Path.Combine(root, "include", package))) installed = true;
                if (installed) Assert.True(Resolves(name), $"{name}: package installed but the entry is missing");
            }
        }

        /// <summary>The examples serve example_interfaces/srv/Trigger on RCL next to std_srvs/srv/Trigger.</summary>
        [RclFact]
        public void TestExampleInterfacesTriggerServiceResolves()
        {
            Assert.Empty(Missing(new[] { "example_interfaces/srv/Trigger", "std_srvs/srv/Trigger" }, ServiceResolves));
        }

        /// <summary>Unbundled types must miss the registry (route-b fallback / fail-loud gate).</summary>
        [RclFact]
        public void TestUnbundledTypesDoNotResolve()
        {
            foreach (var name in new[] { "sensor_msgs/msg/DoesNotExist", "my_custom_msgs/msg/NotBundled" })
                Assert.False(Resolves(name), $"{name}: unexpectedly present in the typesupport registry");
        }
    }
}
