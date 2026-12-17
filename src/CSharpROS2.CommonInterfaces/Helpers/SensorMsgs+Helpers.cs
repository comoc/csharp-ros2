// Port of swift-ros2-common-interfaces Sources/SensorMsgs/SensorMsgs+Helpers.swift (Apache-2.0):
// enums for ROS constants and factory helpers. The Swift enums nested in a message are namespace-level
// here (a nested type may not share its name with the property that holds the value). The Swift
// `Data` initializers and `dataAsData` have no counterpart: the C# blob fields already are byte[].

using System;
using System.Collections.Generic;
using StdMsgs.Msg;

namespace SensorMsgs.Msg
{
    /// <summary><c>BatteryState.power_supply_status</c> values.</summary>
    public enum BatteryPowerSupplyStatus : byte
    {
        Unknown = 0,
        Charging = 1,
        Discharging = 2,
        NotCharging = 3,
        Full = 4,
    }

    /// <summary><c>BatteryState.power_supply_health</c> values.</summary>
    public enum BatteryPowerSupplyHealth : byte
    {
        Unknown = 0,
        Good = 1,
        Overheat = 2,
        Dead = 3,
        Overvoltage = 4,
        UnspecFailure = 5,
        Cold = 6,
        WatchdogTimerExpire = 7,
        SafetyTimerExpire = 8,
    }

    /// <summary><c>BatteryState.power_supply_technology</c> values.</summary>
    public enum BatteryPowerSupplyTechnology : byte
    {
        Unknown = 0,
        Nimh = 1,
        Lion = 2,
        Lipo = 3,
        Life = 4,
        Nicd = 5,
        Limn = 6,
        Ternary = 7,
        Vrla = 8,
    }

    public sealed partial class BatteryState
    {
        /// <summary>A battery state whose unmeasured quantities are NaN, as the message documents.</summary>
        public static BatteryState Create(
            Header? header = null,
            float voltage = 0.0f,
            float temperature = float.NaN,
            float current = float.NaN,
            float charge = float.NaN,
            float capacity = float.NaN,
            float designCapacity = float.NaN,
            float percentage = float.NaN,
            BatteryPowerSupplyStatus powerSupplyStatus = BatteryPowerSupplyStatus.Unknown,
            BatteryPowerSupplyHealth powerSupplyHealth = BatteryPowerSupplyHealth.Unknown,
            BatteryPowerSupplyTechnology powerSupplyTechnology = BatteryPowerSupplyTechnology.Unknown,
            bool present = true,
            float[]? cellVoltage = null,
            float[]? cellTemperature = null,
            string location = "",
            string serialNumber = "") =>
            new BatteryState
            {
                Header = header ?? new Header(),
                Voltage = voltage,
                Temperature = temperature,
                Current = current,
                Charge = charge,
                Capacity = capacity,
                DesignCapacity = designCapacity,
                Percentage = percentage,
                PowerSupplyStatus = (byte)powerSupplyStatus,
                PowerSupplyHealth = (byte)powerSupplyHealth,
                PowerSupplyTechnology = (byte)powerSupplyTechnology,
                Present = present,
                CellVoltage = cellVoltage ?? Array.Empty<float>(),
                CellTemperature = cellTemperature ?? Array.Empty<float>(),
                Location = location,
                SerialNumber = serialNumber,
            };
    }

    /// <summary><c>Range.radiation_type</c> values.</summary>
    public enum RangeRadiationType : byte
    {
        Ultrasound = 0,
        Infrared = 1,
    }

    public sealed partial class Range
    {
        public static Range Create(
            RangeRadiationType radiationType,
            Header? header = null,
            float fieldOfView = 0.0f,
            float minRange = 0.0f,
            float maxRange = 0.0f,
            float range = 0.0f,
            float variance = 0.0f) =>
            new Range
            {
                Header = header ?? new Header(),
                RadiationType = (byte)radiationType,
                FieldOfView = fieldOfView,
                MinRange = minRange,
                MaxRange = maxRange,
                Range_ = range,
                Variance = variance,
            };
    }

    /// <summary><c>NavSatFix.position_covariance_type</c> values.</summary>
    public enum NavSatFixCovarianceType : byte
    {
        Unknown = 0,
        Approximated = 1,
        DiagonalKnown = 2,
        Known = 3,
    }

    public sealed partial class NavSatFix
    {
        /// <summary>A fix; a <paramref name="positionCovariance"/> without 9 elements is replaced with zeros.</summary>
        public static NavSatFix Create(
            NavSatFixCovarianceType positionCovarianceType,
            Header? header = null,
            NavSatStatus? status = null,
            double latitude = 0.0,
            double longitude = 0.0,
            double altitude = double.NaN,
            double[]? positionCovariance = null) =>
            new NavSatFix
            {
                Header = header ?? new Header(),
                Status = status ?? new NavSatStatus(),
                Latitude = latitude,
                Longitude = longitude,
                Altitude = altitude,
                PositionCovariance = positionCovariance != null && positionCovariance.Length == 9
                    ? positionCovariance
                    : new double[9],
                PositionCovarianceType = (byte)positionCovarianceType,
            };
    }

    public sealed partial class NavSatStatus
    {
        public static sbyte StatusNoFix => STATUS_NO_FIX;
        public static sbyte StatusFix => STATUS_FIX;
        public static sbyte StatusSbasFix => STATUS_SBAS_FIX;
        public static sbyte StatusGbasFix => STATUS_GBAS_FIX;

        public static ushort ServiceGPS => SERVICE_GPS;
        public static ushort ServiceGLONASS => SERVICE_GLONASS;
        public static ushort ServiceCOMPASS => SERVICE_COMPASS;
        public static ushort ServiceGALILEO => SERVICE_GALILEO;
    }

    /// <summary><c>PointField.datatype</c> values (those swift-ros2 has).</summary>
    public enum PointFieldDataType : byte
    {
        Int8 = 1,
        UInt8 = 2,
        Int16 = 3,
        UInt16 = 4,
        Int32 = 5,
        UInt32 = 6,
        Float32 = 7,
        Float64 = 8,
    }

    public static class PointFieldDataTypeExtensions
    {
        /// <summary>The size of one element of the type in bytes.</summary>
        public static int ByteSize(this PointFieldDataType type)
        {
            switch (type)
            {
                case PointFieldDataType.Int8:
                case PointFieldDataType.UInt8:
                    return 1;
                case PointFieldDataType.Int16:
                case PointFieldDataType.UInt16:
                    return 2;
                case PointFieldDataType.Int32:
                case PointFieldDataType.UInt32:
                case PointFieldDataType.Float32:
                    return 4;
                case PointFieldDataType.Float64:
                    return 8;
                default:
                    throw new ArgumentOutOfRangeException(nameof(type));
            }
        }
    }

    public sealed partial class PointField
    {
        public static PointField Create(string name, uint offset, PointFieldDataType datatype, uint count = 1) =>
            new PointField { Name = name, Offset = offset, Datatype = (byte)datatype, Count = count };

        public static PointField X(uint offset = 0) => Create("x", offset, PointFieldDataType.Float32);

        public static PointField Y(uint offset = 4) => Create("y", offset, PointFieldDataType.Float32);

        public static PointField Z(uint offset = 8) => Create("z", offset, PointFieldDataType.Float32);

        public static PointField Rgb(uint offset = 12) => Create("rgb", offset, PointFieldDataType.UInt32);

        public static IReadOnlyList<PointField> XyzFields => new[] { X(), Y(), Z() };

        public static IReadOnlyList<PointField> XyzrgbFields => new[] { X(), Y(), Z(), Rgb() };
    }

    public sealed partial class RegionOfInterest
    {
        /// <summary>The region covering a whole <paramref name="width"/> x <paramref name="height"/> image.</summary>
        public static RegionOfInterest FullFrame(uint width, uint height) =>
            new RegionOfInterest { XOffset = 0, YOffset = 0, Height = height, Width = width, DoRectify = false };
    }
}
