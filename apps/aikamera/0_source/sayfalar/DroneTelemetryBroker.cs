using System;

namespace sayfalar
{
    public readonly record struct DroneGpsTelemetry(
        double Latitude,
        double Longitude,
        double AltitudeM,
        double HeadingDeg,
        double SpeedMps,
        int BatteryPercent,
        string FlightMode,
        DateTime TimestampUtc
    );

    public static class DroneTelemetryBroker
    {
        public static DroneGpsTelemetry? Latest { get; private set; }
        public static event Action<DroneGpsTelemetry>? TelemetryUpdated;

        public static void Publish(DroneGpsTelemetry telemetry)
        {
            Latest = telemetry;
            TelemetryUpdated?.Invoke(telemetry);
        }
    }
}
