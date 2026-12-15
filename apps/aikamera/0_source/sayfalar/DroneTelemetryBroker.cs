using System;
using System.Text.RegularExpressions;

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
        DateTime TimestampUtc,
        int SatellitesVisible = 0,
        byte GpsFixType = 0,
        double? LidarDistanceM = null,
        string ActiveModule = "NONE",
        string ControlAuthority = "AUTO_NAV",
        int OverrideResumeMs = 0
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

        /// <summary>
        /// GLOBAL_POSITION_INT.hdg == 65535 (ushort.MaxValue) bilinmeyen yön değerini korur;
        /// 655.4 dereceye sıçramayı önler.
        /// </summary>
        public static double GuardHeading(ushort rawHeadingCdeg, double fallbackHeadingDeg = 0.0)
        {
            if (rawHeadingCdeg == ushort.MaxValue || rawHeadingCdeg > 36000)
            {
                return fallbackHeadingDeg;
            }
            return rawHeadingCdeg / 100.0;
        }

        public static bool TryParseActiveModuleFromNamedValue(string? name, int value, out string activeModule)
        {
            activeModule = "NONE";
            if (string.IsNullOrWhiteSpace(name)) return false;

            string key = name.TrimEnd('\0', ' ').Trim().ToUpperInvariant();
            if (key != "MODULE_MODE" && key != "ACTIVE_MOD" && key != "ACTIVE_MODE")
            {
                return false;
            }

            activeModule = value switch
            {
                1 => "MODE1",
                2 => "MODE2",
                3 => "MODE3",
                _ => "NONE"
            };
            return true;
        }

        public static bool TryParseActiveModuleFromStatusText(string? statusText, out string activeModule)
        {
            activeModule = "NONE";
            if (string.IsNullOrWhiteSpace(statusText)) return false;

            string upper = statusText.TrimEnd('\0', ' ').Trim().ToUpperInvariant();

            if (Regex.IsMatch(upper, @"\bMODE[_\s]?3\b"))
            {
                activeModule = "MODE3";
                return true;
            }
            if (Regex.IsMatch(upper, @"\bMODE[_\s]?2\b"))
            {
                activeModule = "MODE2";
                return true;
            }
            if (Regex.IsMatch(upper, @"\bMODE[_\s]?1\b"))
            {
                activeModule = "MODE1";
                return true;
            }

            if (upper == "NONE" ||
                Regex.IsMatch(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL)\b\s*[:=\s]\s*(NONE|0|OFF|IDLE|YOK)\b") ||
                Regex.IsMatch(upper, @"\bMODE\b\s*[:=]\s*(NONE|0|OFF|IDLE|YOK)\b"))
            {
                activeModule = "NONE";
                return true;
            }

            // Sayısal atama formatı: MODULE_MODE=1 / ACTIVE_MOD:2 / MODE=1
            var numMatch = Regex.Match(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL|MODE)\b\s*[:=]\s*([0-3])\b");
            if (numMatch.Success && int.TryParse(numMatch.Groups[2].Value, out int num))
            {
                activeModule = num switch
                {
                    1 => "MODE1",
                    2 => "MODE2",
                    3 => "MODE3",
                    _ => "NONE"
                };
                return true;
            }

            return false;
        }

        public static bool TryParseControlAuthorityFromStatusText(
            string? statusText,
            out string authority,
            out int resumeMs)
        {
            authority = "AUTO_NAV";
            resumeMs = 0;
            if (string.IsNullOrWhiteSpace(statusText)) return false;

            string upper = statusText.TrimEnd('\0', ' ').Trim().ToUpperInvariant();
            var match = Regex.Match(
                upper,
                @"\bCTRL\s*[:=]\s*(AUTO_NAV|EXT_YKI|MANUAL|COLLISION|FAILSAFE)\b");
            if (!match.Success) return false;

            authority = match.Groups[1].Value;
            var resMatch = Regex.Match(upper, @"\bRESUME_MS\s*[:=]\s*(\d+)\b");
            if (resMatch.Success && int.TryParse(resMatch.Groups[1].Value, out int parsedMs))
            {
                resumeMs = Math.Max(0, parsedMs);
            }
            return true;
        }
    }
}
