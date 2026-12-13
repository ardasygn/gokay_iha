using System;
using System.Collections.Generic;
using System.Linq;

namespace aikamera.motorlar
{
    public enum ConnectionProfileKind
    {
        SahaLan = 0,
        Vds = 1,
        Sitl = 2
    }

    public sealed record ConnectionProfile(
        ConnectionProfileKind Kind,
        string DisplayName,
        string Host,
        int MavlinkPort,
        int RfPort,
        string VideoUrl
    )
    {
        public string RfHostPort => $"{Host}:{RfPort}";
        public override string ToString() => DisplayName;
    }

    /// <summary>
    /// DroneControlWindow, rfcontroller, KameraPage ve DroneMap arasında
    /// MAVLink (14550), RF (14555) ve Video akış uç noktalarını senkronize tutan birleşik ağ profili yöneticisi.
    /// </summary>
    public static class ConnectionProfileManager
    {
        private static readonly object _syncLock = new();

        public static IReadOnlyList<ConnectionProfile> Profiles { get; } = new List<ConnectionProfile>
        {
            new(
                ConnectionProfileKind.SahaLan,
                "Saha LAN",
                "192.168.1.221",
                14550,
                14555,
                "http://192.168.1.221:8888/live/kamera/index.m3u8"),
            new(
                ConnectionProfileKind.Vds,
                "VDS",
                "dronekontrol.ardas.online",
                14550,
                14555,
                "https://kamera.ardas.online:8888/live/kamera/index.m3u8"),
            new(
                ConnectionProfileKind.Sitl,
                "SITL",
                "127.0.0.1",
                14550,
                14555,
                "http://127.0.0.1:8888/live/kamera/index.m3u8")
        };

        private static ConnectionProfile _activeProfile = Profiles[1]; // Varsayılan: VDS

        public static ConnectionProfile ActiveProfile
        {
            get
            {
                lock (_syncLock)
                {
                    return _activeProfile;
                }
            }
        }

        public static event Action<ConnectionProfile>? ActiveProfileChanged;

        public static void SelectProfile(ConnectionProfileKind kind)
        {
            ConnectionProfile? target = Profiles.FirstOrDefault(p => p.Kind == kind);
            if (target == null) return;

            bool changed;
            lock (_syncLock)
            {
                changed = _activeProfile.Kind != target.Kind;
                _activeProfile = target;
            }

            if (changed)
            {
                ActiveProfileChanged?.Invoke(target);
            }
        }

        public static void SelectProfileByName(string? displayName)
        {
            if (string.IsNullOrWhiteSpace(displayName)) return;
            var match = Profiles.FirstOrDefault(p =>
                string.Equals(p.DisplayName, displayName.Trim(), StringComparison.OrdinalIgnoreCase));
            if (match != null)
            {
                SelectProfile(match.Kind);
            }
        }
    }
}
