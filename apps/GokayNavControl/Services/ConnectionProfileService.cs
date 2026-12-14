using Microsoft.Maui.Storage;

namespace GokayNavControl.Services
{
    public sealed record ConnectionProfile(
        string Id,
        string DisplayName,
        string Host,
        int MavlinkPort,
        int RfPort,
        string VideoUrl);

    /// <summary>
    /// Saha LAN, VDS ve SITL ağ profillerini tek merkezden yönetir ve
    /// gizli olmayan uç nokta seçimlerini Preferences üzerinde kalıcı hale getirir.
    /// </summary>
    public sealed class ConnectionProfileService
    {
        public static ConnectionProfileService Instance { get; } = new();

        public const string ProfileSahaLan = "saha_lan";
        public const string ProfileVds = "vds";
        public const string ProfileSitl = "sitl";
        public const string ProfileCustom = "custom";

        private const string PrefProfileId = "gokay_conn_profile_id";
        private const string PrefHost = "gokay_conn_host";
        private const string PrefMavlinkPort = "gokay_conn_mavlink_port";
        private const string PrefRfPort = "gokay_conn_rf_port";
        private const string PrefVideoUrl = "gokay_conn_video_url";

        public static IReadOnlyList<ConnectionProfile> BuiltInProfiles { get; } = new[]
        {
            new ConnectionProfile(
                Id: ProfileSahaLan,
                DisplayName: "Saha LAN",
                Host: "192.168.1.221",
                MavlinkPort: 14550,
                RfPort: 14555,
                VideoUrl: "http://192.168.1.221:8888/live/kamera/index.m3u8"),
            new ConnectionProfile(
                Id: ProfileVds,
                DisplayName: "VDS",
                Host: "dronekontrol.ardas.online",
                MavlinkPort: 14550,
                RfPort: 14555,
                VideoUrl: "https://kamera.ardas.online:8888/live/kamera/index.m3u8"),
            new ConnectionProfile(
                Id: ProfileSitl,
                DisplayName: "SITL",
                Host: "127.0.0.1",
                MavlinkPort: 14550,
                RfPort: 14555,
                VideoUrl: "http://127.0.0.1:8888/live/kamera/index.m3u8")
        };

        public string ActiveProfileId { get; private set; }
        public string Host { get; private set; }
        public int MavlinkPort { get; private set; }
        public int RfPort { get; private set; }
        public string VideoUrl { get; private set; }

        public event Action? ProfileChanged;

        private ConnectionProfileService()
        {
            var defaultProfile = GetBuiltInProfile(ProfileVds)!;

            string savedId = Preferences.Default.Get(PrefProfileId, ProfileVds);
            var matched = GetBuiltInProfile(savedId);

            if (matched != null)
            {
                ActiveProfileId = matched.Id;
                Host = Preferences.Default.Get(PrefHost, matched.Host);
                MavlinkPort = ValidatePort(Preferences.Default.Get(PrefMavlinkPort, matched.MavlinkPort), matched.MavlinkPort);
                RfPort = ValidatePort(Preferences.Default.Get(PrefRfPort, matched.RfPort), matched.RfPort);
                VideoUrl = Preferences.Default.Get(PrefVideoUrl, matched.VideoUrl);
            }
            else
            {
                ActiveProfileId = string.IsNullOrWhiteSpace(savedId) ? ProfileVds : savedId;
                Host = Preferences.Default.Get(PrefHost, defaultProfile.Host);
                MavlinkPort = ValidatePort(Preferences.Default.Get(PrefMavlinkPort, defaultProfile.MavlinkPort), defaultProfile.MavlinkPort);
                RfPort = ValidatePort(Preferences.Default.Get(PrefRfPort, defaultProfile.RfPort), defaultProfile.RfPort);
                VideoUrl = Preferences.Default.Get(PrefVideoUrl, defaultProfile.VideoUrl);
            }
        }

        public static ConnectionProfile? GetBuiltInProfile(string? id)
        {
            if (string.IsNullOrWhiteSpace(id)) return null;
            return BuiltInProfiles.FirstOrDefault(p => string.Equals(p.Id, id.Trim(), StringComparison.OrdinalIgnoreCase));
        }

        public ConnectionProfile SelectProfile(string profileId)
        {
            var profile = GetBuiltInProfile(profileId)
                ?? throw new ArgumentException($"Bilinmeyen profil: {profileId}", nameof(profileId));

            ActiveProfileId = profile.Id;
            Host = profile.Host;
            MavlinkPort = profile.MavlinkPort;
            RfPort = profile.RfPort;
            VideoUrl = profile.VideoUrl;

            PersistAndNotify();
            return profile;
        }

        public void SaveCustomEndpoints(string host, int mavlinkPort, int rfPort, string videoUrl)
        {
            string cleanHost = string.IsNullOrWhiteSpace(host) ? "127.0.0.1" : host.Trim();
            int validMavPort = ValidatePort(mavlinkPort, 14550);
            int validRfPort = ValidatePort(rfPort, 14555);
            string cleanVideo = videoUrl?.Trim() ?? string.Empty;

            var matched = BuiltInProfiles.FirstOrDefault(p =>
                string.Equals(p.Host, cleanHost, StringComparison.OrdinalIgnoreCase)
                && p.MavlinkPort == validMavPort
                && p.RfPort == validRfPort
                && string.Equals(p.VideoUrl, cleanVideo, StringComparison.OrdinalIgnoreCase));

            ActiveProfileId = matched?.Id ?? ProfileCustom;
            Host = cleanHost;
            MavlinkPort = validMavPort;
            RfPort = validRfPort;
            VideoUrl = cleanVideo;

            PersistAndNotify();
        }

        public void UpdateVideoUrl(string videoUrl)
        {
            SaveCustomEndpoints(Host, MavlinkPort, RfPort, videoUrl);
        }

        private void PersistAndNotify()
        {
            try
            {
                Preferences.Default.Set(PrefProfileId, ActiveProfileId);
                Preferences.Default.Set(PrefHost, Host);
                Preferences.Default.Set(PrefMavlinkPort, MavlinkPort);
                Preferences.Default.Set(PrefRfPort, RfPort);
                Preferences.Default.Set(PrefVideoUrl, VideoUrl);
            }
            catch { }

            ProfileChanged?.Invoke();
        }

        private static int ValidatePort(int port, int fallback) =>
            port >= 1 && port <= 65535 ? port : fallback;
    }
}
