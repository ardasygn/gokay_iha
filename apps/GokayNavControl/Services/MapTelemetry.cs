using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;

namespace GokayNavControl.Services
{
    /// <summary>
    /// Harita sayfası için saf (UI bağımsız) yardımcılar:
    /// GPS doğrulama, heading normalizasyonu ve WebView'a gönderilecek güvenli JavaScript çağrılarının üretimi.
    ///
    /// Güvenlik notları:
    ///  - Tüm veriler JSON olarak (System.Text.Json → her zaman InvariantCulture sayı biçimi) serileştirilir,
    ///    ardından Base64'e çevrilir. Base64 alfabesi [A-Za-z0-9+/=] JavaScript string literalinde hiçbir
    ///    kaçış gerektirmez; böylece ağdan gelen metinler (örn. uçuş modu) script enjeksiyonuna yol açamaz.
    ///  - Çağrılan JS fonksiyon adları sabittir, dışarıdan alınmaz.
    /// </summary>
    public static class MapTelemetry
    {
        public const string DefaultMapId = "DEMO_MAP_ID";

        private static readonly Regex ApiKeyPattern = new("^[A-Za-z0-9_\\-]{20,128}$", RegexOptions.CultureInvariant);
        private static readonly Regex MapIdPattern = new("^[A-Za-z0-9_\\-]{1,64}$", RegexOptions.CultureInvariant);
        private static readonly HashSet<string> MapTypes = new(StringComparer.Ordinal) { "roadmap", "satellite", "hybrid", "terrain" };

        // ---------------------------------------------------------------- Doğrulama

        /// <summary>
        /// Koordinat haritaya gönderilebilir mi? (NaN/∞, aralık dışı ve 0,0 "fix yok" değerleri reddedilir.)
        /// </summary>
        public static bool IsValidCoordinate(double lat, double lon)
        {
            if (!double.IsFinite(lat) || !double.IsFinite(lon)) return false;
            if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
            // MAVLink'te GPS kilidi yokken 0,0 gönderilir (Null Island).
            if (Math.Abs(lat) < 1e-7 && Math.Abs(lon) < 1e-7) return false;
            return true;
        }

        /// <summary>
        /// Fix canlı ve geçerli mi? Bağlantı yoksa veya fix bayatsa false.
        /// </summary>
        public static bool IsFixUsable(GpsFix? fix, bool isConnected, DateTime nowUtc, TimeSpan maxAge)
        {
            if (!isConnected || fix is not { } f) return false;
            if (!IsValidCoordinate(f.Latitude, f.Longitude)) return false;
            TimeSpan age = nowUtc - f.ReceivedUtc;
            return age >= TimeSpan.Zero - TimeSpan.FromSeconds(1) && age <= maxAge;
        }

        /// <summary>Heading'i [0,360) aralığına getirir; geçersizse null.</summary>
        public static double? NormalizeHeading(double deg)
        {
            if (!double.IsFinite(deg)) return null;
            // GLOBAL_POSITION_INT'te 655.35 (UINT16_MAX/100) "bilinmiyor" anlamına gelir.
            if (deg < -360.0 || deg > 360.0) return null;
            double h = deg % 360.0;
            if (h < 0) h += 360.0;
            return h;
        }

        public static bool IsValidApiKeyFormat(string? key) =>
            !string.IsNullOrWhiteSpace(key) && ApiKeyPattern.IsMatch(key.Trim());

        public static bool IsValidMapId(string? mapId) =>
            !string.IsNullOrWhiteSpace(mapId) && MapIdPattern.IsMatch(mapId.Trim());

        public static bool IsValidHostedPageUrl(string? url) =>
            !string.IsNullOrWhiteSpace(url)
            && Uri.TryCreate(url.Trim(), UriKind.Absolute, out Uri? u)
            && u.Scheme == Uri.UriSchemeHttps
            && string.IsNullOrEmpty(u.UserInfo);

        // ---------------------------------------------------------------- JS çağrıları

        /// <summary>
        /// Harita başlatma çağrısı. API anahtarı yoksa veya offlineMode true ise çevrimdışı taktik ızgara haritasını başlatır.
        /// Anahtar yalnızca bu çağrının içinde (Base64) bulunur; loglanmamalıdır.
        /// </summary>
        public static string BuildInitScript(string? apiKey, string? mapId, bool forceOffline = false)
        {
            string validKey = (!forceOffline && IsValidApiKeyFormat(apiKey)) ? apiKey!.Trim() : string.Empty;
            string id = IsValidMapId(mapId) ? mapId!.Trim() : DefaultMapId;

            string json = WriteJson(w =>
            {
                w.WriteString("key", validKey);
                w.WriteString("mapId", id);
                w.WriteBoolean("offline", forceOffline || string.IsNullOrEmpty(validKey));
                w.WriteString("language", "tr");
                w.WriteString("region", "TR");
            });
            return Call("init", json);
        }

        public static string BuildSetOfflineModeScript(bool offline) =>
            $"(window.gokayMap && window.gokayMap.setOfflineMode ? window.gokayMap.setOfflineMode({(offline ? "true" : "false")}) : -1)";

        /// <summary>
        /// Canlı güncelleme çağrısı. <paramref name="position"/> null ise yalnızca iz gönderilir (marker güncellenmez).
        /// </summary>
        public static string BuildUpdateScript(
            MapPositionSnapshot? position,
            IReadOnlyList<TrackPoint> trackPoints,
            bool fullTrack)
        {
            string json = WriteJson(w =>
            {
                if (position is { } p)
                {
                    if (!IsValidCoordinate(p.Latitude, p.Longitude))
                        throw new ArgumentException("Geçersiz koordinat haritaya gönderilemez.", nameof(position));

                    w.WriteStartObject("pos");
                    w.WriteNumber("lat", Math.Round(p.Latitude, 7));
                    w.WriteNumber("lon", Math.Round(p.Longitude, 7));
                    if (NormalizeHeading(p.HeadingDeg) is double h) w.WriteNumber("hdg", Math.Round(h, 1));
                    w.WriteNumber("alt", SafeRound(p.AltitudeM, 1));
                    w.WriteNumber("spd", SafeRound(p.GroundSpeedMps, 1));
                    w.WriteNumber("bat", Math.Clamp(p.BatteryPercent, 0, 100));
                    w.WriteString("mode", Truncate(p.FlightMode, 32));
                    w.WriteEndObject();
                }

                w.WriteBoolean("full", fullTrack);
                w.WriteStartArray("track");
                foreach (TrackPoint tp in trackPoints)
                {
                    if (!IsValidCoordinate(tp.Latitude, tp.Longitude)) continue;
                    w.WriteStartArray();
                    w.WriteNumberValue(Math.Round(tp.Latitude, 7));
                    w.WriteNumberValue(Math.Round(tp.Longitude, 7));
                    w.WriteEndArray();
                }
                w.WriteEndArray();
            });
            return Call("update", json);
        }

        public static string BuildSetFollowScript(bool follow) =>
            $"(window.gokayMap ? window.gokayMap.setFollow({(follow ? "true" : "false")}) : -1)";

        public static string BuildSetMapTypeScript(string mapType)
        {
            if (!MapTypes.Contains(mapType)) throw new ArgumentException("Bilinmeyen harita tipi.", nameof(mapType));
            return $"(window.gokayMap ? window.gokayMap.setMapType('{mapType}') : -1)";
        }

        public const string StateScript = "(window.gokayMap ? window.gokayMap.state() : -1)";

        // ---------------------------------------------------------------- Durum kodu

        /// <summary>JS tarafından dönen durum bit maskesini çözer (WebView sonucu tırnaklı gelebilir).</summary>
        public static MapJsState ParseState(string? raw)
        {
            if (string.IsNullOrWhiteSpace(raw)) return MapJsState.Unknown;
            string s = raw.Trim().Trim('"', '\'');
            if (!int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v) || v < 0)
                return MapJsState.Unknown;
            return new MapJsState(
                IsKnown: true,
                Ready: (v & 1) != 0,
                Follow: (v & 2) != 0,
                AuthError: (v & 4) != 0,
                LoadError: (v & 8) != 0,
                Loading: (v & 16) != 0,
                OfflineMode: (v & 32) != 0);
        }

        // ---------------------------------------------------------------- Yardımcılar

        private static string Call(string fn, string json)
        {
            string b64 = Convert.ToBase64String(Encoding.UTF8.GetBytes(json));
            return $"(window.gokayMap ? window.gokayMap.{fn}('{b64}') : -1)";
        }

        private static string WriteJson(Action<Utf8JsonWriter> body)
        {
            using var ms = new MemoryStream();
            using (var w = new Utf8JsonWriter(ms))
            {
                w.WriteStartObject();
                body(w);
                w.WriteEndObject();
            }
            return Encoding.UTF8.GetString(ms.ToArray());
        }

        private static double SafeRound(double v, int digits) => double.IsFinite(v) ? Math.Round(v, digits) : 0.0;

        private static string Truncate(string? s, int max)
        {
            if (string.IsNullOrEmpty(s)) return "";
            return s.Length <= max ? s : s[..max];
        }
    }

    /// <summary>Marker ve bilgi penceresi için tek seferlik telemetri görüntüsü.</summary>
    public readonly record struct MapPositionSnapshot(
        double Latitude,
        double Longitude,
        double HeadingDeg,
        double AltitudeM,
        double GroundSpeedMps,
        int BatteryPercent,
        string FlightMode);

    public readonly record struct MapJsState(bool IsKnown, bool Ready, bool Follow, bool AuthError, bool LoadError, bool Loading, bool OfflineMode)
    {
        public static MapJsState Unknown => default;
    }
}
