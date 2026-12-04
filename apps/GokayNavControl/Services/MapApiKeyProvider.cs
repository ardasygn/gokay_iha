using Microsoft.Maui.Storage;

namespace GokayNavControl.Services
{
    /// <summary>
    /// Google Maps API anahtarını güvenli şekilde yönetir.
    ///
    /// Öncelik sırası:
    ///   1. Kullanıcının Harita ayarlarından kaydettiği anahtar (SecureStorage / Preferences)
    ///   2. GOOGLE_MAPS_API_KEY ortam değişkeni
    ///
    /// Güvenlik:
    ///   - Anahtar hiçbir zaman konsola loglanmaz.
    ///   - Hata ve exception mesajlarına dahil edilmez.
    ///   - Maskelenmiş gösterim (örn. AIzaSy...x8Q) yalnızca ayar arayüzünde kullanıcıya teyit için sunulur.
    /// </summary>
    public static class MapApiKeyProvider
    {
        public const string EnvVarName = "GOOGLE_MAPS_API_KEY";
        public const string EnvMapIdName = "GOOGLE_MAPS_MAP_ID";

        private const string PrefKey = "gokay_google_maps_api_key";
        private const string PrefMapId = "gokay_google_maps_map_id";
        private const string PrefHostedUrl = "gokay_google_maps_hosted_url";

        private static string? _cachedKey;
        private static string? _cachedMapId;
        private static string? _cachedHostedUrl;

        /// <summary>
        /// Geçerli anahtarı döndürür (önce yerel ayar, sonra ortam değişkeni).
        /// Bulunamazsa veya geçersizse boş dize döner.
        /// </summary>
        public static async Task<string> GetApiKeyAsync()
        {
            if (!string.IsNullOrWhiteSpace(_cachedKey))
            {
                return _cachedKey;
            }

            // 1. Kullanıcı tercihlerinden oku
            try
            {
                string? stored = await SecureStorage.Default.GetAsync(PrefKey);
                if (MapTelemetry.IsValidApiKeyFormat(stored))
                {
                    _cachedKey = stored!.Trim();
                    return _cachedKey;
                }
            }
            catch
            {
                // SecureStorage bazı platformlarda veya masaüstü emülasyonunda kullanılamayabilir; Preferences'a geri çekil
                string stored = Preferences.Default.Get(PrefKey, string.Empty);
                if (MapTelemetry.IsValidApiKeyFormat(stored))
                {
                    _cachedKey = stored.Trim();
                    return _cachedKey;
                }
            }

            // 2. Ortam değişkeninden oku
            try
            {
                string? env = Environment.GetEnvironmentVariable(EnvVarName);
                if (MapTelemetry.IsValidApiKeyFormat(env))
                {
                    _cachedKey = env!.Trim();
                    return _cachedKey;
                }
            }
            catch { }

            return string.Empty;
        }

        /// <summary>
        /// Kullanıcının girdiği API anahtarını kaydeder (veya null/boş ise temizler).
        /// </summary>
        public static async Task<bool> SaveApiKeyAsync(string? apiKey)
        {
            string clean = apiKey?.Trim() ?? string.Empty;

            if (string.IsNullOrEmpty(clean))
            {
                _cachedKey = null;
                try { SecureStorage.Default.Remove(PrefKey); } catch { }
                Preferences.Default.Remove(PrefKey);
                return true;
            }

            if (!MapTelemetry.IsValidApiKeyFormat(clean))
            {
                return false;
            }

            _cachedKey = clean;
            try
            {
                await SecureStorage.Default.SetAsync(PrefKey, clean);
            }
            catch
            {
                Preferences.Default.Set(PrefKey, clean);
            }

            return true;
        }

        public static string GetMapId()
        {
            if (!string.IsNullOrWhiteSpace(_cachedMapId)) return _cachedMapId;

            string stored = Preferences.Default.Get(PrefMapId, string.Empty);
            if (MapTelemetry.IsValidMapId(stored))
            {
                _cachedMapId = stored.Trim();
                return _cachedMapId;
            }

            string? env = Environment.GetEnvironmentVariable(EnvMapIdName);
            if (MapTelemetry.IsValidMapId(env))
            {
                _cachedMapId = env!.Trim();
                return _cachedMapId;
            }

            return MapTelemetry.DefaultMapId;
        }

        public static void SaveMapId(string? mapId)
        {
            string clean = mapId?.Trim() ?? string.Empty;
            if (string.IsNullOrEmpty(clean) || !MapTelemetry.IsValidMapId(clean))
            {
                _cachedMapId = null;
                Preferences.Default.Remove(PrefMapId);
            }
            else
            {
                _cachedMapId = clean;
                Preferences.Default.Set(PrefMapId, clean);
            }
        }

        /// <summary>
        /// Kurumsal ortamlarda HTTP Referrer kısıtlamalı anahtarlar için HTTPS üzerinde barındırılan harita sayfası URL'si (isteğe bağlı).
        /// </summary>
        public static string GetHostedUrl()
        {
            if (!string.IsNullOrWhiteSpace(_cachedHostedUrl)) return _cachedHostedUrl;
            string stored = Preferences.Default.Get(PrefHostedUrl, string.Empty);
            if (MapTelemetry.IsValidHostedPageUrl(stored))
            {
                _cachedHostedUrl = stored.Trim();
                return _cachedHostedUrl;
            }
            return string.Empty;
        }

        public static void SaveHostedUrl(string? url)
        {
            string clean = url?.Trim() ?? string.Empty;
            if (string.IsNullOrEmpty(clean) || !MapTelemetry.IsValidHostedPageUrl(clean))
            {
                _cachedHostedUrl = null;
                Preferences.Default.Remove(PrefHostedUrl);
            }
            else
            {
                _cachedHostedUrl = clean;
                Preferences.Default.Set(PrefHostedUrl, clean);
            }
        }

        /// <summary>
        /// Arayüzde güvenli gösterim için anahtarı maskeler (örn: AIzaSyB...7xQ).
        /// </summary>
        public static string MaskApiKey(string? key)
        {
            if (string.IsNullOrWhiteSpace(key) || key.Length < 10) return string.Empty;
            return $"{key[..6]}...{key[^4..]}";
        }
    }
}
