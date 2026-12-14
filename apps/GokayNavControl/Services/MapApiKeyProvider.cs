using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text;
using Microsoft.Maui.Storage;

namespace GokayNavControl.Services
{
    /// <summary>
    /// Google Maps API anahtarını güvenli şekilde yönetir.
    ///
    /// Öncelik sırası:
    ///   1. SecureStorage (platform güvenli deposu)
    ///   2. Windows üzerinde unpackaged WinUI durumunda DPAPI (%LocalAppData%\GOKAY\NavControl\map_api_key.dpapi)
    ///   3. GOOGLE_MAPS_API_KEY ortam değişkeni
    ///
    /// Güvenlik:
    ///   - Düz metin Preferences yedeği kaldırılmıştır; eski düz metin kayıt tespit edilirse otomatik temizlenir/taşınır.
    ///   - Anahtar hiçbir zaman konsola loglanmaz veya exception mesajlarına dahil edilmez.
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

#if WINDOWS
        private static string GetDpapiFilePath()
        {
            string localAppData = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
            return Path.Combine(localAppData, "GOKAY", "NavControl", "map_api_key.dpapi");
        }
#endif

        /// <summary>
        /// Geçerli anahtarı döndürür (önce SecureStorage / Windows DPAPI, sonra ortam değişkeni).
        /// Bulunamazsa veya geçersizse boş dize döner.
        /// </summary>
        public static async Task<string> GetApiKeyAsync()
        {
            if (!string.IsNullOrWhiteSpace(_cachedKey))
            {
                return _cachedKey;
            }

            // 1. SecureStorage üzerinden oku
            try
            {
                string? stored = await SecureStorage.Default.GetAsync(PrefKey);
                if (MapTelemetry.IsValidApiKeyFormat(stored))
                {
                    _cachedKey = stored!.Trim();
                    ScrubLegacyPlaintextPreference();
                    return _cachedKey;
                }
            }
            catch
            {
                // Unpackaged WinUI vb. ortamlarda SecureStorage başarısız olabilir; Windows DPAPI ile devam et
            }

#if WINDOWS
            // 2. Windows DPAPI dosyasından oku
            try
            {
                string? dpapiKey = ReadWindowsDpapiKey();
                if (MapTelemetry.IsValidApiKeyFormat(dpapiKey))
                {
                    _cachedKey = dpapiKey!.Trim();
                    ScrubLegacyPlaintextPreference();
                    return _cachedKey;
                }
            }
            catch { }
#endif

            // 3. Eski sürümden kalan düz metin Preferences kaydı varsa şifreli depoya taşı ve hemen sil
            string legacyPlain = TryConsumeLegacyPlaintextPreference();
            if (MapTelemetry.IsValidApiKeyFormat(legacyPlain))
            {
                await SaveApiKeyAsync(legacyPlain);
                return _cachedKey ?? legacyPlain;
            }

            // 4. Ortam değişkeninden oku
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
        /// Kullanıcının girdiği API anahtarını şifreli olarak kaydeder (veya null/boş ise temizler).
        /// Düz metin Preferences'a kesinlikle yazmaz.
        /// </summary>
        public static async Task<bool> SaveApiKeyAsync(string? apiKey)
        {
            string clean = apiKey?.Trim() ?? string.Empty;
            ScrubLegacyPlaintextPreference();

            if (string.IsNullOrEmpty(clean))
            {
                _cachedKey = null;
                try { SecureStorage.Default.Remove(PrefKey); } catch { }
#if WINDOWS
                DeleteWindowsDpapiKey();
#endif
                return true;
            }

            if (!MapTelemetry.IsValidApiKeyFormat(clean))
            {
                return false;
            }

            bool saved = false;
            try
            {
                await SecureStorage.Default.SetAsync(PrefKey, clean);
                saved = true;
            }
            catch
            {
#if WINDOWS
                saved = WriteWindowsDpapiKey(clean);
#endif
            }

            if (saved)
            {
                _cachedKey = clean;
            }

            return saved;
        }

        private static void ScrubLegacyPlaintextPreference()
        {
            try
            {
                if (Preferences.Default.ContainsKey(PrefKey))
                {
                    Preferences.Default.Remove(PrefKey);
                }
            }
            catch { }
        }

        private static string TryConsumeLegacyPlaintextPreference()
        {
            try
            {
                if (!Preferences.Default.ContainsKey(PrefKey)) return string.Empty;
                string legacy = Preferences.Default.Get(PrefKey, string.Empty);
                Preferences.Default.Remove(PrefKey);
                return legacy?.Trim() ?? string.Empty;
            }
            catch
            {
                return string.Empty;
            }
        }

#if WINDOWS
        private const int CryptProtectUiForbidden = 0x1;

        [StructLayout(LayoutKind.Sequential)]
        private struct DataBlob
        {
            public int cbData;
            public IntPtr pbData;
        }

        [DllImport("crypt32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool CryptProtectData(
            ref DataBlob pDataIn,
            string? szDataDescr,
            IntPtr pOptionalEntropy,
            IntPtr pvReserved,
            IntPtr pPromptStruct,
            int dwFlags,
            out DataBlob pDataOut);

        [DllImport("crypt32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool CryptUnprotectData(
            ref DataBlob pDataIn,
            IntPtr ppszDataDescr,
            IntPtr pOptionalEntropy,
            IntPtr pvReserved,
            IntPtr pPromptStruct,
            int dwFlags,
            out DataBlob pDataOut);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern IntPtr LocalFree(IntPtr hMem);

        private static bool WriteWindowsDpapiKey(string plainText)
        {
            byte[] plainBytes = Encoding.UTF8.GetBytes(plainText);
            IntPtr inPtr = IntPtr.Zero;
            DataBlob outBlob = default;

            try
            {
                inPtr = Marshal.AllocHGlobal(plainBytes.Length);
                Marshal.Copy(plainBytes, 0, inPtr, plainBytes.Length);

                var inBlob = new DataBlob
                {
                    cbData = plainBytes.Length,
                    pbData = inPtr
                };

                if (!CryptProtectData(
                    ref inBlob,
                    "GokayNavControl.MapApiKey",
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    CryptProtectUiForbidden,
                    out outBlob))
                {
                    return false;
                }

                byte[] protectedBytes = new byte[outBlob.cbData];
                Marshal.Copy(outBlob.pbData, protectedBytes, 0, outBlob.cbData);

                string path = GetDpapiFilePath();
                string? dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir))
                {
                    Directory.CreateDirectory(dir);
                }

                File.WriteAllBytes(path, protectedBytes);
                return true;
            }
            catch
            {
                return false;
            }
            finally
            {
                CryptographicOperations.ZeroMemory(plainBytes);
                if (inPtr != IntPtr.Zero) Marshal.FreeHGlobal(inPtr);
                if (outBlob.pbData != IntPtr.Zero) LocalFree(outBlob.pbData);
            }
        }

        private static string? ReadWindowsDpapiKey()
        {
            string path = GetDpapiFilePath();
            if (!File.Exists(path)) return null;

            byte[] protectedBytes = File.ReadAllBytes(path);
            if (protectedBytes.Length == 0) return null;

            IntPtr inPtr = IntPtr.Zero;
            DataBlob outBlob = default;

            try
            {
                inPtr = Marshal.AllocHGlobal(protectedBytes.Length);
                Marshal.Copy(protectedBytes, 0, inPtr, protectedBytes.Length);

                var inBlob = new DataBlob
                {
                    cbData = protectedBytes.Length,
                    pbData = inPtr
                };

                if (!CryptUnprotectData(
                    ref inBlob,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    CryptProtectUiForbidden,
                    out outBlob))
                {
                    return null;
                }

                byte[] plainBytes = new byte[outBlob.cbData];
                try
                {
                    Marshal.Copy(outBlob.pbData, plainBytes, 0, outBlob.cbData);
                    return Encoding.UTF8.GetString(plainBytes);
                }
                finally
                {
                    CryptographicOperations.ZeroMemory(plainBytes);
                }
            }
            catch
            {
                return null;
            }
            finally
            {
                if (inPtr != IntPtr.Zero) Marshal.FreeHGlobal(inPtr);
                if (outBlob.pbData != IntPtr.Zero) LocalFree(outBlob.pbData);
            }
        }

        private static void DeleteWindowsDpapiKey()
        {
            try
            {
                string path = GetDpapiFilePath();
                if (File.Exists(path))
                {
                    File.Delete(path);
                }
            }
            catch { }
        }
#endif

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
