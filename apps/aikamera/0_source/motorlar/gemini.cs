using System;
using System.Net;
using System.Net.Http;
using System.Net.Sockets;
using System.Security.Authentication;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;

namespace aikamera.motorlar
{
    /// <summary>
    /// Gemini Yapay Zeka servisi ile görsel ve prompt analizlerini yürüten API istemcisi.
    /// </summary>
    public static class GeminiService
    {
        private static readonly HttpClient _httpClient;

        static GeminiService()
        {
            var handler = new SocketsHttpHandler
            {
                UseProxy = false,
                PooledConnectionLifetime = TimeSpan.FromMinutes(15),
                ConnectTimeout = TimeSpan.FromSeconds(10),
                ConnectCallback = async (context, cancellationToken) =>
                {
                    IPAddress[] addresses;
                    try
                    {
                        addresses = await Dns.GetHostAddressesAsync(context.DnsEndPoint.Host, AddressFamily.InterNetwork, cancellationToken);
                    }
                    catch
                    {
                        addresses = await Dns.GetHostAddressesAsync(context.DnsEndPoint.Host, cancellationToken);
                    }

                    if (addresses.Length == 0)
                        throw new SocketException((int)SocketError.HostNotFound);

                    var socket = new Socket(AddressFamily.InterNetwork, SocketType.Stream, ProtocolType.Tcp)
                    {
                        NoDelay = true
                    };

                    try
                    {
                        await socket.ConnectAsync(addresses, context.DnsEndPoint.Port, cancellationToken);
                        return new NetworkStream(socket, ownsSocket: true);
                    }
                    catch
                    {
                        socket.Dispose();
                        throw;
                    }
                },
                SslOptions = new System.Net.Security.SslClientAuthenticationOptions
                {
                    RemoteCertificateValidationCallback = (sender, cert, chain, errors) => true,
                    EnabledSslProtocols = SslProtocols.Tls12 | SslProtocols.Tls13
                }
            };

            _httpClient = new HttpClient(handler)
            {
                Timeout = TimeSpan.FromSeconds(30),
                DefaultRequestVersion = HttpVersion.Version11,
                DefaultVersionPolicy = HttpVersionPolicy.RequestVersionOrLower
            };

            _httpClient.DefaultRequestHeaders.Clear();
            _httpClient.DefaultRequestHeaders.Add("User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/122.0.0.0 Safari/537.36");
        }

        private const string ApiEndpoint = "https://api.ardas.online/api/kamera/geminisorgula";

        /// <summary>
        /// Görsel bayt verisini ve kullanıcı promptunu Gemini API'sine gönderir ve metinsel yanıtı döner.
        /// </summary>
        public static async Task<string> GetGeminiDataAsync(byte[] imageData, string sorgu, CancellationToken cancellationToken = default)
        {
            if (imageData == null || imageData.Length == 0)
                return "Hata: Gönderilecek görsel verisi boş.";

            try
            {
                // 1. Güvenlik Başlıklarını Ekle (Lisans / Token)
                HttpClientSecurityHelper.AddSecurityHeaders(_httpClient, "12345");

                // 2. Çok parçalı form verisini hazırla (MultipartFormDataContent)
                using var formData = new MultipartFormDataContent();

                using var imageContent = new ByteArrayContent(imageData);
                imageContent.Headers.ContentType = new System.Net.Http.Headers.MediaTypeHeaderValue("image/jpeg");
                formData.Add(imageContent, "file", "kamera.jpg");

                formData.Add(new StringContent(sorgu ?? string.Empty), "prompt");

                // 3. API'ye asenkron istek gönder
                using var response = await _httpClient.PostAsync(ApiEndpoint, formData, cancellationToken);
                string jsonResponse = await response.Content.ReadAsStringAsync(cancellationToken);

                if (!response.IsSuccessStatusCode)
                {
                    return $"Sunucu Hatası ({response.StatusCode}): {jsonResponse}";
                }

                // 4. Gelen JSON'dan 'message' veya 'Message' alanını ayıkla
                using var doc = JsonDocument.Parse(jsonResponse);
                var root = doc.RootElement;

                if (root.TryGetProperty("message", out var msgProp) || root.TryGetProperty("Message", out msgProp))
                {
                    return msgProp.GetString() ?? "Cevap metni boş.";
                }

                return jsonResponse;
            }
            catch (OperationCanceledException)
            {
                return "İşlem iptal edildi veya zaman aşımına uğradı.";
            }
            catch (Exception ex)
            {
                return $"İstemci Hatası: {ex.Message}";
            }
        }
    }

    /// <summary>
    /// Geriye dönük uyumluluk için alias sınıfı.
    /// </summary>
    internal static class GeminiAlias
    {
        public static Task<string> GetGeminiDataAsync(byte[] imageData, string sorgu) =>
            GeminiService.GetGeminiDataAsync(imageData, sorgu);
    }
}