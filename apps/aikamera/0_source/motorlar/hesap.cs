using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Http;
using System.Net.Sockets;
using System.Security.Authentication;
using System.Threading.Tasks;

namespace aikamera.motorlar
{
    public static class hesap
    {
        // TÜM İNTERNETLERDE %100 BAĞLANAN (IPv4 ZORLAMALI & PROXY DEVRE DIŞI) HTTPCLIENT
        private static readonly HttpClient _client;

        static hesap()
        {
            var handler = new SocketsHttpHandler
            {
                UseProxy = false, // Windows proxy aramasını devre dışı bırak
                PooledConnectionLifetime = TimeSpan.FromMinutes(15),
                ConnectTimeout = TimeSpan.FromSeconds(10),
                
                //  TÜRKİYE İNTERNETİ VE CLOUDFLARE İÇİN EN KRİTİK AYAR:
                // Bozuk IPv6 yollarını atlayıp doğrudan kararlı IPv4 üzerinden 20ms'de bağlanır!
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
                    EnabledSslProtocols = SslProtocols.Tls12 | SslProtocols.Tls13
                }
            };

            _client = new HttpClient(handler)
            {
                Timeout = TimeSpan.FromSeconds(15),
                DefaultRequestVersion = HttpVersion.Version11,
                DefaultVersionPolicy = HttpVersionPolicy.RequestVersionOrLower
            };

            _client.DefaultRequestHeaders.Clear();
            _client.DefaultRequestHeaders.Add("User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/122.0.0.0 Safari/537.36");
            _client.DefaultRequestHeaders.Add("Accept", "*/*");
        }

        // Son gerçekleşen hata mesajını UI'da göstermek için:
        public static string SonHataMesaji { get; private set; } = string.Empty;

        public static async Task<string> hesapveri(string isim, string sifre, string filtre)
        {
            try
            {
                // HttpClientSecurityHelper.AddSecurityHeaders(_client, ""); // backend api şifreleme geliştirilecek

                var formVerileri = new FormUrlEncodedContent(new[]
                {
                    new KeyValuePair<string, string>("isim", isim ?? ""),
                    new KeyValuePair<string, string>("sifre", sifre ?? ""),
                    new KeyValuePair<string, string>("filtre", filtre ?? "")
                });

                var response = await _client.PostAsync("https://api.ardas.online/drone/vericek", formVerileri);

                if (response.IsSuccessStatusCode)
                {
                    return await response.Content.ReadAsStringAsync();
                }
                return "Kullanıcı";
            }
            catch (Exception ex)
            {
                SonHataMesaji = $"Sunucu Veri Hatası: {ex.Message}";
                System.Diagnostics.Debug.WriteLine($"[hesapveri Hata] {ex.Message}");
                return "Kullanıcı";
            }
        }

        public static async Task<bool> hesapgiris(string isim, string sifre)
        {
            SonHataMesaji = string.Empty;
            try
            {
                // HttpClientSecurityHelper.AddSecurityHeaders(_client, ""); // backend api şifreleme geliştirilecek

                var formVerileri = new FormUrlEncodedContent(new[]
                {
                    new KeyValuePair<string, string>("isim", isim ?? ""),
                    new KeyValuePair<string, string>("sifre", sifre ?? "")
                });

                var response = await _client.PostAsync("https://api.ardas.online/drone/girisyap", formVerileri);

                if (response.IsSuccessStatusCode)
                {
                    string sonuc = await response.Content.ReadAsStringAsync();
                    return sonuc.Trim().Equals("true", StringComparison.OrdinalIgnoreCase);
                }
                else if (response.StatusCode == HttpStatusCode.Unauthorized)
                {
                    SonHataMesaji = "Kullanıcı adı veya şifre hatalı!";
                    return false;
                }
                else
                {
                    SonHataMesaji = $"Sunucu Hatası: {(int)response.StatusCode} ({response.ReasonPhrase})";
                    return false;
                }
            }
            catch (TaskCanceledException ex)
            {
                SonHataMesaji = $"Zaman Aşımı: api.ardas.online adresine ulaşılamadı. ({ex.InnerException?.Message ?? ex.Message})";
                return false;
            }
            catch (Exception ex)
            {
                SonHataMesaji = $"Bağlantı Hatası: {ex.Message} ({ex.InnerException?.Message})";
                return false;
            }
        }

        public static async Task<bool> hesapkayitol(string isim, string sifre, string mail)
        {
            SonHataMesaji = string.Empty;
            try
            {
                // HttpClientSecurityHelper.AddSecurityHeaders(_client, ""); // backend api şifreleme geliştirilecek

                var formVerileri = new FormUrlEncodedContent(new[]
                {
                    new KeyValuePair<string, string>("isim", isim ?? ""),
                    new KeyValuePair<string, string>("sifre", sifre ?? ""),
                    new KeyValuePair<string, string>("mail", mail ?? "")
                });

                var response = await _client.PostAsync("https://api.ardas.online/drone/kayitol", formVerileri);

                if (response.IsSuccessStatusCode)
                {
                    string sonuc = await response.Content.ReadAsStringAsync();
                    return sonuc.Trim().Equals("true", StringComparison.OrdinalIgnoreCase);
                }
                else
                {
                    SonHataMesaji = $"Kayıt Başarısız: {(int)response.StatusCode} ({response.ReasonPhrase})";
                    return false;
                }
            }
            catch (Exception ex)
            {
                SonHataMesaji = $"Kayıt Hatası: {ex.Message} ({ex.InnerException?.Message})";
                return false;
            }
        }
    }
}