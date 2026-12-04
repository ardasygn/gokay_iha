using System;
using System.Net.Http;
using System.Security.Cryptography;
using System.Text;

namespace aikamera
{
    public static class HttpClientSecurityHelper
    {
        public static void AddSecurityHeaders(HttpClient client, string activeLicenseKey)
        {
            if (client == null || string.IsNullOrWhiteSpace(activeLicenseKey))
                return;

            string timestamp = DateTimeOffset.UtcNow.ToUnixTimeSeconds().ToString();
            string rawData = $"{activeLicenseKey}:{timestamp}";
            string token = ComputeSha256Hash(rawData);

            // Eski başlıklar varsa temizle ve yenilerini ekle
            client.DefaultRequestHeaders.Remove("X-License-Key");
            client.DefaultRequestHeaders.Remove("X-Timestamp");
            client.DefaultRequestHeaders.Remove("X-Request-Token");

            client.DefaultRequestHeaders.Add("X-License-Key", activeLicenseKey);
            client.DefaultRequestHeaders.Add("X-Timestamp", timestamp);
            client.DefaultRequestHeaders.Add("X-Request-Token", token);
        }

        private static string ComputeSha256Hash(string rawData)
        {
            byte[] bytes = SHA256.HashData(Encoding.UTF8.GetBytes(rawData));
            var builder = new StringBuilder(bytes.Length * 2);
            for (int i = 0; i < bytes.Length; i++)
            {
                builder.Append(bytes[i].ToString("x2"));
            }
            return builder.ToString();
        }
    }
}