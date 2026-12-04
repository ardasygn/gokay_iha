using System;
using System.Diagnostics;
using System.Windows;

namespace aikamera.motorlar
{
    public static class FirewallHelper
    {
        private const string RuleName = "AI Kamera İstasyonu";

        /// <summary>
        /// Uygulama ilk açıldığında Windows Güvenlik Duvarı kuralını kontrol eder.
        /// Eğer kural yoksa kullanıcıya sorup UDP/TCP bağlantıları için otomatik izin oluşturur.
        /// </summary>
        public static void GuvenlikDuvariKontrolEtVeIzinIste()
        {
            try
            {
                string exePath = Environment.ProcessPath ?? string.Empty;
                if (string.IsNullOrEmpty(exePath) || !exePath.EndsWith(".exe", StringComparison.OrdinalIgnoreCase))
                    return;

                // 1. Kuralın daha önce eklenip eklenmediğini kontrol et
                var checkProcess = new Process
                {
                    StartInfo = new ProcessStartInfo
                    {
                        FileName = "netsh",
                        Arguments = $"advfirewall firewall show rule name=\"{RuleName}\"",
                        CreateNoWindow = true,
                        UseShellExecute = false,
                        RedirectStandardOutput = true
                    }
                };
                checkProcess.Start();
                string output = checkProcess.StandardOutput.ReadToEnd();
                checkProcess.WaitForExit();

                if (!output.Contains(RuleName, StringComparison.OrdinalIgnoreCase))
                {
                    var result = MessageBox.Show(
                        "🛸 AI Kamera, RTSP canlı yayın ve Drone UDP telemetri bağlantılarının (14550, 14555) engellenmemesi için Windows Güvenlik Duvarı'nda otomatik izin oluşturulsun mu?",
                        "Ağ ve Güvenlik Duvarı İzni",
                        MessageBoxButton.YesNo,
                        MessageBoxImage.Question);

                    if (result == MessageBoxResult.Yes)
                    {
                        var addProcess = new Process
                        {
                            StartInfo = new ProcessStartInfo
                            {
                                FileName = "netsh",
                                Arguments = $"advfirewall firewall add rule name=\"{RuleName}\" dir=in action=allow program=\"{exePath}\" enable=yes profile=any",
                                Verb = "runas",
                                UseShellExecute = true,
                                WindowStyle = ProcessWindowStyle.Hidden
                            }
                        };
                        addProcess.Start();
                    }
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[FirewallHelper] {ex.Message}");
            }
        }
    }
}
