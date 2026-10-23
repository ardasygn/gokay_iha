using GokayNavControl.Services;

namespace GokayNavControl.Pages
{
    public partial class LiveCameraPage : ContentPage
    {
        private readonly MavlinkService _mavlink = MavlinkService.Instance;

        public LiveCameraPage()
        {
            InitializeComponent();
            BindingContext = _mavlink.Telemetry;
        }

        protected override void OnAppearing()
        {
            base.OnAppearing();

            // Ayarlar sayfasında kaydedilen adresi kullan
            if (!string.IsNullOrWhiteSpace(_mavlink.VideoStreamUrl))
            {
                TxtStreamUrl.Text = _mavlink.VideoStreamUrl;
            }

            LoadStreamPlayer();
        }

        private void LoadStreamPlayer()
        {
            try
            {
                string url = TxtStreamUrl.Text?.Trim() ?? "http://127.0.0.1:8554/live/kamera";
                _mavlink.VideoStreamUrl = url;

                // MediaMTX HLS / WebRTC veya Web Video Oynatıcı HTML Şablonu
                string html = $@"
<!DOCTYPE html>
<html>
<head>
    <meta name='viewport' content='width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no'>
    <style>
        body, html {{ margin: 0; padding: 0; width: 100%; height: 100%; background-color: #050810; overflow: hidden; display: flex; align-items: center; justify-content: center; font-family: sans-serif; }}
        video {{ width: 100%; height: 100%; object-fit: contain; }}
        .hud-vignette {{ position: absolute; width: 100%; height: 100%; pointer-events: none; background: radial-gradient(circle, transparent 70%, rgba(0,0,0,0.55) 100%); z-index: 2; }}
        .live-badge {{ position: absolute; bottom: 12px; left: 14px; color: #F43F5E; font-size: 10px; font-weight: bold; letter-spacing: 1px; background: rgba(7, 11, 20, 0.7); padding: 3px 8px; border-radius: 6px; z-index: 3; }}
    </style>
</head>
<body>
    <div class='hud-vignette'></div>
    <div class='live-badge'>● CANLI</div>
    <video id='liveVid' autoplay playsinline muted>
        <source src='{url}' type='application/x-mpegURL'>
    </video>
    <script>
        const vid = document.getElementById('liveVid');
        vid.addEventListener('error', function() {{
            console.log('Video bağlantısı bekleniyor...');
        }});
    </script>
</body>
</html>";

                StreamWebView.Source = new HtmlWebViewSource { Html = html };
            }
            catch { }
        }

        private void BtnReloadStream_Clicked(object sender, EventArgs e)
        {
            LoadStreamPlayer();
        }

        // Menü düğmesi: yan paneli aç / kapat
        private void BtnPanel_Clicked(object sender, EventArgs e)
        {
            Drawer.IsVisible = !Drawer.IsVisible;
            BtnPanel.Text = Drawer.IsVisible ? "✕" : "☰";
        }

        private async void BtnToggleGuided_Clicked(object sender, EventArgs e)
        {
            string action = await DisplayActionSheet(
                "Uçuş Modu Seçimi",
                "İptal",
                null,
                "GUIDED (Otonom Görev)",
                "LOITER / POSHOLD (Manuel Destekli)",
                "TAKEOFF (10m Kalkış)",
                "LAND (İniş)",
                "RTL (Eve Dönüş)");

            if (action == "GUIDED (Otonom Görev)")
            {
                await _mavlink.SendSetModeGuidedAsync();
            }
            else if (action == "LOITER / POSHOLD (Manuel Destekli)")
            {
                await _mavlink.SendSetModeManualAsync();
            }
            else if (action == "TAKEOFF (10m Kalkış)")
            {
                await _mavlink.SendTakeoffAsync(10.0f);
            }
            else if (action == "LAND (İniş)")
            {
                await _mavlink.SendLandAsync();
            }
            else if (action == "RTL (Eve Dönüş)")
            {
                await _mavlink.SendRtlAsync();
            }
        }
    }
}
