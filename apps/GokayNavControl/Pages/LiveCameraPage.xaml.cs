using System.Text.Json;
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

            // Ayarlar sayfasında veya aktif profilde kaydedilen adresi kullan
            if (!string.IsNullOrWhiteSpace(_mavlink.VideoStreamUrl))
            {
                TxtStreamUrl.Text = ConvertToMediaMtxHlsUrl(_mavlink.VideoStreamUrl);
            }

            LoadStreamPlayer();
        }

        /// <summary>
        /// rtsp://&lt;host&gt;:8554/&lt;path&gt; adresini otomatik olarak MediaMTX HLS
        /// http://&lt;host&gt;:8888/&lt;path&gt;/index.m3u8 biçimine dönüştürür; açık .m3u8 URL'lerini korur.
        /// </summary>
        public static string ConvertToMediaMtxHlsUrl(string? rawUrl)
        {
            string input = string.IsNullOrWhiteSpace(rawUrl)
                ? ConnectionProfileService.Instance.VideoUrl
                : rawUrl.Trim();

            if (!Uri.TryCreate(input, UriKind.Absolute, out Uri? uri))
            {
                return input;
            }

            if (uri.Scheme.Equals("rtsp", StringComparison.OrdinalIgnoreCase)
                || uri.Scheme.Equals("rtsps", StringComparison.OrdinalIgnoreCase))
            {
                string scheme = uri.Scheme.Equals("rtsps", StringComparison.OrdinalIgnoreCase) ? "https" : "http";
                string path = uri.AbsolutePath.Trim('/');
                if (string.IsNullOrEmpty(path)) path = "live/kamera";
                if (!path.EndsWith(".m3u8", StringComparison.OrdinalIgnoreCase))
                {
                    path = $"{path}/index.m3u8";
                }
                return $"{scheme}://{uri.Host}:8888/{path}";
            }

            if ((uri.Scheme == Uri.UriSchemeHttp || uri.Scheme == Uri.UriSchemeHttps)
                && uri.Port == 8554
                && !uri.AbsolutePath.EndsWith(".m3u8", StringComparison.OrdinalIgnoreCase))
            {
                string path = uri.AbsolutePath.Trim('/');
                if (string.IsNullOrEmpty(path)) path = "live/kamera";
                return $"{uri.Scheme}://{uri.Host}:8888/{path}/index.m3u8";
            }

            return input;
        }

        private void LoadStreamPlayer()
        {
            try
            {
                string hlsUrl = ConvertToMediaMtxHlsUrl(TxtStreamUrl.Text);
                TxtStreamUrl.Text = hlsUrl;
                _mavlink.VideoStreamUrl = hlsUrl;
                ConnectionProfileService.Instance.UpdateVideoUrl(hlsUrl);

                string jsStreamUrl = JsonSerializer.Serialize(hlsUrl);

                // MediaMTX HLS HTML5 + hls.js Oynatıcı (otomatik yeniden bağlanma ve durum rozeti; ham rtsp:// <source> YOK)
                string html = $@"
<!DOCTYPE html>
<html>
<head>
    <meta charset='utf-8'>
    <meta name='viewport' content='width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no'>
    <script src='https://cdn.jsdelivr.net/npm/hls.js@1/dist/hls.min.js'></script>
    <style>
        body, html {{ margin: 0; padding: 0; width: 100%; height: 100%; background-color: #050810; overflow: hidden; display: flex; align-items: center; justify-content: center; font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif; }}
        video {{ width: 100%; height: 100%; object-fit: contain; background: #050810; }}
        .hud-vignette {{ position: absolute; width: 100%; height: 100%; pointer-events: none; background: radial-gradient(circle, transparent 70%, rgba(0,0,0,0.55) 100%); z-index: 2; }}
        .stream-badge {{ position: absolute; bottom: 12px; left: 14px; font-size: 11px; font-weight: 700; letter-spacing: 0.8px; background: rgba(7, 11, 20, 0.85); border: 1px solid #2A3650; padding: 4px 10px; border-radius: 8px; z-index: 3; color: #F59E0B; }}
        .stream-badge.live {{ color: #10B981; border-color: #10B981; }}
        .stream-badge.err {{ color: #F87171; border-color: #EF4444; }}
    </style>
</head>
<body>
    <div class='hud-vignette'></div>
    <div id='streamBadge' class='stream-badge'>⏳ HLS BAĞLANIYOR...</div>
    <video id='liveVid' autoplay playsinline muted></video>
    <script>
        (function() {{
            const streamUrl = {jsStreamUrl};
            const vid = document.getElementById('liveVid');
            const badge = document.getElementById('streamBadge');
            let hls = null;
            let retryTimer = null;

            function setBadge(text, cls) {{
                badge.textContent = text;
                badge.className = 'stream-badge' + (cls ? ' ' + cls : '');
            }}

            function scheduleReconnect(reason) {{
                setBadge('🔄 ' + reason + ' · Yeniden bağlanılıyor...', 'err');
                if (retryTimer) clearTimeout(retryTimer);
                retryTimer = setTimeout(startStream, 2500);
            }}

            function startStream() {{
                if (retryTimer) {{ clearTimeout(retryTimer); retryTimer = null; }}
                if (hls) {{
                    try {{ hls.destroy(); }} catch (e) {{}}
                    hls = null;
                }}

                setBadge('⏳ HLS BAĞLANIYOR...', '');

                if (typeof Hls !== 'undefined' && Hls.isSupported()) {{
                    hls = new Hls({{
                        enableWorker: true,
                        lowLatencyMode: true,
                        liveSyncDurationCount: 2,
                        manifestLoadingMaxRetry: 4,
                        levelLoadingMaxRetry: 4
                    }});
                    hls.loadSource(streamUrl);
                    hls.attachMedia(vid);
                    hls.on(Hls.Events.MANIFEST_PARSED, function() {{
                        setBadge('● CANLI (HLS)', 'live');
                        vid.play().catch(function() {{}});
                    }});
                    hls.on(Hls.Events.ERROR, function(event, data) {{
                        if (data && data.fatal) {{
                            if (data.type === Hls.ErrorTypes.NETWORK_ERROR) {{
                                scheduleReconnect('Ağ / Akış Bekleniyor');
                            }} else if (data.type === Hls.ErrorTypes.MEDIA_ERROR) {{
                                try {{ hls.recoverMediaError(); }} catch (e) {{ scheduleReconnect('Medya Hatası'); }}
                            }} else {{
                                scheduleReconnect('Yayın Hatası');
                            }}
                        }}
                    }});
                }} else if (vid.canPlayType('application/vnd.apple.mpegurl')) {{
                    vid.src = streamUrl;
                    vid.play().catch(function() {{}});
                }} else {{
                    setBadge('⚠️ HLS.js Çevrimdışı / Desteklenmiyor', 'err');
                    vid.src = streamUrl;
                }}
            }}

            vid.addEventListener('playing', function() {{
                setBadge('● CANLI (HLS)', 'live');
            }});
            vid.addEventListener('stalled', function() {{
                setBadge('⏳ YAYIN TAMPONLANIYOR...', '');
            }});
            vid.addEventListener('error', function() {{
                scheduleReconnect('Yayın Yok');
            }});

            startStream();
        }})();
    </script>
</body>
</html>";

                StreamWebView.Source = new HtmlWebViewSource { Html = html };
            }
            catch { }
        }

        private void BtnReloadStream_Clicked(object? sender, EventArgs e)
        {
            LoadStreamPlayer();
        }

        // Menü düğmesi: yan paneli aç / kapat
        private void BtnPanel_Clicked(object? sender, EventArgs e)
        {
            Drawer.IsVisible = !Drawer.IsVisible;
            BtnPanel.Text = Drawer.IsVisible ? "✕" : "☰";
        }

        private async void BtnToggleGuided_Clicked(object? sender, EventArgs e)
        {
            string action = await DisplayActionSheetAsync(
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
