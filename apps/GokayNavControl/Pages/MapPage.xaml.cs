using GokayNavControl.Services;

namespace GokayNavControl.Pages
{
    public partial class MapPage : ContentPage
    {
        private readonly MavlinkService _mavlink = MavlinkService.Instance;

        private IDispatcherTimer? _timer;
        private bool _isHtmlLoaded;
        private bool _isNavigated;
        private bool _isMapInitialized;
        private bool _isUpdating;
        private bool _suppressFollowEvent;
        private bool _forceFullTrack = true;
        private bool _preferOfflineMode;
        private bool _jsOfflineActive;

        private int _lastTrackEpoch;
        private long _lastTrackTotal;

        public MapPage()
        {
            InitializeComponent();
            BindingContext = _mavlink.Telemetry;
        }

        protected override void OnAppearing()
        {
            base.OnAppearing();

            if (!_isHtmlLoaded)
            {
                _isHtmlLoaded = true;
                _ = LoadMapHtmlAsync();
            }

            if (_timer == null)
            {
                _timer = Dispatcher.CreateTimer();
                _timer.Interval = TimeSpan.FromMilliseconds(200); // 5 Hz rate limit
                _timer.Tick += OnTimerTick;
                _timer.Start();
            }

            _ = UpdateConfigUiAsync();
        }

        protected override void OnDisappearing()
        {
            base.OnDisappearing();

            if (_timer != null)
            {
                _timer.Stop();
                _timer.Tick -= OnTimerTick;
                _timer = null;
            }
        }

        // ================= HTML VE HARİTA BAŞLATMA =================

        private async Task LoadMapHtmlAsync()
        {
            try
            {
                string hosted = MapApiKeyProvider.GetHostedUrl();
                if (!string.IsNullOrWhiteSpace(hosted))
                {
                    MapWebView.Source = new UrlWebViewSource { Url = hosted };
                    return;
                }

                using var stream = await FileSystem.OpenAppPackageFileAsync("drone-map.html");
                using var reader = new StreamReader(stream);
                string html = await reader.ReadToEndAsync();

                MapWebView.Source = new HtmlWebViewSource
                {
                    Html = html,
                    BaseUrl = "https://localhost/"
                };
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[MapPage] HTML yükleme hatası: {ex.Message}");
                SetStatusBadge("HTML YÜKLEME HATASI", Color.FromArgb("#EF4444"));
            }
        }

        private async void OnMapWebViewNavigated(object? sender, WebNavigatedEventArgs e)
        {
            _isNavigated = true;
            await InitializeMapAsync();
        }

        private async Task InitializeMapAsync()
        {
            if (!_isNavigated) return;

            string apiKey = await MapApiKeyProvider.GetApiKeyAsync();
            bool startOffline = _preferOfflineMode || string.IsNullOrWhiteSpace(apiKey);

            try
            {
                string mapId = MapApiKeyProvider.GetMapId();
                string script = MapTelemetry.BuildInitScript(apiKey, mapId, startOffline);
                await MapWebView.EvaluateJavaScriptAsync(script);

                _isMapInitialized = true;
                _forceFullTrack = true;
                _jsOfflineActive = startOffline;
                UpdateOfflineToggleButtonUI();

                SetStatusBadge(
                    startOffline ? "TAKTİK HARİTA (ÇEVRİMDIŞI)" : "GPS BEKLENİYOR",
                    startOffline ? Color.FromArgb("#00E5FF") : Color.FromArgb("#F59E0B"));
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[MapPage] Init hatası: {ex.Message}");
                SetStatusBadge("BAŞLATMA HATASI", Color.FromArgb("#EF4444"));
            }
        }

        // ================= PERİYODİK GÜNCELLEME DÖNGÜSÜ (200 MS / 5 HZ) =================

        private async void OnTimerTick(object? sender, EventArgs e)
        {
            if (!_isNavigated || !_isMapInitialized || _isUpdating) return;
            _isUpdating = true;

            try
            {
                // 1. JS Tarafındaki Durum Bayraklarını Kontrol Et
                string? rawState = await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.StateScript);
                MapJsState state = MapTelemetry.ParseState(rawState);

                if (state.IsKnown && state.OfflineMode != _jsOfflineActive)
                {
                    _jsOfflineActive = state.OfflineMode;
                    UpdateOfflineToggleButtonUI();
                }

                if (state.AuthError && !state.OfflineMode)
                {
                    SetStatusBadge("API YETKİ HATASI", Color.FromArgb("#EF4444"));
                    return;
                }

                if (state.LoadError && !state.OfflineMode && !_isMapInitialized)
                {
                    SetStatusBadge("YÜKLEME HATASI", Color.FromArgb("#EF4444"));
                    return;
                }

                // 2. Kullanıcı haritayı sürüklediyse JS takip modunu kapattı; UI Switch'ini senkronize et
                if (state.IsKnown && state.Follow != SwitchFollow.IsToggled)
                {
                    _suppressFollowEvent = true;
                    SwitchFollow.IsToggled = state.Follow;
                    _suppressFollowEvent = false;
                }

                // 3. Telemetri ve GPS Geçerlilik Kontrolü
                var fix = FlightTrackService.Instance.LatestFix;
                bool isUsable = MapTelemetry.IsFixUsable(fix, _mavlink.Telemetry.IsConnected, DateTime.UtcNow, TimeSpan.FromSeconds(5));

                if (state.OfflineMode)
                {
                    if (!_mavlink.Telemetry.IsConnected)
                    {
                        SetStatusBadge("TAKTİK IZGARA (BAĞLANTI YOK)", Color.FromArgb("#94A3B8"));
                    }
                    else if (!isUsable)
                    {
                        SetStatusBadge("TAKTİK IZGARA (GPS BEKLENİYOR)", Color.FromArgb("#F59E0B"));
                    }
                    else
                    {
                        SetStatusBadge("TAKTİK IZGARA · CANLI", Color.FromArgb("#10B981"));
                    }
                }
                else
                {
                    if (!_mavlink.Telemetry.IsConnected)
                    {
                        SetStatusBadge("BAĞLANTI YOK", Color.FromArgb("#94A3B8"));
                    }
                    else if (!isUsable)
                    {
                        SetStatusBadge("GPS BEKLENİYOR", Color.FromArgb("#F59E0B"));
                    }
                    else
                    {
                        SetStatusBadge("CANLI TAKİP", Color.FromArgb("#10B981"));
                    }
                }

                // 4. Konum Anlık Görüntüsü (Yalnızca GPS geçerliyse)
                MapPositionSnapshot? pos = null;
                if (isUsable && fix is { } f)
                {
                    pos = new MapPositionSnapshot(
                        Latitude: f.Latitude,
                        Longitude: f.Longitude,
                        HeadingDeg: _mavlink.Telemetry.HasHeading ? _mavlink.Telemetry.YawDeg : double.NaN,
                        AltitudeM: _mavlink.Telemetry.AltitudeM,
                        GroundSpeedMps: _mavlink.Telemetry.GroundSpeedMps,
                        BatteryPercent: _mavlink.Telemetry.BatteryPercent,
                        FlightMode: _mavlink.Telemetry.FlightMode
                    );
                }

                // 5. Uçuş İzi Delta Noktaları
                TrackDelta delta = _forceFullTrack
                    ? FlightTrackService.Instance.GetDelta(-1, -1)
                    : FlightTrackService.Instance.GetDelta(_lastTrackEpoch, _lastTrackTotal);

                _lastTrackEpoch = delta.Epoch;
                _lastTrackTotal = delta.Total;
                bool sendFull = _forceFullTrack || delta.IsFull;
                _forceFullTrack = false;

                LblTrackCount.Text = $"{FlightTrackService.Instance.Count} / {FlightTrackService.MaxPoints}";

                // 6. JS Güncellemesi Gönder (Konum varsa veya yeni iz noktası geldiyse)
                if (pos != null || delta.Points.Count > 0 || sendFull)
                {
                    string script = MapTelemetry.BuildUpdateScript(pos, delta.Points, sendFull);
                    await MapWebView.EvaluateJavaScriptAsync(script);
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[MapPage] Timer tick exception: {ex.Message}");
            }
            finally
            {
                _isUpdating = false;
            }
        }

        private void SetStatusBadge(string text, Color color)
        {
            if (LblStatusBadge.Text != text)
            {
                LblStatusBadge.Text = text;
            }
            if (LblStatusBadge.TextColor != color)
            {
                LblStatusBadge.TextColor = color;
            }
        }

        private void UpdateOfflineToggleButtonUI()
        {
            if (_jsOfflineActive)
            {
                BtnOfflineToggle.Text = "🌐 Google";
                BtnOfflineToggle.BackgroundColor = Color.FromArgb("#0B2530");
                BtnOfflineToggle.TextColor = Color.FromArgb("#00E5FF");
            }
            else
            {
                BtnOfflineToggle.Text = "🧭 Izgara";
                BtnOfflineToggle.BackgroundColor = Color.FromArgb("#1E293B");
                BtnOfflineToggle.TextColor = Color.FromArgb("#E2E8F0");
            }
        }

        // ================= KULLANICI KONTROLLERİ VE BUTONLAR =================

        private async void OnBtnOfflineToggleClicked(object? sender, EventArgs e)
        {
            if (!_jsOfflineActive)
            {
                _preferOfflineMode = true;
                _jsOfflineActive = true;
                UpdateOfflineToggleButtonUI();
                if (_isMapInitialized)
                {
                    try { await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.BuildSetOfflineModeScript(true)); } catch { }
                }
                return;
            }

            string apiKey = await MapApiKeyProvider.GetApiKeyAsync();
            if (string.IsNullOrWhiteSpace(apiKey))
            {
                await DisplayAlertAsync(
                    "Çevrimdışı Mod",
                    "Google Maps görünümüne geçmek için ⚙️ ayarlar menüsünden geçerli bir Google Maps API anahtarı kaydedin. Şu an çevrimdışı taktik harita aktiftir.",
                    "Tamam");
                return;
            }

            _preferOfflineMode = false;
            _jsOfflineActive = false;
            UpdateOfflineToggleButtonUI();
            if (_isMapInitialized)
            {
                try { await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.BuildSetOfflineModeScript(false)); } catch { }
            }
        }

        private async void OnSwitchFollowToggled(object? sender, ToggledEventArgs e)
        {
            if (_suppressFollowEvent) return;

            if (_isMapInitialized)
            {
                try
                {
                    await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.BuildSetFollowScript(e.Value));
                }
                catch { }
            }
        }

        private async void OnBtnRecenterClicked(object? sender, EventArgs e)
        {
            _suppressFollowEvent = true;
            SwitchFollow.IsToggled = true;
            _suppressFollowEvent = false;

            if (_isMapInitialized)
            {
                try
                {
                    await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.BuildSetFollowScript(true));
                }
                catch { }
            }
        }

        private void OnBtnClearTrackClicked(object? sender, EventArgs e)
        {
            FlightTrackService.Instance.Clear();
            _forceFullTrack = true;
            LblTrackCount.Text = "0 / 500";
        }

        // ================= HARİTA KATMANLARI (ROUTEMAP, SATELLITE, HYBRID, TERRAIN) =================

        private async void OnMapTypeRoadmapClicked(object? sender, EventArgs e) => await SwitchMapTypeAsync("roadmap", BtnTypeRoadmap);
        private async void OnMapTypeSatelliteClicked(object? sender, EventArgs e) => await SwitchMapTypeAsync("satellite", BtnTypeSatellite);
        private async void OnMapTypeHybridClicked(object? sender, EventArgs e) => await SwitchMapTypeAsync("hybrid", BtnTypeHybrid);
        private async void OnMapTypeTerrainClicked(object? sender, EventArgs e) => await SwitchMapTypeAsync("terrain", BtnTypeTerrain);

        private async Task SwitchMapTypeAsync(string type, Button activeBtn)
        {
            SetActiveMapTypeButton(activeBtn);
            if (_isMapInitialized)
            {
                try
                {
                    await MapWebView.EvaluateJavaScriptAsync(MapTelemetry.BuildSetMapTypeScript(type));
                }
                catch { }
            }
        }

        private void SetActiveMapTypeButton(Button active)
        {
            var buttons = new[] { BtnTypeRoadmap, BtnTypeSatellite, BtnTypeHybrid, BtnTypeTerrain };
            foreach (var b in buttons)
            {
                if (b == active)
                {
                    b.BackgroundColor = Color.FromArgb("#00E5FF");
                    b.TextColor = Color.FromArgb("#0A0F1D");
                }
                else
                {
                    b.BackgroundColor = Color.FromArgb("#1E293B");
                    b.TextColor = Color.FromArgb("#E2E8F0");
                }
            }
        }

        // ================= AYARLAR VE YAPILANDIRMA MODALI =================

        private async void OnBtnSettingsClicked(object? sender, EventArgs e)
        {
            await UpdateConfigUiAsync();
            ConfigOverlay.IsVisible = true;
        }

        private void OnBtnCloseConfigClicked(object? sender, EventArgs e)
        {
            ConfigOverlay.IsVisible = false;
        }

        private async void OnBtnSaveConfigClicked(object? sender, EventArgs e)
        {
            string enteredKey = EntryApiKey.Text?.Trim() ?? string.Empty;
            string enteredMapId = EntryMapId.Text?.Trim() ?? string.Empty;

            if (!string.IsNullOrEmpty(enteredKey) && !MapTelemetry.IsValidApiKeyFormat(enteredKey))
            {
                await DisplayAlertAsync("Geçersiz Anahtar", "Lütfen geçerli bir Google Maps API anahtarı giriniz (örn: AIzaSy...).", "Tamam");
                return;
            }

            if (!string.IsNullOrEmpty(enteredKey))
            {
                bool saved = await MapApiKeyProvider.SaveApiKeyAsync(enteredKey);
                if (!saved)
                {
                    await DisplayAlertAsync("Kayıt Hatası", "API anahtarı güvenli depoya kaydedilemedi.", "Tamam");
                    return;
                }
                _preferOfflineMode = false;
            }

            MapApiKeyProvider.SaveMapId(enteredMapId);

            ConfigOverlay.IsVisible = false;
            _isMapInitialized = false;
            await InitializeMapAsync();
        }

        private async Task UpdateConfigUiAsync()
        {
            string currentKey = await MapApiKeyProvider.GetApiKeyAsync();
            string masked = MapApiKeyProvider.MaskApiKey(currentKey);
            LblMaskedKey.Text = string.IsNullOrEmpty(masked) ? "Kayıtlı Anahtar: Yok" : $"Kayıtlı Anahtar: {masked}";
            EntryMapId.Text = MapApiKeyProvider.GetMapId();
        }
    }
}
