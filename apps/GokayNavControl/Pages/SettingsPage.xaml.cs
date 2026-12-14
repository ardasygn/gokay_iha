using GokayNavControl.Services;

namespace GokayNavControl.Pages
{
    public partial class SettingsPage : ContentPage
    {
        private readonly MavlinkService _mavlink = MavlinkService.Instance;
        private readonly ConnectionProfileService _profiles = ConnectionProfileService.Instance;
        private bool? _isWide;

        public SettingsPage()
        {
            InitializeComponent();
            BindingContext = _mavlink.Telemetry;

            SyncFieldsFromService();

            _mavlink.LogMessage += OnMavlinkLogMessage;
            _mavlink.Telemetry.PropertyChanged += (s, e) =>
            {
                if (e.PropertyName == nameof(_mavlink.Telemetry.IsConnected)
                    || e.PropertyName == nameof(_mavlink.Telemetry.IsLinkLost))
                {
                    MainThread.BeginInvokeOnMainThread(UpdateConnectButtonUI);
                }
            };
        }

        protected override void OnAppearing()
        {
            base.OnAppearing();
            SyncFieldsFromService();
            UpdateProfileButtonsUI();
            UpdateConnectButtonUI();
        }

        private void SyncFieldsFromService()
        {
            TxtHost.Text = _mavlink.Host;
            TxtPort.Text = _mavlink.Port.ToString();
            TxtRfPort.Text = _mavlink.RfPort.ToString();
            TxtVideoUrl.Text = _mavlink.VideoStreamUrl;
        }

        // Yatayda iki sütun (ayarlar | konsol), dikeyde alt alta
        protected override void OnSizeAllocated(double width, double height)
        {
            base.OnSizeAllocated(width, height);
            if (width <= 0 || height <= 0) return;

            bool wide = width > height;
            if (_isWide == wide) return;
            _isWide = wide;

            MainGrid.ColumnDefinitions.Clear();
            MainGrid.RowDefinitions.Clear();

            if (wide)
            {
                MainGrid.ColumnDefinitions.Add(new ColumnDefinition(GridLength.Star));
                MainGrid.ColumnDefinitions.Add(new ColumnDefinition(GridLength.Star));
                MainGrid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));

                Grid.SetRow(ConsoleCard, 0);
                Grid.SetColumn(ConsoleCard, 1);
                LogBorder.HeightRequest = 300;
            }
            else
            {
                MainGrid.ColumnDefinitions.Add(new ColumnDefinition(GridLength.Star));
                MainGrid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
                MainGrid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));

                Grid.SetRow(ConsoleCard, 1);
                Grid.SetColumn(ConsoleCard, 0);
                LogBorder.HeightRequest = 180;
            }
        }

        private void OnMavlinkLogMessage(string msg)
        {
            MainThread.BeginInvokeOnMainThread(async () =>
            {
                string text = LblConsoleOutput.Text + $"\n{msg}";

                // Konsol sonsuza kadar büyümesin
                if (text.Length > 20000)
                {
                    text = text[^12000..];
                    int nl = text.IndexOf('\n');
                    if (nl >= 0) text = text[(nl + 1)..];
                }

                LblConsoleOutput.Text = text;
                await LogScrollView.ScrollToAsync(0, LblConsoleOutput.Height, false);
            });
        }

        private async void BtnConnectToggle_Clicked(object? sender, EventArgs e)
        {
            if (_mavlink.IsSessionActive || _mavlink.Telemetry.IsConnected)
            {
                _mavlink.Disconnect();
                UpdateConnectButtonUI();
            }
            else
            {
                string host = string.IsNullOrWhiteSpace(TxtHost.Text) ? "127.0.0.1" : TxtHost.Text.Trim();
                if (!int.TryParse(TxtPort.Text?.Trim(), out int port) || port < 1 || port > 65535) port = 14550;
                if (!int.TryParse(TxtRfPort.Text?.Trim(), out int rfPort) || rfPort < 1 || rfPort > 65535) rfPort = 14555;
                string videoUrl = TxtVideoUrl.Text?.Trim() ?? _mavlink.VideoStreamUrl;

                _profiles.SaveCustomEndpoints(host, port, rfPort, videoUrl);
                _mavlink.RfPort = _profiles.RfPort;
                _mavlink.VideoStreamUrl = _profiles.VideoUrl;
                UpdateProfileButtonsUI();

                BtnConnectToggle.IsEnabled = false;
                BtnConnectToggle.Text = "⏳ BAĞLANILIYOR...";

                bool ok = await _mavlink.ConnectAsync(host, port);
                UpdateConnectButtonUI();
                BtnConnectToggle.IsEnabled = true;

                if (!ok)
                {
                    await DisplayAlertAsync("Bağlantı Hatası", $"{host}:{port} adresine bağlanılamadı. Lütfen IP ve portu kontrol edin.", "Tamam");
                }
            }
        }

        private void UpdateConnectButtonUI()
        {
            if (_mavlink.Telemetry.IsConnected || _mavlink.IsSessionActive)
            {
                BtnConnectToggle.Text = "🔌 BAĞLANTIYI KES";
                BtnConnectToggle.BackgroundColor = Color.FromArgb("#E11D48");
            }
            else
            {
                BtnConnectToggle.Text = "📡 BAĞLANTIYI BAŞLAT";
                BtnConnectToggle.BackgroundColor = Color.FromArgb("#059669");
            }
        }

        private void ApplyProfile(string profileId)
        {
            var profile = _profiles.SelectProfile(profileId);
            _mavlink.ApplyProfile(profile);
            SyncFieldsFromService();
            UpdateProfileButtonsUI();
        }

        private void UpdateProfileButtonsUI()
        {
            string active = _profiles.ActiveProfileId;
            SetProfileChipStyle(BtnProfileSahaLan, active == ConnectionProfileService.ProfileSahaLan);
            SetProfileChipStyle(BtnProfileVds, active == ConnectionProfileService.ProfileVds);
            SetProfileChipStyle(BtnProfileSitl, active == ConnectionProfileService.ProfileSitl);
        }

        private static void SetProfileChipStyle(Button btn, bool isActive)
        {
            if (isActive)
            {
                btn.BackgroundColor = Color.FromArgb("#0B2530");
                btn.BorderColor = Color.FromArgb("#22D3EE");
                btn.TextColor = Color.FromArgb("#22D3EE");
            }
            else
            {
                btn.BackgroundColor = Color.FromArgb("#141D2E");
                btn.BorderColor = Color.FromArgb("#1F2A3F");
                btn.TextColor = Color.FromArgb("#A5B4CC");
            }
        }

        private void OnSelectSahaLan(object? sender, EventArgs e) => ApplyProfile(ConnectionProfileService.ProfileSahaLan);
        private void OnSelectVds(object? sender, EventArgs e) => ApplyProfile(ConnectionProfileService.ProfileVds);
        private void OnSelectSitl(object? sender, EventArgs e) => ApplyProfile(ConnectionProfileService.ProfileSitl);

        private async void BtnSaveVideoUrl_Clicked(object? sender, EventArgs e)
        {
            string host = string.IsNullOrWhiteSpace(TxtHost.Text) ? _mavlink.Host : TxtHost.Text.Trim();
            if (!int.TryParse(TxtPort.Text?.Trim(), out int port) || port < 1 || port > 65535) port = _mavlink.Port;
            if (!int.TryParse(TxtRfPort.Text?.Trim(), out int rfPort) || rfPort < 1 || rfPort > 65535) rfPort = _mavlink.RfPort;
            string videoUrl = TxtVideoUrl.Text?.Trim() ?? string.Empty;

            _profiles.SaveCustomEndpoints(host, port, rfPort, videoUrl);
            _mavlink.Host = _profiles.Host;
            _mavlink.Port = _profiles.MavlinkPort;
            _mavlink.RfPort = _profiles.RfPort;
            _mavlink.VideoStreamUrl = _profiles.VideoUrl;
            UpdateProfileButtonsUI();

            await DisplayAlertAsync("Başarılı", "Ağ ve video akış ayarları kaydedildi.", "Tamam");
        }

        private void BtnClearLogs_Clicked(object? sender, EventArgs e)
        {
            LblConsoleOutput.Text = $"[{DateTime.Now:HH:mm:ss}] Konsol temizlendi.";
        }
    }
}
