using GokayNavControl.Services;

namespace GokayNavControl.Pages
{
    public partial class SettingsPage : ContentPage
    {
        private readonly MavlinkService _mavlink = MavlinkService.Instance;
        private bool? _isWide;

        public SettingsPage()
        {
            InitializeComponent();
            BindingContext = _mavlink.Telemetry;

            TxtHost.Text = _mavlink.Host;
            TxtPort.Text = _mavlink.Port.ToString();
            TxtVideoUrl.Text = _mavlink.VideoStreamUrl;

            _mavlink.LogMessage += OnMavlinkLogMessage;
        }

        protected override void OnAppearing()
        {
            base.OnAppearing();
            UpdateConnectButtonUI();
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

        private async void BtnConnectToggle_Clicked(object sender, EventArgs e)
        {
            if (_mavlink.Telemetry.IsConnected)
            {
                _mavlink.Disconnect();
                UpdateConnectButtonUI();
            }
            else
            {
                string host = TxtHost.Text?.Trim() ?? "127.0.0.1";
                if (!int.TryParse(TxtPort.Text?.Trim(), out int port)) port = 14550;

                BtnConnectToggle.IsEnabled = false;
                BtnConnectToggle.Text = "⏳ BAĞLANILIYOR...";

                bool ok = await _mavlink.ConnectAsync(host, port);
                UpdateConnectButtonUI();
                BtnConnectToggle.IsEnabled = true;

                if (!ok)
                {
                    await DisplayAlert("Bağlantı Hatası", $"{host}:{port} adresine bağlanılamadı. Lütfen IP ve portu kontrol edin.", "Tamam");
                }
            }
        }

        private void UpdateConnectButtonUI()
        {
            if (_mavlink.Telemetry.IsConnected)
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

        private void OnSelectVds(object sender, EventArgs e) => TxtHost.Text = "dronekontrol.ardas.online";
        private void OnSelectWifi(object sender, EventArgs e) => TxtHost.Text = "192.168.1.221";
        private void OnSelectLocalhost(object sender, EventArgs e) => TxtHost.Text = "127.0.0.1";

        private async void BtnSaveVideoUrl_Clicked(object sender, EventArgs e)
        {
            _mavlink.VideoStreamUrl = TxtVideoUrl.Text?.Trim() ?? "";
            await DisplayAlert("Başarılı", "Video akış adresi güncellendi.", "Tamam");
        }

        private void BtnClearLogs_Clicked(object sender, EventArgs e)
        {
            LblConsoleOutput.Text = $"[{DateTime.Now:HH:mm:ss}] Konsol temizlendi.";
        }
    }
}
