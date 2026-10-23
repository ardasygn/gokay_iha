using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using Microsoft.Web.WebView2.Core;
using static MAVLink;

namespace sayfalar
{
    public partial class DroneMap : Window
    {
        private const int MaxTrackPoints = 500;
        private const double MinSpacingM = 0.5;

        private readonly DispatcherTimer _updateTimer;
        private readonly List<(double Lat, double Lon)> _trackPoints = new(MaxTrackPoints + 1);
        private readonly object _trackLock = new();

        private bool _isNavigated;
        private bool _isMapInitialized;
        private bool _isUpdating;
        private bool _suppressFollowEvent;
        private bool _forceFullTrack = true;
        private long _totalTrackAdded;
        private long _lastReportedTotal;

        // Anlık Telemetri Verileri
        private double _lat;
        private double _lon;
        private double _altM;
        private double _speedMps;
        private double _headingDeg;
        private int _batteryPercent = -1;
        private string _flightMode = "BEKLENİYOR";
        private DateTime _lastTelemetryUtc = DateTime.MinValue;

        // Doğrudan MAVLink UDP Bağlantısı (İsteğe Bağlı)
        private UdpClient? _udpClient;
        private CancellationTokenSource? _cts;
        private readonly MavlinkParse _parser = new();
        private bool _isConnectedDirect;

        public DroneMap()
        {
            InitializeComponent();

            _updateTimer = new DispatcherTimer
            {
                Interval = TimeSpan.FromMilliseconds(200) // 5 Hz rate limit
            };
            _updateTimer.Tick += OnUpdateTimerTick;

            Loaded += OnWindowLoaded;
            Closed += OnWindowClosed;

            // DroneControlWindow'dan gelen paylaşılan telemetriye abone ol
            DroneTelemetryBroker.TelemetryUpdated += OnExternalTelemetryUpdated;
        }

        private async void OnWindowLoaded(object sender, RoutedEventArgs e)
        {
            await InitializeWebViewAsync();
            _updateTimer.Start();
            UpdateConfigUi();
        }

        private void OnWindowClosed(object? sender, EventArgs e)
        {
            _updateTimer.Stop();
            DroneTelemetryBroker.TelemetryUpdated -= OnExternalTelemetryUpdated;
            DisconnectDirectUdp();
        }

        // ================= WEBVIEW2 VE GOOGLE MAPS BAŞLATMA =================

        private async Task InitializeWebViewAsync()
        {
            try
            {
                await MapWebView.EnsureCoreWebView2Async();

                string htmlPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "drone-map.html");
                if (File.Exists(htmlPath))
                {
                    MapWebView.Source = new Uri(htmlPath);
                }
                else
                {
                    // Eğer dosya henüz kopyalanmadıysa ana dizinden oku
                    string devPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "drone-map.html");
                    if (File.Exists(devPath))
                    {
                        MapWebView.Source = new Uri(Path.GetFullPath(devPath));
                    }
                }

                MapWebView.NavigationCompleted += OnWebViewNavigationCompleted;
            }
            catch (Exception ex)
            {
                SetStatusBadge("WEBVIEW HATASI", "#EF4444");
                MessageBox.Show($"WebView2 başlatılamadı: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private async void OnWebViewNavigationCompleted(object? sender, CoreWebView2NavigationCompletedEventArgs e)
        {
            if (e.IsSuccess)
            {
                _isNavigated = true;
                await InitializeMapScriptAsync();
            }
            else
            {
                SetStatusBadge("YÜKLEME HATASI", "#EF4444");
            }
        }

        private async Task InitializeMapScriptAsync()
        {
            if (!_isNavigated) return;

            string apiKey = GetApiKey();
            if (string.IsNullOrWhiteSpace(apiKey))
            {
                SetStatusBadge("APİ ANAHTARI GEREKLİ", "#F59E0B");
                PanelSettings.Visibility = Visibility.Visible;
                UpdateConfigUi();
                return;
            }

            try
            {
                string mapId = GetMapId();
                string jsonConfig = JsonSerializer.Serialize(new
                {
                    key = apiKey,
                    mapId = string.IsNullOrWhiteSpace(mapId) ? "DEMO_MAP_ID" : mapId,
                    language = "tr",
                    region = "TR"
                });

                string b64 = Convert.ToBase64String(Encoding.UTF8.GetBytes(jsonConfig));
                string script = $"(window.gokayMap ? window.gokayMap.init('{b64}') : -1)";

                await MapWebView.ExecuteScriptAsync(script);
                _isMapInitialized = true;
                _forceFullTrack = true;
                SetStatusBadge("GPS BEKLENİYOR", "#F59E0B");
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[DroneMap] Init hatası: {ex.Message}");
                SetStatusBadge("BAŞLATMA HATASI", "#EF4444");
            }
        }

        // ================= PERİYODİK GÜNCELLEME DÖNGÜSÜ (200 MS / 5 HZ) =================

        private async void OnUpdateTimerTick(object? sender, EventArgs e)
        {
            if (!_isNavigated || !_isMapInitialized || _isUpdating) return;
            _isUpdating = true;

            try
            {
                // 1. JS Tarafındaki Durum Bayraklarını Kontrol Et (bitmask: 1=Ready, 2=Follow, 4=AuthError, 8=LoadError)
                string? rawState = await MapWebView.ExecuteScriptAsync("window.gokayMap ? window.gokayMap.state() : -1");
                if (int.TryParse(rawState?.Trim('"', '\''), out int state) && state >= 0)
                {
                    if ((state & 4) != 0)
                    {
                        SetStatusBadge("API YETKİ HATASI", "#EF4444");
                        return;
                    }
                    if ((state & 8) != 0 && !_isMapInitialized)
                    {
                        string? lastErr = await MapWebView.ExecuteScriptAsync("window.gokayMap ? window.gokayMap.lastError() : ''");
                        SetStatusBadge("YÜKLEME HATASI", "#EF4444");
                        return;
                    }

                    // Kullanıcı haritayı sürüklediyse JS takip modunu kapattı; UI CheckBox'ını senkronize et
                    bool jsFollow = (state & 2) != 0;
                    if (jsFollow != (ChkFollow.IsChecked == true))
                    {
                        _suppressFollowEvent = true;
                        ChkFollow.IsChecked = jsFollow;
                        _suppressFollowEvent = false;
                    }
                }

                // 2. GPS ve Telemetri Tazelik Kontrolü
                bool isFresh = (DateTime.UtcNow - _lastTelemetryUtc) <= TimeSpan.FromSeconds(5);
                bool hasGps = IsValidCoordinate(_lat, _lon);

                if (!isFresh)
                {
                    SetStatusBadge(_isConnectedDirect ? "VERİ BEKLENİYOR" : "BAĞLANTI BEKLENİYOR", _isConnectedDirect ? "#F59E0B" : "#94A3B8");
                }
                else if (!hasGps)
                {
                    SetStatusBadge("GPS KİLİDİ BEKLENİYOR", "#F59E0B");
                }
                else
                {
                    SetStatusBadge("CANLI TAKİP", "#10B981");
                }

                // 3. UI Alt Şeridini Güncelle
                LblAlt.Text = $"{_altM:F1} m";
                LblSpeed.Text = $"{_speedMps:F1} m/s";
                LblHeading.Text = $"{_headingDeg:F0}°";
                LblBattery.Text = _batteryPercent >= 0 ? $"%{_batteryPercent}" : "-- %";
                LblCoords.Text = hasGps ? $"{_lat:F5}°, {_lon:F5}°" : "-- , --";

                // 4. Uçuş İzi Noktaları
                List<(double Lat, double Lon)> pointsToSend = new();
                bool sendFull = _forceFullTrack;
                lock (_trackLock)
                {
                    LblTrackCount.Text = $"{_trackPoints.Count} / {MaxTrackPoints}";

                    if (sendFull)
                    {
                        pointsToSend.AddRange(_trackPoints);
                        _forceFullTrack = false;
                    }
                    else if (_totalTrackAdded > _lastReportedTotal)
                    {
                        int count = (int)(_totalTrackAdded - _lastReportedTotal);
                        int start = Math.Max(0, _trackPoints.Count - count);
                        for (int i = start; i < _trackPoints.Count; i++)
                        {
                            pointsToSend.Add(_trackPoints[i]);
                        }
                    }
                    _lastReportedTotal = _totalTrackAdded;
                }

                // 5. Haritaya Gönderilecek JSON Paketi
                object? posObj = null;
                if (hasGps && isFresh)
                {
                    posObj = new
                    {
                        lat = Math.Round(_lat, 7),
                        lon = Math.Round(_lon, 7),
                        hdg = Math.Round(_headingDeg, 1),
                        alt = Math.Round(_altM, 1),
                        spd = Math.Round(_speedMps, 1),
                        bat = Math.Clamp(_batteryPercent, 0, 100),
                        mode = _flightMode
                    };
                }

                if (posObj != null || pointsToSend.Count > 0 || sendFull)
                {
                    var trackList = new List<double[]>();
                    foreach (var pt in pointsToSend)
                    {
                        trackList.Add(new double[] { Math.Round(pt.Lat, 7), Math.Round(pt.Lon, 7) });
                    }

                    var payload = new
                    {
                        pos = posObj,
                        full = sendFull,
                        track = trackList
                    };

                    string json = JsonSerializer.Serialize(payload);
                    string b64 = Convert.ToBase64String(Encoding.UTF8.GetBytes(json));
                    string script = $"(window.gokayMap ? window.gokayMap.update('{b64}') : -1)";

                    await MapWebView.ExecuteScriptAsync(script);
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[DroneMap] Timer tick hatası: {ex.Message}");
            }
            finally
            {
                _isUpdating = false;
            }
        }

        private void SetStatusBadge(string text, string hexColor)
        {
            if (LblStatusBadge.Text != text)
            {
                LblStatusBadge.Text = text;
            }
            try
            {
                var brush = (SolidColorBrush)new BrushConverter().ConvertFromString(hexColor)!;
                if (LblStatusBadge.Foreground != brush)
                {
                    LblStatusBadge.Foreground = brush;
                }
            }
            catch { }
        }

        // ================= TELEMETRİ GÜNCELLEME VE İZ KAYDI =================

        private void OnExternalTelemetryUpdated(DroneGpsTelemetry telem)
        {
            Dispatcher.Invoke(() =>
            {
                ApplyTelemetry(
                    telem.Latitude,
                    telem.Longitude,
                    telem.AltitudeM,
                    telem.HeadingDeg,
                    telem.SpeedMps,
                    telem.BatteryPercent,
                    telem.FlightMode
                );
            });
        }

        private void ApplyTelemetry(double lat, double lon, double altM, double hdgDeg, double spdMps, int batPercent, string mode)
        {
            _lat = lat;
            _lon = lon;
            _altM = altM;
            _headingDeg = hdgDeg;
            _speedMps = spdMps;
            if (batPercent >= 0) _batteryPercent = batPercent;
            if (!string.IsNullOrEmpty(mode)) _flightMode = mode;
            _lastTelemetryUtc = DateTime.UtcNow;

            // Uçuş izine ekle
            if (IsValidCoordinate(lat, lon))
            {
                lock (_trackLock)
                {
                    if (_trackPoints.Count == 0 || DistanceM(_trackPoints[^1].Lat, _trackPoints[^1].Lon, lat, lon) >= MinSpacingM)
                    {
                        _trackPoints.Add((lat, lon));
                        _totalTrackAdded++;
                        if (_trackPoints.Count > MaxTrackPoints)
                        {
                            _trackPoints.RemoveAt(0);
                        }
                    }
                }
            }
        }

        private static bool IsValidCoordinate(double lat, double lon)
        {
            if (!double.IsFinite(lat) || !double.IsFinite(lon)) return false;
            if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
            if (Math.Abs(lat) < 1e-7 && Math.Abs(lon) < 1e-7) return false;
            return true;
        }

        private static double DistanceM(double lat1, double lon1, double lat2, double lon2)
        {
            const double R = 6371000.0;
            double dLat = (lat2 - lat1) * Math.PI / 180.0;
            double dLon = (lon2 - lon1) * Math.PI / 180.0;
            double a = Math.Sin(dLat / 2) * Math.Sin(dLat / 2) +
                       Math.Cos(lat1 * Math.PI / 180.0) * Math.Cos(lat2 * Math.PI / 180.0) *
                       Math.Sin(dLon / 2) * Math.Sin(dLon / 2);
            return 2 * Math.Atan2(Math.Sqrt(a), Math.Sqrt(1 - a)) * R;
        }

        // ================= DOĞRUDAN MAVLINK UDP BAĞLANTISI =================

        private async void BtnConnect_Click(object sender, RoutedEventArgs e)
        {
            if (_isConnectedDirect)
            {
                DisconnectDirectUdp();
                return;
            }

            string host = TxtDomain.Text?.Trim() ?? "127.0.0.1";
            if (!int.TryParse(TxtPort.Text?.Trim(), out int port) || port <= 0 || port > 65535)
            {
                MessageBox.Show("Geçerli bir port numarası giriniz (örn: 14550).", "Uyarı", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                IPAddress[] ips = await Dns.GetHostAddressesAsync(host);
                if (ips.Length == 0) throw new Exception("Sunucu adresi çözümlenemedi.");

                _udpClient?.Dispose();
                _udpClient = new UdpClient();
                _udpClient.Connect(new IPEndPoint(ips[0], port));

                _cts = new CancellationTokenSource();
                _isConnectedDirect = true;

                BtnConnect.Content = "Bağlantıyı Kes";
                BtnConnect.Background = new SolidColorBrush(Color.FromRgb(239, 68, 68));
                SetStatusBadge("BAĞLANDI", "#10B981");

                var token = _cts.Token;
                _ = Task.Run(() => ReceiveDirectUdpLoop(token), token);
                _ = Task.Run(() => SendDirectHeartbeatLoop(token), token);
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Bağlantı kurulamadı: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
                DisconnectDirectUdp();
            }
        }

        private void DisconnectDirectUdp()
        {
            _isConnectedDirect = false;
            try { _cts?.Cancel(); } catch { }
            try { _udpClient?.Close(); _udpClient?.Dispose(); } catch { }
            _udpClient = null;
            _cts = null;

            BtnConnect.Content = "Bağlan";
            BtnConnect.Background = new SolidColorBrush(Color.FromRgb(5, 150, 105));
        }

        private async Task ReceiveDirectUdpLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _isConnectedDirect)
            {
                try
                {
                    if (_udpClient == null) { await Task.Delay(100, token); continue; }

                    var res = await _udpClient.ReceiveAsync(token);
                    using var stream = new MemoryStream(res.Buffer);
                    MAVLinkMessage msg = _parser.ReadPacket(stream);
                    if (msg != null)
                    {
                        Dispatcher.Invoke(() => HandleMavlinkMessage(msg));
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (SocketException)
                {
                    if (token.IsCancellationRequested) break;
                    try { await Task.Delay(200, token); } catch { }
                }
                catch (Exception)
                {
                    if (token.IsCancellationRequested) break;
                    try { await Task.Delay(200, token); } catch { }
                }
            }
        }

        private async Task SendDirectHeartbeatLoop(CancellationToken token)
        {
            var hb = new mavlink_heartbeat_t
            {
                type = (byte)MAV_TYPE.GCS,
                autopilot = (byte)MAV_AUTOPILOT.INVALID,
                base_mode = 0,
                custom_mode = 0,
                system_status = (byte)MAV_STATE.ACTIVE,
                mavlink_version = 3
            };
            byte[] packet = _parser.GenerateMAVLinkPacket20(MAVLINK_MSG_ID.HEARTBEAT, hb);

            // İlk kalp atışını hemen gönder (14550 sunucusu bizi müşteri olarak kaydetsin)
            try
            {
                if (_udpClient != null)
                {
                    await _udpClient.SendAsync(packet, packet.Length);
                }
            }
            catch { }

            while (!token.IsCancellationRequested && _isConnectedDirect)
            {
                try
                {
                    await Task.Delay(1000, token);
                    if (_udpClient != null)
                    {
                        await _udpClient.SendAsync(packet, packet.Length);
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (Exception)
                {
                    if (token.IsCancellationRequested) break;
                }
            }
        }

        private void HandleMavlinkMessage(MAVLinkMessage msg)
        {
            try
            {
                switch ((MAVLINK_MSG_ID)msg.msgid)
                {
                    case MAVLINK_MSG_ID.HEARTBEAT:
                        var hb = (mavlink_heartbeat_t)msg.data;
                        bool isArmed = (hb.base_mode & (byte)MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                        _flightMode = isArmed ? "ARMED" : "DISARMED";
                        break;

                    case MAVLINK_MSG_ID.GLOBAL_POSITION_INT:
                        var pos = (mavlink_global_position_int_t)msg.data;
                        double hdg = (pos.hdg == ushort.MaxValue) ? _headingDeg : pos.hdg / 100.0;
                        ApplyTelemetry(
                            pos.lat / 1e7,
                            pos.lon / 1e7,
                            pos.relative_alt / 1000.0,
                            hdg,
                            _speedMps,
                            _batteryPercent,
                            _flightMode
                        );

                        // Diğer pencereler için de broker'a yayınla
                        DroneTelemetryBroker.Publish(new DroneGpsTelemetry(
                            _lat, _lon, _altM, _headingDeg, _speedMps, _batteryPercent, _flightMode, DateTime.UtcNow
                        ));
                        break;

                    case MAVLINK_MSG_ID.VFR_HUD:
                        var hud = (mavlink_vfr_hud_t)msg.data;
                        _speedMps = hud.groundspeed;
                        _headingDeg = hud.heading;
                        break;

                    case MAVLINK_MSG_ID.SYS_STATUS:
                        var sys = (mavlink_sys_status_t)msg.data;
                        _batteryPercent = sys.battery_remaining;
                        break;
                }
            }
            catch { }
        }

        // ================= KULLANICI KONTROLLERİ VE BUTONLAR =================

        private async void ChkFollow_Checked(object sender, RoutedEventArgs e)
        {
            if (_suppressFollowEvent || !_isMapInitialized) return;
            try { await MapWebView.ExecuteScriptAsync("window.gokayMap ? window.gokayMap.setFollow(true) : -1"); } catch { }
        }

        private async void ChkFollow_Unchecked(object sender, RoutedEventArgs e)
        {
            if (_suppressFollowEvent || !_isMapInitialized) return;
            try { await MapWebView.ExecuteScriptAsync("window.gokayMap ? window.gokayMap.setFollow(false) : -1"); } catch { }
        }

        private async void BtnRecenter_Click(object sender, RoutedEventArgs e)
        {
            _suppressFollowEvent = true;
            ChkFollow.IsChecked = true;
            _suppressFollowEvent = false;

            if (_isMapInitialized)
            {
                try { await MapWebView.ExecuteScriptAsync("window.gokayMap ? window.gokayMap.setFollow(true) : -1"); } catch { }
            }
        }

        private void BtnClearTrack_Click(object sender, RoutedEventArgs e)
        {
            lock (_trackLock)
            {
                _trackPoints.Clear();
                _totalTrackAdded = 0;
                _lastReportedTotal = 0;
            }
            _forceFullTrack = true;
            LblTrackCount.Text = "0 / 500";
        }

        // Katman Değiştiriciler
        private async void BtnTypeRoadmap_Click(object sender, RoutedEventArgs e) => await SwitchMapTypeAsync("roadmap", BtnTypeRoadmap);
        private async void BtnTypeSatellite_Click(object sender, RoutedEventArgs e) => await SwitchMapTypeAsync("satellite", BtnTypeSatellite);
        private async void BtnTypeHybrid_Click(object sender, RoutedEventArgs e) => await SwitchMapTypeAsync("hybrid", BtnTypeHybrid);
        private async void BtnTypeTerrain_Click(object sender, RoutedEventArgs e) => await SwitchMapTypeAsync("terrain", BtnTypeTerrain);

        private async Task SwitchMapTypeAsync(string type, Button activeBtn)
        {
            HighlightMapTypeButton(activeBtn);
            if (_isMapInitialized)
            {
                try { await MapWebView.ExecuteScriptAsync($"window.gokayMap ? window.gokayMap.setMapType('{type}') : -1"); } catch { }
            }
        }

        private void HighlightMapTypeButton(Button active)
        {
            var buttons = new[] { BtnTypeRoadmap, BtnTypeSatellite, BtnTypeHybrid, BtnTypeTerrain };
            foreach (var b in buttons)
            {
                if (b == active)
                {
                    b.Background = new SolidColorBrush(Color.FromRgb(0, 229, 255));
                    b.Foreground = new SolidColorBrush(Color.FromRgb(10, 15, 29));
                }
                else
                {
                    b.Background = new SolidColorBrush(Color.FromRgb(30, 41, 59));
                    b.Foreground = new SolidColorBrush(Color.FromRgb(226, 232, 240));
                }
            }
        }

        // ================= AYARLAR VE YAPILANDIRMA MODALI =================

        private void BtnSettings_Click(object sender, RoutedEventArgs e)
        {
            UpdateConfigUi();
            PanelSettings.Visibility = PanelSettings.Visibility == Visibility.Visible ? Visibility.Collapsed : Visibility.Visible;
        }

        private void BtnCloseConfig_Click(object sender, RoutedEventArgs e)
        {
            PanelSettings.Visibility = Visibility.Collapsed;
        }

        private async void BtnSaveConfig_Click(object sender, RoutedEventArgs e)
        {
            string newKey = EntryApiKey.Text?.Trim() ?? string.Empty;
            string newMapId = EntryMapId.Text?.Trim() ?? string.Empty;

            if (!string.IsNullOrEmpty(newKey) && !Regex.IsMatch(newKey, "^[A-Za-z0-9_\\-]{20,128}$"))
            {
                MessageBox.Show("Lütfen geçerli bir Google Maps API anahtarı giriniz (örn: AIzaSy...).", "Geçersiz Anahtar", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            SaveConfig(newKey, newMapId);
            PanelSettings.Visibility = Visibility.Collapsed;

            _isMapInitialized = false;
            await InitializeMapScriptAsync();
        }

        private void UpdateConfigUi()
        {
            string currentKey = GetApiKey();
            LblMaskedKey.Text = string.IsNullOrEmpty(currentKey) ? "Kayıtlı Anahtar: Yok" : $"Kayıtlı Anahtar: {MaskApiKey(currentKey)}";
            EntryApiKey.Text = currentKey;
            EntryMapId.Text = GetMapId();
        }

        private static string MaskApiKey(string? key)
        {
            if (string.IsNullOrWhiteSpace(key) || key.Length < 10) return string.Empty;
            return $"{key[..6]}...{key[^4..]}";
        }

        // ================= AYAR DEPOLAMA (%APPDATA%/aikamera/maps_config.json) =================

        private static string GetConfigFilePath()
        {
            string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "aikamera");
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            return Path.Combine(dir, "maps_config.json");
        }

        private static string GetApiKey()
        {
            try
            {
                string path = GetConfigFilePath();
                if (File.Exists(path))
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(path));
                    if (doc.RootElement.TryGetProperty("ApiKey", out var k))
                    {
                        string? val = k.GetString();
                        if (!string.IsNullOrWhiteSpace(val)) return val.Trim();
                    }
                }
            }
            catch { }

            return Environment.GetEnvironmentVariable("GOOGLE_MAPS_API_KEY")?.Trim() ?? string.Empty;
        }

        private static string GetMapId()
        {
            try
            {
                string path = GetConfigFilePath();
                if (File.Exists(path))
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(path));
                    if (doc.RootElement.TryGetProperty("MapId", out var m))
                    {
                        string? val = m.GetString();
                        if (!string.IsNullOrWhiteSpace(val)) return val.Trim();
                    }
                }
            }
            catch { }

            return "DEMO_MAP_ID";
        }

        private static void SaveConfig(string apiKey, string mapId)
        {
            try
            {
                string path = GetConfigFilePath();
                var data = new { ApiKey = apiKey, MapId = mapId };
                File.WriteAllText(path, JsonSerializer.Serialize(data, new JsonSerializerOptions { WriteIndented = true }));
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[DroneMap] Config save error: {ex.Message}");
            }
        }
    }
}
