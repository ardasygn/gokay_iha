using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Threading;
using aikamera.motorlar;
using static MAVLink;
using sayfalar;

namespace aikamera
{
    public partial class DroneControlWindow : Window
    {
        private UdpClient _gcsClient;
        private IPEndPoint _serverEndPoint;
        private MavlinkParse _parser = new MavlinkParse();

        private volatile bool _isConnected = false;
        private CancellationTokenSource _cts;

        // KLAVYE UÇUŞ MODU DURUMU
        private volatile bool _isKeyboardModeActive = false;
        private readonly HashSet<Key> _pressedKeys = new HashSet<Key>();

        // MOUSE DURUMLARI
        private volatile short _mousePitch = 0;
        private volatile short _mouseRoll = 0;
        private volatile short _mouseYaw = 0;

        // MOTOR GÜCÜ (GAZ / THROTTLE: 0 - 1000, 500 = %50 Dengeli Hover)
        private short _throttle = 500;
        private volatile bool _updatingSliderProgrammatically = false;
        private DateTime _lastSliderManualInputUtc = DateTime.MinValue;

        //  CANLI GOOGLE MAPS KOORDİNATLARI VE TELEMETRİ DURUMU
        private double _lastLat = 0; // Y Ekseni (Enlem)
        private double _lastLon = 0; // X Ekseni (Boylam)
        private double _lastHeadingDeg = 0;
        private double _lastSpeedMps = 0;
        private int _lastBatteryPercent = -1;
        private int _satellitesVisible = 0;
        private byte _gpsFixType = 0;
        private double? _lidarDistanceM = null;
        private string _activeModule = "NONE";
        private string _controlAuthority = "AUTO_NAV";
        private int _overrideResumeMs = 0;
        private volatile bool _suppressProfileEvent = false;

        // =================  DİNAMİK HAVA AKIŞI & SABİT KALMA MOTORU =================
        private volatile bool _isAutoHoverActive = false; // Akıllı Sabit Kalma Modu Açık mı?
        private float _targetHoverAltitude = 0.0f;       // Kilitlenen Hedef İrtifa (m)
        private float _currentAltitude = 0.0f;           // Anlık İrtifa (m)
        private float _currentClimbRate = 0.0f;          // Dikey Hız (m/s)
        private short _lastActualDroneThrottle = 500;     // Drone'un o an havada kalmak için harcadığı gerçek güç (0-1000)

        // ================= BAĞLANTI SAĞLIĞI / GÜVENLİK AYARLARI =================
        private const int DNS_TIMEOUT_MS = 5000;
        private const double TELEMETRY_WATCHDOG_TIMEOUT_SECONDS = 3.0;
        private const int MAX_CONSECUTIVE_SEND_ERRORS = 15;

        private DateTime _lastTelemetryUtc = DateTime.MinValue;
        private volatile bool _isTelemetryTimedOut = false;
        private volatile bool _watchdogAlertShown = false;
        private int _consecutiveManualSendErrors = 0;
        private int _consecutiveHeartbeatSendErrors = 0;
        private volatile bool _connectionLossHandled = false;

        // BUTON RENK FIRÇALARI
        private readonly Brush _defaultMovementBrush = new SolidColorBrush((Color)ColorConverter.ConvertFromString("#4F46E5"));
        private readonly Brush _activeMovementBrush = new SolidColorBrush((Color)ColorConverter.ConvertFromString("#312E81"));
        private readonly Brush _defaultSecondaryBrush = new SolidColorBrush((Color)ColorConverter.ConvertFromString("#FFFFFF"));
        private readonly Brush _activeSecondaryBrush = new SolidColorBrush((Color)ColorConverter.ConvertFromString("#CBD5E1"));

        public DroneControlWindow()
        {
            InitializeComponent();

            Application.Current.DispatcherUnhandledException += App_DispatcherUnhandledException;
            AppDomain.CurrentDomain.UnhandledException += AppDomain_UnhandledException;
            TaskScheduler.UnobservedTaskException += TaskScheduler_UnobservedTaskException;

            this.Deactivated += Window_Deactivated;
            this.PreviewMouseUp += (s, e) => ResetMouseInputs();
            this.MouseLeave += (s, e) => ResetMouseInputs();

            InitializeConnectionProfileSelector();
            ConnectionProfileManager.ActiveProfileChanged += OnActiveProfileChanged;
            ResetTelemetryUiToDefault();
        }

        private void InitializeConnectionProfileSelector()
        {
            _suppressProfileEvent = true;
            try
            {
                if (CmbConnectionProfile != null)
                {
                    CmbConnectionProfile.ItemsSource = ConnectionProfileManager.Profiles;
                    var active = ConnectionProfileManager.ActiveProfile;
                    CmbConnectionProfile.SelectedItem = active;
                    TxtDomain.Text = active.Host;
                    TxtPort.Text = active.MavlinkPort.ToString(CultureInfo.InvariantCulture);
                }
            }
            finally
            {
                _suppressProfileEvent = false;
            }
        }

        private void OnActiveProfileChanged(ConnectionProfile profile)
        {
            Dispatcher.Invoke(() =>
            {
                _suppressProfileEvent = true;
                try
                {
                    if (CmbConnectionProfile != null)
                    {
                        CmbConnectionProfile.SelectedItem = profile;
                    }
                    if (!_isConnected)
                    {
                        TxtDomain.Text = profile.Host;
                        TxtPort.Text = profile.MavlinkPort.ToString(CultureInfo.InvariantCulture);
                    }
                }
                finally
                {
                    _suppressProfileEvent = false;
                }
            });
        }

        private void CmbConnectionProfile_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            if (_suppressProfileEvent) return;
            if (CmbConnectionProfile?.SelectedItem is ConnectionProfile selected)
            {
                ConnectionProfileManager.SelectProfile(selected.Kind);
            }
        }

        // ================= 1. BAĞLANTI YÖNETİMİ =================
        private async void BtnConnect_Click(object sender, RoutedEventArgs e)
        {
            if (_isConnected)
            {
                Disconnect();
                return;
            }

            try
            {
                BtnConnect.IsEnabled = false;

                string domain = TxtDomain?.Text?.Trim();
                if (string.IsNullOrWhiteSpace(domain))
                {
                    MessageBox.Show("Lütfen geçerli bir domain/IP adresi girin.", "Geçersiz Adres", MessageBoxButton.OK, MessageBoxImage.Warning);
                    return;
                }

                if (!int.TryParse(TxtPort?.Text?.Trim(), out int port) || port < 1 || port > 65535)
                {
                    MessageBox.Show("Lütfen 1-65535 arasında geçerli bir port numarası girin.", "Geçersiz Port", MessageBoxButton.OK, MessageBoxImage.Warning);
                    return;
                }

                var dnsTask = Dns.GetHostAddressesAsync(domain);
                var winner = await Task.WhenAny(dnsTask, Task.Delay(DNS_TIMEOUT_MS));
                if (winner != dnsTask)
                {
                    throw new TimeoutException($"'{domain}' adresi çözümlenemedi.");
                }

                IPAddress[] ips = await dnsTask;
                if (ips == null || ips.Length == 0) throw new Exception("IP adresi bulunamadı.");

                _serverEndPoint = new IPEndPoint(ips[0], port);

                _gcsClient?.Dispose();
                _gcsClient = new UdpClient();
                _gcsClient.Connect(_serverEndPoint);

                _cts = new CancellationTokenSource();
                var token = _cts.Token;
                token.Register(() => { try { _gcsClient?.Close(); } catch { } });

                _isConnected = true;
                _isAutoHoverActive = false;
                _connectionLossHandled = false;
                _isTelemetryTimedOut = false;
                _watchdogAlertShown = false;
                _consecutiveManualSendErrors = 0;
                _consecutiveHeartbeatSendErrors = 0;
                _lastTelemetryUtc = DateTime.UtcNow;
                _lastSliderManualInputUtc = DateTime.MinValue;
                if (BannerWatchdogAlert != null) BannerWatchdogAlert.Visibility = Visibility.Collapsed;
                _throttle = 500;
                if (SliderThrottle != null)
                {
                    _updatingSliderProgrammatically = true;
                    SliderThrottle.Value = 500;
                    _updatingSliderProgrammatically = false;
                }
                if (LblThrottleVal != null) LblThrottleVal.Text = "%50";

                BtnConnect.Content = "Bağlantıyı Kes";
                BtnConnect.Background = new SolidColorBrush(Color.FromRgb(239, 68, 68));
                LedStatus.Fill = new SolidColorBrush(Color.FromRgb(34, 197, 94));
                TxtStatus.Text = "Bağlandı (Aktif)";
                PillDurum.Background = new SolidColorBrush(Color.FromRgb(240, 253, 244));
                PillDurum.BorderBrush = new SolidColorBrush(Color.FromRgb(220, 252, 231));
                TxtStatus.Foreground = new SolidColorBrush(Color.FromRgb(21, 128, 61));

                SetKeyboardMode(true);

                _ = Task.Run(() => ReceiveTelemetryLoop(token));
                _ = Task.Run(() => SendHeartbeatLoop(token));
                _ = Task.Run(() => SendManualControlLoop(token));
                _ = Task.Run(() => MonitorConnectionLoop(token));
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Bağlantı hatası: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
                SafeCleanupAfterFailedConnect();
            }
            finally
            {
                BtnConnect.IsEnabled = true;
            }
        }

        private void SafeCleanupAfterFailedConnect()
        {
            try { _isConnected = false; _cts?.Cancel(); _gcsClient?.Close(); } catch { }
        }

        private void Disconnect()
        {
            try { _isConnected = false; _isAutoHoverActive = false; _isTelemetryTimedOut = false; _watchdogAlertShown = false; _cts?.Cancel(); _gcsClient?.Close(); }
            catch (Exception ex) { System.Diagnostics.Debug.WriteLine($"[Disconnect Hatası] {ex.Message}"); }
            finally
            {
                try
                {
                    BtnConnect.Content = "📡 Bağlan";
                    BtnConnect.Background = new SolidColorBrush(Color.FromRgb(16, 185, 129));
                    LedStatus.Fill = new SolidColorBrush(Color.FromRgb(239, 68, 68));
                    TxtStatus.Text = "Bağlantı Yok";
                    PillDurum.Background = new SolidColorBrush(Color.FromRgb(254, 242, 242));
                    PillDurum.BorderBrush = new SolidColorBrush(Color.FromRgb(254, 226, 226));
                    TxtStatus.Foreground = new SolidColorBrush(Color.FromRgb(153, 27, 27));
                    ResetTelemetryUiToDefault();
                }
                catch { }

                SetKeyboardMode(false);
                ResetMouseInputs();
            }
        }

        private void ResetTelemetryUiToDefault()
        {
            _lastLat = 0;
            _lastLon = 0;
            _lastHeadingDeg = 0;
            _lastSpeedMps = 0;
            _lastBatteryPercent = -1;
            _satellitesVisible = 0;
            _gpsFixType = 0;
            _lidarDistanceM = null;
            _currentAltitude = 0;
            _currentClimbRate = 0;

            if (LblAlt != null) LblAlt.Text = "0.0 m";
            if (LblSpeed != null) LblSpeed.Text = "0.0 m/s";
            if (LblBattery != null) LblBattery.Text = "%0 (0.0 V)";
            if (LblMode != null)
            {
                LblMode.Text = "BEKLENİYOR";
                LblMode.Foreground = new SolidColorBrush(Color.FromRgb(239, 68, 68));
            }
            if (LblSatellites != null) LblSatellites.Text = "0";
            if (LblLidar != null) LblLidar.Text = "VERİ YOK";
            if (LblGpsLat != null) LblGpsLat.Text = "0.000000°";
            if (LblGpsLon != null) LblGpsLon.Text = "0.000000°";
            if (LblGpsStatus != null)
            {
                LblGpsStatus.Text = "GPS BEKLENİYOR";
                LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(217, 119, 6));
            }
            if (BannerWatchdogAlert != null) BannerWatchdogAlert.Visibility = Visibility.Collapsed;
            UpdateActiveModuleBadge("NONE");
            UpdateControlAuthorityBadge("AUTO_NAV", 0);
        }

        private void UpdateControlAuthorityBadge(string authority, int resumeMs)
        {
            _controlAuthority = string.IsNullOrWhiteSpace(authority) ? "AUTO_NAV" : authority.Trim().ToUpperInvariant();
            _overrideResumeMs = Math.Max(0, resumeMs);
            if (TxtControlAuthority == null || BadgeControlAuthority == null) return;

            switch (_controlAuthority)
            {
                case "EXT_YKI":
                    TxtControlAuthority.Text = _overrideResumeMs > 0
                        ? $"⚠ HARİCİ KONTROL (YKI) • NAV {(_overrideResumeMs / 1000.0):F1}s"
                        : "⚠ HARİCİ KONTROL (YKI)";
                    BadgeControlAuthority.Background = new SolidColorBrush(Color.FromRgb(254, 243, 199));
                    BadgeControlAuthority.BorderBrush = new SolidColorBrush(Color.FromRgb(245, 158, 11));
                    TxtControlAuthority.Foreground = new SolidColorBrush(Color.FromRgb(180, 83, 9));
                    break;
                case "MANUAL":
                    TxtControlAuthority.Text = "KONTROL: MANUEL (YKI)";
                    BadgeControlAuthority.Background = new SolidColorBrush(Color.FromRgb(219, 234, 254));
                    BadgeControlAuthority.BorderBrush = new SolidColorBrush(Color.FromRgb(96, 165, 250));
                    TxtControlAuthority.Foreground = new SolidColorBrush(Color.FromRgb(29, 78, 216));
                    break;
                case "COLLISION":
                    TxtControlAuthority.Text = "🛡 ENGEL KAÇINMA AKTİF";
                    BadgeControlAuthority.Background = new SolidColorBrush(Color.FromRgb(254, 226, 226));
                    BadgeControlAuthority.BorderBrush = new SolidColorBrush(Color.FromRgb(248, 113, 113));
                    TxtControlAuthority.Foreground = new SolidColorBrush(Color.FromRgb(185, 28, 28));
                    break;
                case "FAILSAFE":
                    TxtControlAuthority.Text = "⛔ FAILSAFE DEVRADA";
                    BadgeControlAuthority.Background = new SolidColorBrush(Color.FromRgb(254, 202, 202));
                    BadgeControlAuthority.BorderBrush = new SolidColorBrush(Color.FromRgb(220, 38, 38));
                    TxtControlAuthority.Foreground = new SolidColorBrush(Color.FromRgb(153, 27, 27));
                    break;
                default:
                    TxtControlAuthority.Text = "KONTROL: OTONOM NAV";
                    BadgeControlAuthority.Background = new SolidColorBrush(Color.FromRgb(236, 253, 245));
                    BadgeControlAuthority.BorderBrush = new SolidColorBrush(Color.FromRgb(110, 231, 183));
                    TxtControlAuthority.Foreground = new SolidColorBrush(Color.FromRgb(4, 120, 87));
                    break;
            }
        }

        private void UpdateActiveModuleBadge(string module)
        {
            _activeModule = string.IsNullOrWhiteSpace(module) ? "NONE" : module.ToUpperInvariant();
            if (TxtActiveModule == null || BadgeActiveModule == null) return;

            TxtActiveModule.Text = $"MODÜL: {_activeModule}";
            switch (_activeModule)
            {
                case "MODE1":
                    BadgeActiveModule.Background = new SolidColorBrush(Color.FromRgb(219, 234, 254));
                    BadgeActiveModule.BorderBrush = new SolidColorBrush(Color.FromRgb(147, 197, 253));
                    TxtActiveModule.Foreground = new SolidColorBrush(Color.FromRgb(29, 78, 216));
                    break;
                case "MODE2":
                    BadgeActiveModule.Background = new SolidColorBrush(Color.FromRgb(254, 243, 199));
                    BadgeActiveModule.BorderBrush = new SolidColorBrush(Color.FromRgb(252, 211, 77));
                    TxtActiveModule.Foreground = new SolidColorBrush(Color.FromRgb(180, 83, 9));
                    break;
                case "MODE3":
                    BadgeActiveModule.Background = new SolidColorBrush(Color.FromRgb(209, 250, 229));
                    BadgeActiveModule.BorderBrush = new SolidColorBrush(Color.FromRgb(110, 231, 183));
                    TxtActiveModule.Foreground = new SolidColorBrush(Color.FromRgb(4, 120, 87));
                    break;
                default:
                    BadgeActiveModule.Background = new SolidColorBrush(Color.FromRgb(241, 245, 249));
                    BadgeActiveModule.BorderBrush = new SolidColorBrush(Color.FromRgb(203, 213, 225));
                    TxtActiveModule.Foreground = new SolidColorBrush(Color.FromRgb(71, 85, 105));
                    break;
            }
        }

        // ================= 2. KLAVYE MODU =================
        private void BtnToggleKeyboard_Click(object sender, RoutedEventArgs e)
        {
            SetKeyboardMode(!_isKeyboardModeActive);
        }

        private void SetKeyboardMode(bool active)
        {
            _isKeyboardModeActive = active;
            try
            {
                if (_isKeyboardModeActive)
                {
                    BtnToggleKeyboard.Content = "🎮 Klavye Modu: AÇIK";
                    BtnToggleKeyboard.Background = new SolidColorBrush(Color.FromRgb(99, 102, 241));
                    this.Focus();
                }
                else
                {
                    BtnToggleKeyboard.Content = "🎮 Klavye Modu: KAPALI";
                    BtnToggleKeyboard.Background = new SolidColorBrush(Color.FromRgb(100, 116, 139));
                }
            }
            catch { }
            lock (_pressedKeys) { _pressedKeys.Clear(); }
        }

        private void Window_MouseDown(object sender, MouseButtonEventArgs e)
        {
            if (_isKeyboardModeActive) this.Focus();
        }

        private void Window_Deactivated(object sender, EventArgs e)
        {
            lock (_pressedKeys) { _pressedKeys.Clear(); }
            ResetMouseInputs();
        }

        private void ResetMouseInputs()
        {
            _mousePitch = 0; _mouseRoll = 0; _mouseYaw = 0;
        }

        // ================= 3. KLAVYE BASMA / BIRAKMA =================
        private void Window_PreviewKeyDown(object sender, KeyEventArgs e)
        {
            if (e.OriginalSource is System.Windows.Controls.TextBox) return;

            if (_isKeyboardModeActive)
            {
                if (e.Key == Key.W || e.Key == Key.S || e.Key == Key.A || e.Key == Key.D ||
                    e.Key == Key.Q || e.Key == Key.E || e.Key == Key.LeftShift || e.Key == Key.LeftCtrl ||
                    e.Key == Key.Up || e.Key == Key.Down || e.Key == Key.Space)
                {
                    e.Handled = true;
                }

                lock (_pressedKeys) { _pressedKeys.Add(e.Key); }
            }
        }

        private void Window_PreviewKeyUp(object sender, KeyEventArgs e)
        {
            if (e.OriginalSource is System.Windows.Controls.TextBox) return;
            lock (_pressedKeys) { _pressedKeys.Remove(e.Key); }
        }

        // ================= 4. KESİNTİSİZ KUMANDA & DİNAMİK HAVA AKIŞI DÖNGÜSÜ =================
        private async Task SendManualControlLoop(CancellationToken token)
        {
            while (_isConnected && !token.IsCancellationRequested)
            {
                try
                {
                    short pitch = 0;
                    short roll = 0;
                    short yaw = 0;
                    bool throttleChanged = false;
                    bool shiftOrUpPressed = false;
                    bool ctrlOrDownPressed = false;

                    bool wPressed, sPressed, aPressed, dPressed, qPressed, ePressed, spacePressed;

                    lock (_pressedKeys)
                    {
                        wPressed = _pressedKeys.Contains(Key.W);
                        sPressed = _pressedKeys.Contains(Key.S);
                        aPressed = _pressedKeys.Contains(Key.A);
                        dPressed = _pressedKeys.Contains(Key.D);
                        qPressed = _pressedKeys.Contains(Key.Q);
                        ePressed = _pressedKeys.Contains(Key.E);
                        spacePressed = _pressedKeys.Contains(Key.Space);

                        if (_isKeyboardModeActive)
                        {
                            // Kullanıcı bir yön tuşuna basarsa otomatik sabit kalmayı devre dışı bırak
                            if (wPressed || sPressed || aPressed || dPressed || qPressed || ePressed)
                            {
                                _isAutoHoverActive = false;
                            }

                            if (wPressed) pitch = 600;
                            else if (sPressed) pitch = -600;

                            if (aPressed) roll = -600;
                            else if (dPressed) roll = 600;

                            if (qPressed) yaw = -600;
                            else if (ePressed) yaw = 600;

                            shiftOrUpPressed = _pressedKeys.Contains(Key.LeftShift) || _pressedKeys.Contains(Key.Up);
                            ctrlOrDownPressed = _pressedKeys.Contains(Key.LeftCtrl) || _pressedKeys.Contains(Key.Down);

                            // Manuel Gaz Değişimi (Kullanıcı kendi gaz verirse Auto-Hover kapanır)
                            if (shiftOrUpPressed)
                            {
                                _isAutoHoverActive = false;
                                _throttle = (short)Math.Min(1000, Math.Max((int)_throttle, 500) + 25);
                                _lastSliderManualInputUtc = DateTime.UtcNow;
                                throttleChanged = true;
                            }
                            else if (ctrlOrDownPressed)
                            {
                                _isAutoHoverActive = false;
                                _throttle = (short)Math.Max(0, Math.Min((int)_throttle, 500) - 25);
                                _lastSliderManualInputUtc = DateTime.UtcNow;
                                throttleChanged = true;
                            }

                            // SPACE: Akıllı Sabit Kalmayı Tetikle
                            if (spacePressed)
                            {
                                TriggerAutoHoverInternal();
                                throttleChanged = true;
                            }
                        }
                    }

                    //  DİNAMİK HAVA AKIŞI / RÜZGAR MOTOR GÜCÜ HESAPLAYICI (AUTO-HOVER AKTİFKEN)
                    if (_isAutoHoverActive)
                    {
                        pitch = 0; roll = 0; yaw = 0;

                        // İrtifa Farkı (Hedef - Anlık)
                        float altError = _targetHoverAltitude - _currentAltitude;

                        // Rüzgar ve hava akışına karşı motor gücü düzeltmesi (P-D Dengeleyici)
                        // Drone düşüyorsa gazı arttırır, yükseliyorsa kısar
                        short correction = (short)((altError * 90.0f) - (_currentClimbRate * 45.0f));

                        // Temel güç olarak drone'un o an havada kalmak için ihtiyaç duyduğu gerçek güç kullanılır
                        short targetDynamicThrottle = (short)(_lastActualDroneThrottle + correction);

                        _throttle = (short)Math.Clamp((int)targetDynamicThrottle, 200, 850);
                        throttleChanged = true;
                    }

                    // Mouse basılıysa
                    short mp = _mousePitch, mr = _mouseRoll, my = _mouseYaw;
                    if (mp != 0) { pitch = mp; _isAutoHoverActive = false; }
                    if (mr != 0) { roll = mr; _isAutoHoverActive = false; }
                    if (my != 0) { yaw = my; _isAutoHoverActive = false; }

                    // Kullanıcı SliderThrottle'ı fareyle sürüklüyorsa veya son 1.0 saniye içinde değiştirdiyse aktif kabul et
                    bool sliderRecentlyChanged = (DateTime.UtcNow - _lastSliderManualInputUtc).TotalMilliseconds < 1000.0;
                    bool sliderActive = sliderRecentlyChanged && Math.Abs(_throttle - 500) > 35;

                    // Kullanıcı gaz tuşlarını (Shift/Ctrl) ve Slider'ı bıraktığında 1.0sn sonra gazı %50 (500) denge noktasına geri çek
                    // Böylece drone yeni irtifasında kalır ve otonom algoritma kaldığı yerden yeni rotayla devam eder!
                    if (!shiftOrUpPressed && !ctrlOrDownPressed && !sliderRecentlyChanged && !_isAutoHoverActive && _throttle != 500)
                    {
                        _throttle = 500;
                        throttleChanged = true;
                    }

                    // UI Güncellemeleri
                    try
                    {
                        Dispatcher.Invoke(() =>
                        {
                            if (SliderThrottle != null && SliderThrottle.IsMouseCaptureWithin)
                            {
                                _lastSliderManualInputUtc = DateTime.UtcNow;
                                sliderActive = Math.Abs(_throttle - 500) > 35;
                            }

                            if (throttleChanged && SliderThrottle != null && !SliderThrottle.IsMouseCaptureWithin)
                            {
                                _updatingSliderProgrammatically = true;
                                SliderThrottle.Value = _throttle;
                                _updatingSliderProgrammatically = false;
                            }

                            if (wtusu != null) wtusu.Background = (wPressed || mp > 0) ? _activeMovementBrush : _defaultMovementBrush;
                            if (stusu != null) stusu.Background = (sPressed || mp < 0) ? _activeMovementBrush : _defaultMovementBrush;
                            if (atusu != null) atusu.Background = (aPressed || mr < 0) ? _activeMovementBrush : _defaultMovementBrush;
                            if (dtusu != null) dtusu.Background = (dPressed || mr > 0) ? _activeMovementBrush : _defaultMovementBrush;

                            if (qtusu != null) qtusu.Background = (qPressed || my < 0) ? _activeSecondaryBrush : _defaultSecondaryBrush;
                            if (etusu != null) etusu.Background = (ePressed || my > 0) ? _activeSecondaryBrush : _defaultSecondaryBrush;

                            // Sabit Kalma modundaysa buton yeşil parlasın
                            if (spacetusu != null)
                            {
                                spacetusu.Background = _isAutoHoverActive
                                    ? new SolidColorBrush(Color.FromRgb(16, 185, 129))
                                    : (spacePressed ? _activeSecondaryBrush : _defaultSecondaryBrush);
                            }
                        });
                    }
                    catch { }

                    // Pilotun aktif olarak hangi kontrolleri kullandığını bitmask olarak kodla:
                    // bit 0 (1)  : Yön / Yaw (WASD / QE / Mouse D-Pad)
                    // bit 1 (2)  : Yüksel / Gaz Artır (LeftShift / Up)
                    // bit 2 (4)  : Alçal / Gaz Azalt (LeftCtrl / Down)
                    // bit 3 (8)  : Sabit Kal (Auto-Hover / Space)
                    // bit 4 (16) : Throttle Slider (Motor Gücü Çubuğu) aktif
                    ushort buttonsMask = 0;
                    if (pitch != 0 || roll != 0 || yaw != 0) buttonsMask |= 1;
                    if (shiftOrUpPressed) buttonsMask |= 2;
                    if (ctrlOrDownPressed) buttonsMask |= 4;
                    if (_isAutoHoverActive) buttonsMask |= 8;
                    if (sliderActive) buttonsMask |= 16;

                    // Watchdog zaman aşımında manuel TX kesinlikle durdurulur (<= 3.0s)
                    if (_isTelemetryTimedOut || (DateTime.UtcNow - _lastTelemetryUtc).TotalSeconds >= TELEMETRY_WATCHDOG_TIMEOUT_SECONDS)
                    {
                        _isTelemetryTimedOut = true;
                        _isAutoHoverActive = false;
                        ResetMouseInputs();
                        try { await Task.Delay(100, token); } catch (OperationCanceledException) { break; }
                        continue;
                    }

                    // MAVLink MANUAL_CONTROL Paketini Gönder
                    if (_gcsClient != null)
                    {
                        var manualCtrl = new mavlink_manual_control_t
                        {
                            target = 1,
                            x = pitch,
                            y = roll,
                            z = _throttle,
                            r = yaw,
                            buttons = buttonsMask
                        };

                        byte[] packet = _parser.GenerateMAVLinkPacket20(MAVLINK_MSG_ID.MANUAL_CONTROL, manualCtrl);
                        await _gcsClient.SendAsync(packet, packet.Length);
                    }

                    _consecutiveManualSendErrors = 0;
                }
                catch (OperationCanceledException) { break; }
                catch (ObjectDisposedException) { break; }
                catch (SocketException sockEx)
                {
                    _consecutiveManualSendErrors++;
                    if (_consecutiveManualSendErrors >= MAX_CONSECUTIVE_SEND_ERRORS)
                        TriggerConnectionLost($"Kumanda gönderim hatası ({sockEx.SocketErrorCode})");
                }
                catch (Exception)
                {
                    _consecutiveManualSendErrors++;
                    if (_consecutiveManualSendErrors >= MAX_CONSECUTIVE_SEND_ERRORS)
                        TriggerConnectionLost("Kumanda döngü hatası");
                }

                try { await Task.Delay(50, token); }
                catch (OperationCanceledException) { break; }
            }
        }

        // ================= 5. MOUSE İLE BUTONLAR =================
        private void BtnForward_MouseDown(object sender, MouseButtonEventArgs e) => _mousePitch = 600;
        private void BtnBackward_MouseDown(object sender, MouseButtonEventArgs e) => _mousePitch = -600;
        private void BtnLeft_MouseDown(object sender, MouseButtonEventArgs e) => _mouseRoll = -600;
        private void BtnRight_MouseDown(object sender, MouseButtonEventArgs e) => _mouseRoll = 600;
        private void BtnYawLeft_MouseDown(object sender, MouseButtonEventArgs e) => _mouseYaw = -600;
        private void BtnYawRight_MouseDown(object sender, MouseButtonEventArgs e) => _mouseYaw = 600;

        private void BtnStick_MouseUp(object sender, MouseButtonEventArgs e) => ResetMouseInputs();
        private void BtnStick_MouseUp(object sender, MouseEventArgs e) => ResetMouseInputs();

        // HOVER (SABİT KAL) BUTONUNA TIKLANDIĞINDA
        private async void BtnHover_Click(object sender, RoutedEventArgs e)
        {
            TriggerAutoHoverInternal();
            // Drone'un otopilotuna da LOITER (Konum Kilitleme) modu gönder
            await SetFlightMode(5);
        }

        // AKILLI SABİT KALMA TETİKLEYİCİSİ
        private void TriggerAutoHoverInternal()
        {
            ResetMouseInputs();
            _isAutoHoverActive = true;
            _targetHoverAltitude = _currentAltitude; // O anki irtifayı hedef olarak kilitle

            // O anki gerçek hava koşulunda harcanan motor gücünü başlangıç değeri yap
            _throttle = _lastActualDroneThrottle > 100 ? _lastActualDroneThrottle : (short)500;

            if (SliderThrottle != null)
                SliderThrottle.Value = _throttle;
        }

        // ================= 6. TELEMETRİ ALMA (HAVA AKIŞI & MOTOR GÜCÜNÜ ÖĞRENİR) =================
        private async Task ReceiveTelemetryLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _isConnected)
            {
                try
                {
                    if (_gcsClient == null) { await Task.Delay(100, token); continue; }

                    var result = await _gcsClient.ReceiveAsync();
                    using (var stream = new MemoryStream(result.Buffer))
                    {
                        MAVLinkMessage msg = _parser.ReadPacket(stream);
                        if (msg != null)
                        {
                            Dispatcher.Invoke(() => HandleMavlinkMessage(msg));
                        }
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (ObjectDisposedException) { break; }
                catch (SocketException)
                {
                    if (token.IsCancellationRequested) break;
                    try { await Task.Delay(200, token); } catch (OperationCanceledException) { break; }
                }
                catch (Exception)
                {
                    if (token.IsCancellationRequested) break;
                    try { await Task.Delay(200, token); } catch (OperationCanceledException) { break; }
                }
            }
        }

        private void HandleMavlinkMessage(MAVLinkMessage msg)
        {
            try
            {
                _lastTelemetryUtc = DateTime.UtcNow;
                if (_isTelemetryTimedOut)
                {
                    _isTelemetryTimedOut = false;
                    _watchdogAlertShown = false;
                    if (BannerWatchdogAlert != null) BannerWatchdogAlert.Visibility = Visibility.Collapsed;
                    PillDurum.Background = new SolidColorBrush(Color.FromRgb(240, 253, 244));
                    PillDurum.BorderBrush = new SolidColorBrush(Color.FromRgb(220, 252, 231));
                    TxtStatus.Foreground = new SolidColorBrush(Color.FromRgb(21, 128, 61));
                    TxtStatus.Text = "Drone Çevrimiçi";
                    LedStatus.Fill = new SolidColorBrush(Color.FromRgb(34, 197, 94));
                }

                switch ((MAVLINK_MSG_ID)msg.msgid)
                {
                    case MAVLINK_MSG_ID.HEARTBEAT:
                        var hb = (mavlink_heartbeat_t)msg.data;
                        bool isArmed = (hb.base_mode & (byte)MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                        LblMode.Text = isArmed ? "ARMED (UÇUŞTA)" : "DISARMED (BEKLEMEDE)";
                        LblMode.Foreground = isArmed ? new SolidColorBrush(Color.FromRgb(2, 132, 199)) : new SolidColorBrush(Color.FromRgb(217, 119, 6));
                        TxtStatus.Text = "Drone Çevrimiçi";
                        LedStatus.Fill = new SolidColorBrush(Color.FromRgb(34, 197, 94));
                        break;

                    case MAVLINK_MSG_ID.GLOBAL_POSITION_INT:
                        var pos = (mavlink_global_position_int_t)msg.data;

                        _lastLat = pos.lat / 1e7; // Y Ekseni (Enlem)
                        _lastLon = pos.lon / 1e7; // X Ekseni (Boylam)
                        _currentAltitude = pos.relative_alt / 1000.0f; // İrtifa (m)
                        if (LblAlt != null) LblAlt.Text = $"{_currentAltitude:F1} m";
                        if (LblGpsLat != null) LblGpsLat.Text = $"{_lastLat:F6}°";
                        if (LblGpsLon != null) LblGpsLon.Text = $"{_lastLon:F6}°";
                        if (LblGpsStatus != null && (Math.Abs(_lastLat) > 1e-7 || Math.Abs(_lastLon) > 1e-7) && _gpsFixType < 2)
                        {
                            LblGpsStatus.Text = "Canlı Konum";
                            LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(16, 185, 129));
                        }

                        _lastHeadingDeg = DroneTelemetryBroker.GuardHeading(pos.hdg, _lastHeadingDeg);
                        PublishBrokerSnapshot();
                        break;

                    case MAVLINK_MSG_ID.GPS_RAW_INT:
                        var gps = (mavlink_gps_raw_int_t)msg.data;
                        _satellitesVisible = gps.satellites_visible;
                        _gpsFixType = gps.fix_type;
                        if (LblSatellites != null) LblSatellites.Text = _satellitesVisible.ToString(CultureInfo.InvariantCulture);
                        if (LblGpsStatus != null)
                        {
                            if (gps.fix_type >= 4)
                            {
                                LblGpsStatus.Text = "RTK FIX";
                                LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(16, 185, 129));
                            }
                            else if (gps.fix_type == 3)
                            {
                                LblGpsStatus.Text = "3D FIX";
                                LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(16, 185, 129));
                            }
                            else if (gps.fix_type == 2)
                            {
                                LblGpsStatus.Text = "2D FIX";
                                LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(2, 132, 199));
                            }
                            else
                            {
                                LblGpsStatus.Text = "GPS BEKLENİYOR";
                                LblGpsStatus.Foreground = new SolidColorBrush(Color.FromRgb(217, 119, 6));
                            }
                        }
                        if (gps.yaw != 0 && gps.yaw != ushort.MaxValue && gps.yaw <= 36000)
                        {
                            _lastHeadingDeg = gps.yaw / 100.0;
                        }
                        break;

                    case MAVLINK_MSG_ID.DISTANCE_SENSOR:
                        var dist = (mavlink_distance_sensor_t)msg.data;
                        if (dist.current_distance > 0 && dist.current_distance < ushort.MaxValue &&
                            (dist.max_distance == 0 || dist.current_distance <= dist.max_distance))
                        {
                            _lidarDistanceM = dist.current_distance / 100.0;
                            if (LblLidar != null) LblLidar.Text = $"{_lidarDistanceM.Value:F2} m";
                        }
                        else
                        {
                            _lidarDistanceM = null;
                            if (LblLidar != null) LblLidar.Text = "VERİ YOK";
                        }
                        break;

                    case MAVLINK_MSG_ID.NAMED_VALUE_INT:
                        var nvi = (mavlink_named_value_int_t)msg.data;
                        string nviName = Encoding.ASCII.GetString(nvi.name ?? Array.Empty<byte>());
                        if (DroneTelemetryBroker.TryParseActiveModuleFromNamedValue(nviName, nvi.value, out string namedModule))
                        {
                            UpdateActiveModuleBadge(namedModule);
                            PublishBrokerSnapshot();
                        }
                        break;

                    case MAVLINK_MSG_ID.STATUSTEXT:
                        var st = (mavlink_statustext_t)msg.data;
                        string statusText = Encoding.ASCII.GetString(st.text ?? Array.Empty<byte>());
                        bool brokerUpdated = false;
                        if (DroneTelemetryBroker.TryParseActiveModuleFromStatusText(statusText, out string statusModule))
                        {
                            UpdateActiveModuleBadge(statusModule);
                            brokerUpdated = true;
                        }
                        if (DroneTelemetryBroker.TryParseControlAuthorityFromStatusText(statusText, out string ctrlAuth, out int resumeMs))
                        {
                            UpdateControlAuthorityBadge(ctrlAuth, resumeMs);
                            brokerUpdated = true;
                        }
                        if (brokerUpdated)
                        {
                            PublishBrokerSnapshot();
                        }
                        break;

                    case MAVLINK_MSG_ID.VFR_HUD:
                        var hud = (mavlink_vfr_hud_t)msg.data;
                        _lastSpeedMps = hud.groundspeed;
                        if (hud.heading >= 0 && hud.heading <= 360)
                        {
                            _lastHeadingDeg = hud.heading;
                        }
                        LblSpeed.Text = $"{hud.groundspeed:F1} m/s";
                        _currentClimbRate = hud.climb; // Anlık Tırmanma/Düşme Hızı (m/s)

                        //  DRONE'UN O ANKİ HAVA KOŞULLARINDA HARCADIĞI GERÇEK MOTOR GÜCÜNÜ ÖĞREN:
                        if (hud.throttle > 0)
                        {
                            _lastActualDroneThrottle = (short)(hud.throttle * 10); // %45 -> 450
                        }
                        break;

                    case MAVLINK_MSG_ID.SYS_STATUS:
                        var sys = (mavlink_sys_status_t)msg.data;
                        int pct = Math.Max(0, (int)sys.battery_remaining);
                        _lastBatteryPercent = pct;
                        LblBattery.Text = $"%{pct} ({sys.voltage_battery / 1000.0:F1} V)";
                        break;
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine($"[Mesaj Hatası] {ex.Message}");
            }
        }

        private void PublishBrokerSnapshot()
        {
            DroneTelemetryBroker.Publish(new DroneGpsTelemetry(
                _lastLat,
                _lastLon,
                _currentAltitude,
                _lastHeadingDeg,
                _lastSpeedMps,
                _lastBatteryPercent,
                LblMode?.Text ?? "STANDBY",
                DateTime.UtcNow,
                _satellitesVisible,
                _gpsFixType,
                _lidarDistanceM,
                _activeModule,
                _controlAuthority,
                _overrideResumeMs
            ));
        }

        private async Task SendHeartbeatLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _isConnected)
            {
                try
                {
                    if (_gcsClient != null)
                    {
                        var hb = new mavlink_heartbeat_t
                        {
                            type = (byte)MAV_TYPE.GCS,
                            autopilot = (byte)MAV_AUTOPILOT.INVALID,
                            system_status = (byte)MAV_STATE.ACTIVE
                        };
                        byte[] packet = _parser.GenerateMAVLinkPacket20(MAVLINK_MSG_ID.HEARTBEAT, hb);
                        await _gcsClient.SendAsync(packet, packet.Length);
                    }

                    _consecutiveHeartbeatSendErrors = 0;
                }
                catch (OperationCanceledException) { break; }
                catch (ObjectDisposedException) { break; }
                catch (SocketException sockEx)
                {
                    _consecutiveHeartbeatSendErrors++;
                    if (_consecutiveHeartbeatSendErrors >= MAX_CONSECUTIVE_SEND_ERRORS)
                        TriggerConnectionLost($"Heartbeat gönderilemiyor ({sockEx.SocketErrorCode})");
                }
                catch (Exception)
                {
                    _consecutiveHeartbeatSendErrors++;
                    if (_consecutiveHeartbeatSendErrors >= MAX_CONSECUTIVE_SEND_ERRORS)
                        TriggerConnectionLost("Heartbeat hatası");
                }

                try { await Task.Delay(1000, token); }
                catch (OperationCanceledException) { break; }
            }
        }

        // ================= 7. İZLEME (<= 3.0s TELEMETRİ WATCHDOG) =================
        private async Task MonitorConnectionLoop(CancellationToken token)
        {
            while (_isConnected && !token.IsCancellationRequested)
            {
                try
                {
                    await Task.Delay(250, token);
                    if (!_isConnected) break;

                    double secondsSinceTelemetry = (DateTime.UtcNow - _lastTelemetryUtc).TotalSeconds;

                    if (secondsSinceTelemetry >= TELEMETRY_WATCHDOG_TIMEOUT_SECONDS)
                    {
                        _isTelemetryTimedOut = true;
                        _isAutoHoverActive = false;
                        ResetMouseInputs();
                        lock (_pressedKeys) { _pressedKeys.Clear(); }

                        if (!_watchdogAlertShown)
                        {
                            _watchdogAlertShown = true;
                            Dispatcher.Invoke(() =>
                            {
                                try
                                {
                                    LedStatus.Fill = new SolidColorBrush(Color.FromRgb(239, 68, 68));
                                    PillDurum.Background = new SolidColorBrush(Color.FromRgb(254, 242, 242));
                                    PillDurum.BorderBrush = new SolidColorBrush(Color.FromRgb(254, 202, 202));
                                    TxtStatus.Foreground = new SolidColorBrush(Color.FromRgb(185, 28, 28));
                                    TxtStatus.Text = "TELEMETRİ WATCHDOG (>3s) — TX DURDU";
                                    if (BannerWatchdogAlert != null)
                                    {
                                        TxtWatchdogAlert.Text = $"⚠️ TELEMETRİ KESİLDİ ({secondsSinceTelemetry:F1}s >= 3.0s): Bağlantı koptu, manuel TX durduruldu!";
                                        BannerWatchdogAlert.Visibility = Visibility.Visible;
                                    }
                                }
                                catch { }
                            });
                        }
                    }
                    else if (secondsSinceTelemetry >= 1.5 && !_isTelemetryTimedOut)
                    {
                        Dispatcher.Invoke(() =>
                        {
                            try
                            {
                                LedStatus.Fill = new SolidColorBrush(Color.FromRgb(234, 179, 8));
                                TxtStatus.Text = $"Sinyal Zayıf ({secondsSinceTelemetry:F1}sn)";
                            }
                            catch { }
                        });
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (Exception ex)
                {
                    System.Diagnostics.Debug.WriteLine($"[İzleme Hatası] {ex.Message}");
                }
            }
        }

        private void TriggerConnectionLost(string reason)
        {
            if (_connectionLossHandled) return;
            _connectionLossHandled = true;

            try
            {
                Dispatcher.Invoke(() =>
                {
                    try { TxtStatus.Text = $"Bağlantı Koptu: {reason}"; } catch { }
                    Disconnect();
                });
            }
            catch { }
            finally
            {
                _connectionLossHandled = false;
            }
        }

        private void SliderThrottle_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            try
            {
                _throttle = (short)SliderThrottle.Value;
                if (LblThrottleVal != null)
                    LblThrottleVal.Text = $"%{(int)(_throttle / 10.0)}";

                if (!_updatingSliderProgrammatically && _isConnected)
                {
                    _isAutoHoverActive = false;
                    _lastSliderManualInputUtc = DateTime.UtcNow;
                }
            }
            catch { }
        }

        // ================= 8. OTONOM KOMUTLAR =================
        private async Task SendCommand(MAV_CMD command, float p1 = 0, float p2 = 0, float p7 = 0)
        {
            if (!_isConnected || _gcsClient == null)
            {
                MessageBox.Show("Drone'a bağlı değilsiniz. Lütfen önce bağlanın.", "Bağlantı Yok", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                var cmd = new mavlink_command_long_t
                {
                    target_system = 1,
                    target_component = 1,
                    command = (ushort)command,
                    param1 = p1,
                    param2 = p2,
                    param7 = p7
                };
                byte[] packet = _parser.GenerateMAVLinkPacket20(MAVLINK_MSG_ID.COMMAND_LONG, cmd);
                await _gcsClient.SendAsync(packet, packet.Length);
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Komut gönderilemedi: {ex.Message}", "Gönderim Hatası", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private async Task SetFlightMode(uint customMode)
        {
            if (!_isConnected || _gcsClient == null) return;
            try
            {
                var cmd = new mavlink_command_long_t
                {
                    target_system = 1,
                    target_component = 1,
                    command = (ushort)MAV_CMD.DO_SET_MODE,
                    param1 = (float)MAV_MODE_FLAG.CUSTOM_MODE_ENABLED,
                    param2 = customMode
                };
                byte[] packet = _parser.GenerateMAVLinkPacket20(MAVLINK_MSG_ID.COMMAND_LONG, cmd);
                await _gcsClient.SendAsync(packet, packet.Length);
            }
            catch { }
        }

        private async void BtnArm_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                _isAutoHoverActive = false;
                await SendCommand(MAV_CMD.COMPONENT_ARM_DISARM, 1, 21196);
            }
            catch { }
        }

        private async void BtnDisarm_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                _isAutoHoverActive = false;
                _lastSliderManualInputUtc = DateTime.MinValue;
                await SendCommand(MAV_CMD.COMPONENT_ARM_DISARM, 0, 21196);
            }
            catch { }
        }

        private async void BtnTakeoff_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                _isAutoHoverActive = false;
                _lastSliderManualInputUtc = DateTime.MinValue;
                await SendCommand(MAV_CMD.TAKEOFF, 0, 0, 10.0f);
            }
            catch { }
        }

        private async void BtnRTL_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                _isAutoHoverActive = false;
                _lastSliderManualInputUtc = DateTime.MinValue;
                await SendCommand(MAV_CMD.RETURN_TO_LAUNCH);
            }
            catch { }
        }

        private async void BtnLand_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                _isAutoHoverActive = false;
                _lastSliderManualInputUtc = DateTime.MinValue;
                await SendCommand(MAV_CMD.LAND);
            }
            catch { }
        }

        private void BtnGeriDon_Click(object sender, RoutedEventArgs e)
        {
            try { this.Close(); } catch { }
        }

        protected override void OnClosed(EventArgs e)
        {
            try
            {
                ConnectionProfileManager.ActiveProfileChanged -= OnActiveProfileChanged;
                Disconnect();
            }
            catch { }
            finally { base.OnClosed(e); }
        }

        //  GOOGLE MAPS'TE AÇ BUTONU
        private void BtnGoogleMaps_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                // Koordinatları nokta formatında tarayıcıya yollar
                string latStr = _lastLat.ToString("F6", System.Globalization.CultureInfo.InvariantCulture);
                string lonStr = _lastLon.ToString("F6", System.Globalization.CultureInfo.InvariantCulture);

                string url = $"https://www.google.com/maps?q={latStr},{lonStr}";

                System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo
                {
                    FileName = url,
                    UseShellExecute = true
                });
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Harita açılamadı: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }



        // ================= 9. GLOBAL HATA YAKALAYICILAR =================
        private void App_DispatcherUnhandledException(object sender, DispatcherUnhandledExceptionEventArgs e)
        {
            try { MessageBox.Show($"Beklenmeyen bir hata oluştu:\n\n{e.Exception.Message}", "Bilgi", MessageBoxButton.OK, MessageBoxImage.Warning); } catch { }
            e.Handled = true;
        }

        private void AppDomain_UnhandledException(object sender, UnhandledExceptionEventArgs e)
        {
            System.Diagnostics.Debug.WriteLine($"[Kritik Hata] {e.ExceptionObject}");
        }

        private void TaskScheduler_UnobservedTaskException(object sender, UnobservedTaskExceptionEventArgs e)
        {
            e.SetObserved();
        }
    }
}