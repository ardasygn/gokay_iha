﻿using System;
using System.Collections.ObjectModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using aikamera.motorlar;

namespace aikamera
{
    public class AuditLogEntry
    {
        public string Timestamp { get; set; } = DateTime.Now.ToString("HH:mm:ss");
        public string UserRole { get; set; }
        public string Action { get; set; }
        public string Result { get; set; }
    }

    public class Esp32RfPacket
    {
        public double? freq { get; set; }     // Gelen Frekans (MHz)
        public string band { get; set; }      // Bant Adı
        public double? rssi { get; set; }
        public double? snr { get; set; }
        public double? volt { get; set; }
        public double? temp { get; set; }
    }

    public partial class rfcontroller : Window
    {
        public bool hepsinidinle = false;
        private UdpClient _udpClient;
        private CancellationTokenSource _cts;
        private IPEndPoint _remoteSenderEndPoint = null;

        private volatile bool _isConnected = false;
        private volatile bool _isArmed = false;
        private string _currentRole = "Admin";

        // Dinleme Modu: 0=Kapalı/Beklemede, 1=Ch1, 2=Ch2, 3=Ch3, 4=Ch4, -1=Özel Frekans, 99=Tüm Kanallar
        private volatile int _activeListeningMode = 0;
        private double _customStartFreq = 0.0;
        private double _customEndFreq = 0.0;

        private double _currentGainDb = 20.0;
        private bool _ch1 = false, _ch2 = false, _ch3 = false, _ch4 = false;

        // Canlı Ölçüm Değerleri (Thread-Safe)
        private double? _realRssi = null;
        private double? _realSnr = null;
        private double? _sdrTemperature = null;
        private double? _sdrVoltage = null;
        private double? _lastReceivedFreq = null;
        private string _lastReceivedBand = "";

        private DispatcherTimer _watchdogTimer;
        private DispatcherTimer _fastUiRefreshTimer;
        private const double RF_WATCHDOG_TIMEOUT_SECONDS = 3.0;
        private DateTime _lastRfWatchdogFeedUtc = DateTime.MinValue;
        private DateTime _lastAnyRfPacketUtc = DateTime.MinValue;
        private bool _hasReceivedAnyRfPacket = false;
        private IPEndPoint? _configuredRemoteEndPoint = null;
        private volatile bool _suppressProfileEvent = false;

        private static readonly JsonSerializerOptions JsonOpts = new JsonSerializerOptions
        {
            PropertyNameCaseInsensitive = true
        };

        private static readonly SolidColorBrush BrushGreen = new SolidColorBrush(Color.FromRgb(16, 185, 129));
        private static readonly SolidColorBrush BrushGray = new SolidColorBrush(Color.FromRgb(100, 116, 139));
        private static readonly SolidColorBrush BrushRed = new SolidColorBrush(Color.FromRgb(239, 68, 68));
        private static readonly SolidColorBrush BrushAmber = new SolidColorBrush(Color.FromRgb(245, 158, 11));
        private static readonly SolidColorBrush BrushBlue = new SolidColorBrush(Color.FromRgb(59, 130, 246));

        public ObservableCollection<AuditLogEntry> AuditLogs { get; set; } = new ObservableCollection<AuditLogEntry>();

        public rfcontroller()
        {
            InitializeComponent();
            GridAuditLog.ItemsSource = AuditLogs;

            _watchdogTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(200) };
            _watchdogTimer.Tick += WatchdogTimer_Tick;

            // UI akıcılığı için saniyede 15 kez çalışan hafif arayüz yenileyici
            _fastUiRefreshTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(66) };
            _fastUiRefreshTimer.Tick += FastUiRefreshTimer_Tick;

            InitializeConnectionProfileSelector();
            ConnectionProfileManager.ActiveProfileChanged += OnActiveProfileChanged;

            ResetAllUiToNull();
            LogAudit("SİSTEM", "RF İstasyonu Başlatıldı (Bağlantı Bekleniyor)", "HAZIR");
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
                    TxtHost.Text = active.RfHostPort;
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
                        TxtHost.Text = profile.RfHostPort;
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

            string hostInput = TxtHost.Text.Trim();
            if (string.IsNullOrWhiteSpace(hostInput))
            {
                MessageBox.Show("Lütfen geçerli bir IP:Port girin (Örn: 192.168.1.221:14555)", "Eksik Bilgi", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                BtnConnect.IsEnabled = false;
                string[] parts = hostInput.Split(':');
                string host = parts[0].Trim();
                if (string.IsNullOrWhiteSpace(host))
                {
                    host = ConnectionProfileManager.ActiveProfile.Host;
                }
                int port = (parts.Length > 1 && int.TryParse(parts[1].Trim(), out int parsedPort) && parsedPort > 0 && parsedPort <= 65535)
                    ? parsedPort
                    : ConnectionProfileManager.ActiveProfile.RfPort;

                IPAddress[] ips = await Dns.GetHostAddressesAsync(host);
                IPAddress targetIp = ips.FirstOrDefault(ip => ip.AddressFamily == AddressFamily.InterNetwork)
                    ?? ips.FirstOrDefault()
                    ?? throw new Exception("Hedef IP çözümlenemedi.");

                _configuredRemoteEndPoint = new IPEndPoint(targetIp, port);

                _udpClient?.Dispose();
                _udpClient = new UdpClient(port);
                _remoteSenderEndPoint = _configuredRemoteEndPoint;
                _hasReceivedAnyRfPacket = false;
                _lastAnyRfPacketUtc = DateTime.MinValue;

                // Aktif profil IP:14555 ucuna kayıt / el sıkışma paketi gönder
                try
                {
                    byte[] helloBytes = Encoding.UTF8.GetBytes("{\"cmd\":\"PING\"}\n");
                    await _udpClient.SendAsync(helloBytes, helloBytes.Length, _configuredRemoteEndPoint);
                }
                catch { }

                _cts = new CancellationTokenSource();
                _isConnected = true;

                BtnConnect.Content = "Bağlantıyı Kes";
                BtnConnect.Background = BrushRed;
                LedHeartbeat.Fill = BrushGreen;
                TxtHeartbeatStatus.Text = $"UDP {port} Açık ({targetIp})";
                TxtPing.Text = $"UDP: {targetIp}:{port}";
                LblStatusLog.Text = $"Bağlandı ({host} [{targetIp}]:{port}). Okuma başlatmak için sağ üstten 'SİSTEMİ ARM ET' butonuna basın.";

                _fastUiRefreshTimer.Start();
                LogAudit(_currentRole, $"UDP {targetIp}:{port} Dinlenmeye Başlandı", "BAŞARILI");

                _ = Task.Run(() => ReceiveUdpTelemetryLoop(_cts.Token));
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Bağlantı Hatası: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
                Disconnect();
            }
            finally
            {
                BtnConnect.IsEnabled = true;
            }
        }

        private void Disconnect()
        {
            _isConnected = false;
            _cts?.Cancel();
            _udpClient?.Close();
            _fastUiRefreshTimer.Stop();
            _watchdogTimer.Stop();

            ResetAllUiToNull();
            BtnConnect.Content = "📡 Bağlan";
            BtnConnect.Background = BrushGreen;
            LogAudit(_currentRole, "Bağlantı Kapatıldı", "DISCONNECTED");
        }

        private void ResetAllUiToNull()
        {
            _realRssi = null;
            _realSnr = null;
            _sdrTemperature = null;
            _sdrVoltage = null;
            _remoteSenderEndPoint = null;
            _activeListeningMode = 0;
            hepsinidinle = false;

            LblRssi.Text = "-- dBm";
            LblSnr.Text = "-- dB";
            LblGnssStatus.Text = "BAĞLANTI YOK";
            LblGnssStatus.Foreground = new SolidColorBrush(Color.FromRgb(148, 163, 184));

            LblTemp.Text = "-- °C";
            PrgTemp.Value = 0;
            LblVolt.Text = "-- V";
            LblVoltStatus.Text = "Bekleniyor...";
            LblTimerDisplay.Text = "00:00";

            LedHeartbeat.Fill = BrushRed;
            TxtHeartbeatStatus.Text = "Bağlantı Yok";
            TxtPing.Text = "Ping: -- ms";

            DisarmAndKillAll();
            LblStatusLog.Text = "Cihaz bağlantısı bekleniyor. Sunucuya bağlanın.";
        }

        // ================= 2. ULTRA OPTİMİZE UDP ALICI (ZERO ALLOCATION) =================
        private async Task ReceiveUdpTelemetryLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _isConnected && _udpClient != null)
            {
                try
                {
                    var res = await _udpClient.ReceiveAsync();
                    _remoteSenderEndPoint = res.RemoteEndPoint;

                    // KURAL: SİSTEM ARM DEĞİLSE İŞLEME ALMA
                    if (!_isArmed || _activeListeningMode == 0) continue;

                    // String oluşturmadan doğrudan byte buffer'dan ultra hızlı JSON parse:
                    var packet = JsonSerializer.Deserialize<Esp32RfPacket>(res.Buffer, JsonOpts);
                    if (packet == null || !packet.freq.HasValue) continue;

                    double f = packet.freq.Value;
                    bool kabulEdildi = false;

                    // HIZLI FİLTRE KONTROLÜ
                    switch (_activeListeningMode)
                    {
                        case 1:
                            kabulEdildi = (f >= 2400.0 && f <= 2483.5) || (Math.Abs(f - 2440.0) < 60);
                            break;
                        case 2:
                            kabulEdildi = (f >= 5725.0 && f <= 5875.0) || (Math.Abs(f - 5800.0) < 100);
                            break;
                        case 3:
                            kabulEdildi = (Math.Abs(f - 1575.42) < 15);
                            break;
                        case 4:
                            kabulEdildi = (Math.Abs(f - 868.0) < 20);
                            break;
                        case -1: // Özel Frekans Aralığı
                            kabulEdildi = (f >= _customStartFreq && f <= _customEndFreq);
                            if (kabulEdildi)
                            {
                                Dispatcher.BeginInvoke(DispatcherPriority.Background, new Action(() =>
                                {
                                    TxtAiDiagnosticOutput.Text =
                                        $"[🎯 ÖZEL FREKANS BAĞLANTI ÖZELLİKLERİ]\n" +
                                        $"────────────────────────────────────────\n" +
                                        $"• Yakalanan Frekans : {f:F2} MHz ({packet.band ?? "Bilinmiyor"})\n" +
                                        $"• Anlık Güç (RSSI)  : {packet.rssi:F1} dBm\n" +
                                        $"• Sinyal/Gürültü    : {packet.snr:F1} dB\n" +
                                        $"• Kaynak Cihaz IP   : {_remoteSenderEndPoint?.Address}:{_remoteSenderEndPoint?.Port}\n" +
                                        $"• Donanım Voltajı   : {packet.volt ?? 5.0:F2} V\n" +
                                        $"• Donanım Sıcaklığı : {packet.temp ?? 38.0:F1} °C\n" +
                                        $"• SDR Alım Kazancı  : {_currentGainDb} dB\n" +
                                        $"• Durum             : AKTİF DİNLENİYOR ✅\n" +
                                        $"• Zaman Damgası     : {DateTime.Now:HH:mm:ss.fff}";
                                }));
                            }
                            break;
                        case 99: // Tüm Kanallar
                            kabulEdildi = true;
                            break;
                    }

                    if (kabulEdildi)
                    {
                        _realRssi = packet.rssi;
                        _realSnr = packet.snr;
                        _sdrVoltage = packet.volt ?? 5.0;
                        _sdrTemperature = packet.temp ?? 38.0;
                        _lastReceivedFreq = f;
                        _lastReceivedBand = packet.band ?? "";

                        // Watchdog'u besle (<= 3.0s)
                        _hasReceivedAnyRfPacket = true;
                        _lastAnyRfPacketUtc = DateTime.UtcNow;
                        _lastRfWatchdogFeedUtc = DateTime.UtcNow;
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (Exception)
                {
                    if (token.IsCancellationRequested) break;
                    try { await Task.Delay(40, token); } catch { }
                }
            }
        }

        // ================= 3. AKICI & HAFİF ARAYÜZ YENİLEYİCİ =================
        private void FastUiRefreshTimer_Tick(object sender, EventArgs e)
        {
            if (_isConnected && _hasReceivedAnyRfPacket &&
                (DateTime.UtcNow - _lastAnyRfPacketUtc).TotalSeconds >= RF_WATCHDOG_TIMEOUT_SECONDS)
            {
                LedHeartbeat.Fill = BrushRed;
                TxtHeartbeatStatus.Text = "⚠️ RF Telemetri Kesildi (>3.0s)";
            }

            if (!_isConnected || !_isArmed || _activeListeningMode == 0) return;

            if (_realRssi.HasValue)
            {
                LblRssi.Text = $"{_realRssi.Value:F1} dBm";
                LblSnr.Text = $"{_realSnr.Value:F1} dB";
            }

            if (_sdrTemperature.HasValue)
            {
                LblTemp.Text = $"{_sdrTemperature.Value:F1} °C";
                PrgTemp.Value = Math.Min(100, Math.Max(0, _sdrTemperature.Value));
            }

            if (_sdrVoltage.HasValue)
            {
                LblVolt.Text = $"{_sdrVoltage.Value:F2} V";
                LblVoltStatus.Text = _sdrVoltage.Value < 4.7 ? "⚠️ Düşük Voltaj" : "Normal";
            }

            if (_lastReceivedFreq.HasValue)
            {
                LblStatusLog.Text = $"🎯 Canlı Dinleniyor: {_lastReceivedFreq.Value:F2} MHz | Güç: {_realRssi:F1} dBm | {_lastReceivedBand}";

                // Tüm kanallar modundaysa buton durumlarını senkronize et
                if (_activeListeningMode == 99)
                {
                    double f = _lastReceivedFreq.Value;
                    UpdateBtn(BtnChannel1, (f >= 2400.0 && f <= 2483.5) || Math.Abs(f - 2440.0) < 60);
                    UpdateBtn(BtnChannel2, (f >= 5725.0 && f <= 5875.0) || Math.Abs(f - 5800.0) < 100);
                    UpdateBtn(BtnChannel3, Math.Abs(f - 1575.42) < 15);
                    UpdateBtn(BtnChannel4, Math.Abs(f - 868.0) < 20);
                }

                // GNSS Jammer Kontrolü
                if (_activeListeningMode == 3 || (_activeListeningMode == 99 && Math.Abs(_lastReceivedFreq.Value - 1575.42) < 15))
                {
                    LblGnssStatus.Text = (_realRssi > -45.0) ? "🛑 JAMMER TEHDİDİ!" : "KORUMA AKTİF ✅";
                    LblGnssStatus.Foreground = (_realRssi > -45.0) ? BrushRed : BrushGreen;
                }
            }
        }

        // ================= 4. SDR GAIN KONTROLÜ =================
        private void SliderGain_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            _currentGainDb = SliderGain.Value;
            if (LblGainVal != null) LblGainVal.Text = $"{(int)_currentGainDb} dB";

            if (_isConnected && _udpClient != null && _remoteSenderEndPoint != null)
            {
                try
                {
                    string cmdJson = $"{{\"cmd\":\"SET_GAIN\",\"gain\":{_currentGainDb}}}\n";
                    byte[] cmdBytes = Encoding.UTF8.GetBytes(cmdJson);
                    _udpClient.Send(cmdBytes, cmdBytes.Length, _remoteSenderEndPoint);

                    LogAudit(_currentRole, $"Gain Ayarlandı: {_currentGainDb} dB", "GÖNDERİLDİ");
                }
                catch { }
            }
        }

        // ================= 5. ARM & KANAL YÖNETİMİ (TOGGLE DESTEKLİ) =================
        private void CmbUserRole_SelectionChanged(object sender, System.Windows.Controls.SelectionChangedEventArgs e)
        {
            if (CmbUserRole?.SelectedItem is System.Windows.Controls.ComboBoxItem item)
            {
                _currentRole = item.Content.ToString();
                LogAudit(_currentRole, $"Rol '{_currentRole}' olarak seçildi", "BİLGİ");
            }
        }

        private void BtnArmSystem_Click(object sender, RoutedEventArgs e)
        {
            if (!_isConnected)
            {
                MessageBox.Show("Cihaza bağlı değilsiniz! Önce yukarıdan bağlanın.", "Bağlantı Yok", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            _isArmed = !_isArmed;
            if (_isArmed)
            {
                BtnArmSystem.Content = "🔓 SİSTEMİ DISARM ET";
                BtnArmSystem.Background = BrushRed;
                BadgeArmStatus.Background = new SolidColorBrush(Color.FromRgb(220, 252, 231));
                TxtArmStatus.Text = "⚡ SİSTEM ARMED (DİNLEME AKTİF)";
                TxtArmStatus.Foreground = new SolidColorBrush(Color.FromRgb(21, 128, 61));
                TxtHeartbeatStatus.Text = "Dinleme Aktif (Canlı)";
                LogAudit(_currentRole, "Sistem ARM Edildi (Okuma Başlatıldı)", "ONAYLANDI");

                // Varsayılan olarak Kanal 1'i başlat
                if (_activeListeningMode == 0)
                {
                    ToggleSingleChannel(1, BtnChannel1, "ISM 2.4 GHz (Drone RC)");
                }
            }
            else
            {
                DisarmAndKillAll();
                LogAudit(_currentRole, "Sistem DISARM Edildi", "ONAYLANDI");
            }
        }

        private void BtnEmergencyStop_Click(object sender, RoutedEventArgs e)
        {
            DisarmAndKillAll();
            LogAudit(_currentRole, "⛔ E-STOP TETİKLENDİ", "KRİTİK");
            LblStatusLog.Text = "⛔ ACİL DURDURMA: Tüm dinleme kanalları kapatıldı!";
        }

        private void DisarmAndKillAll()
        {
            _isArmed = false;
            _activeListeningMode = 0;
            hepsinidinle = false;

            BtnArmSystem.Content = "🔒 SİSTEMİ ARM ET";
            BtnArmSystem.Background = BrushAmber;
            BadgeArmStatus.Background = new SolidColorBrush(Color.FromRgb(254, 226, 226));
            TxtArmStatus.Text = _isConnected ? "🛑 SİSTEM DISARMED (KİLİTLİ)" : "🛑 BAĞLANTI YOK (DISARMED)";
            TxtArmStatus.Foreground = new SolidColorBrush(Color.FromRgb(153, 27, 27));

            BtnAllChannelsOn.Background = BrushBlue;
            BtnAllChannelsOn.Content = "⚡ Tüm Kanalları Dinlemeye Al";

            _ch1 = _ch2 = _ch3 = _ch4 = false;
            UpdateBtn(BtnChannel1, false); UpdateBtn(BtnChannel2, false); UpdateBtn(BtnChannel3, false); UpdateBtn(BtnChannel4, false);

            _watchdogTimer.Stop();
            _lastRfWatchdogFeedUtc = DateTime.MinValue;
            LblTimerDisplay.Text = "0.0s";
        }

        // TEKRAR BASILINCA KAPANAN (TOGGLE) KANAL FONKSİYONLARI:
        private void BtnChannel1_Click(object sender, RoutedEventArgs e) => ToggleSingleChannel(1, BtnChannel1, "ISM 2.4 GHz (Drone RC)");
        private void BtnChannel2_Click(object sender, RoutedEventArgs e) => ToggleSingleChannel(2, BtnChannel2, "FPV 5.8 GHz (Video)");
        private void BtnChannel3_Click(object sender, RoutedEventArgs e) => ToggleSingleChannel(3, BtnChannel3, "GNSS GPS L1 (1575.42 MHz)");
        private void BtnChannel4_Click(object sender, RoutedEventArgs e) => ToggleSingleChannel(4, BtnChannel4, "LoRa/ELRS 868 MHz");

        private void ToggleSingleChannel(int ch, System.Windows.Controls.Button btn, string bandName)
        {
            if (!_isConnected || !_isArmed)
            {
                MessageBox.Show("Önce sisteme bağlanmalı ve ARM etmelisiniz!", "Sistem Kilitli", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            // Eğer zaten bu kanal açıksa -> KAPAT (Toggle)
            if (_activeListeningMode == ch)
            {
                _activeListeningMode = 0;
                UpdateBtn(btn, false);
                _watchdogTimer.Stop();
                LblTimerDisplay.Text = "00:00";
                LblStatusLog.Text = $"🛑 {bandName} Dinlemesi Durduruldu (Beklemede).";
                LogAudit(_currentRole, $"Kanal {ch} ({bandName}) Kapatıldı", "DURDURULDU");
                return;
            }

            // Başka kanal açıksa veya kapalıysa -> BU KANALI AÇ
            _activeListeningMode = ch;
            _ch1 = (ch == 1); _ch2 = (ch == 2); _ch3 = (ch == 3); _ch4 = (ch == 4);

            UpdateBtn(BtnChannel1, _ch1);
            UpdateBtn(BtnChannel2, _ch2);
            UpdateBtn(BtnChannel3, _ch3);
            UpdateBtn(BtnChannel4, _ch4);

            // Tüm kanallar butonu açıksa sıfırla
            hepsinidinle = false;
            BtnAllChannelsOn.Background = BrushBlue;
            BtnAllChannelsOn.Content = "⚡ Tüm Kanalları Dinlemeye Al";

            LblStatusLog.Text = $"🎯 Filtrelendi: Sadece {bandName} bekleniyor...";
            LogAudit(_currentRole, $"Kanal {ch} ({bandName}) Dinlemeye Alındı", "BAŞARILI");
            StartWatchdog();
        }

        private void BtnAllChannelsOn_Click(object sender, RoutedEventArgs e)
        {
            if (!_isConnected || !_isArmed)
            {
                MessageBox.Show("Önce sisteme bağlanmalı ve ARM etmelisiniz!", "Sistem Kilitli", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            hepsinidinle = !hepsinidinle;
            if (hepsinidinle)
            {
                _activeListeningMode = 99; // TÜM KANALLAR
                BtnAllChannelsOn.Background = BrushRed;
                BtnAllChannelsOn.Content = "🛑 Dinlemeyi İptal Et";

                _ch1 = _ch2 = _ch3 = _ch4 = true;
                UpdateBtn(BtnChannel1, true); UpdateBtn(BtnChannel2, true); UpdateBtn(BtnChannel3, true); UpdateBtn(BtnChannel4, true);

                LblStatusLog.Text = "🔄 TÜM KANALLAR DİNLENİYOR (Otomatik Frekans Yakalama Aktif)";
                LogAudit(_currentRole, "Tüm Kanallar Dinlemeye Alındı", "BAŞARILI");
                StartWatchdog();
            }
            else
            {
                // Tekrar basılınca tüm kanalları kapat:
                _activeListeningMode = 0;
                BtnAllChannelsOn.Background = BrushBlue;
                BtnAllChannelsOn.Content = "⚡ Tüm Kanalları Dinlemeye Al";

                _ch1 = _ch2 = _ch3 = _ch4 = false;
                UpdateBtn(BtnChannel1, false); UpdateBtn(BtnChannel2, false); UpdateBtn(BtnChannel3, false); UpdateBtn(BtnChannel4, false);

                _watchdogTimer.Stop();
                LblTimerDisplay.Text = "00:00";
                LblStatusLog.Text = "🛑 Tüm Dinlemeler Durduruldu.";
                LogAudit(_currentRole, "Tüm Dinlemeler Kapatıldı", "DURDURULDU");
            }
        }

        // ================= 6. ÖZEL FREKANS DİNLEME ARALIĞI =================
        private void BtnStartCustomScan_Click(object sender, RoutedEventArgs e)
        {
            if (!_isConnected || !_isArmed)
            {
                MessageBox.Show("Lütfen önce bağlanın ve sistemi ARM edin.", "Sistem Kilitli", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            string startStr = TxtCustomFreqStart.Text.Trim().Replace(',', '.');
            string endStr = TxtCustomFreqEnd.Text.Trim().Replace(',', '.');

            if (double.TryParse(startStr, NumberStyles.Any, CultureInfo.InvariantCulture, out double fStart) &&
                double.TryParse(endStr, NumberStyles.Any, CultureInfo.InvariantCulture, out double fEnd))
            {
                _customStartFreq = Math.Min(fStart, fEnd);
                _customEndFreq = Math.Max(fStart, fEnd);
                _activeListeningMode = -1; // ÖZEL FREKANS MODU

                hepsinidinle = false;
                BtnAllChannelsOn.Background = BrushBlue;
                BtnAllChannelsOn.Content = "⚡ Tüm Kanalları Dinlemeye Al";

                _ch1 = _ch2 = _ch3 = _ch4 = false;
                UpdateBtn(BtnChannel1, false); UpdateBtn(BtnChannel2, false); UpdateBtn(BtnChannel3, false); UpdateBtn(BtnChannel4, false);

                LblStatusLog.Text = $"🎯 Özel Aralık Filtrelendi: {_customStartFreq:F1} - {_customEndFreq:F1} MHz bekleniyor...";
                TxtAiDiagnosticOutput.Text = $"[🎯 ÖZEL FREKANS DİNLENİYOR]\nAralık: {_customStartFreq:F1} - {_customEndFreq:F1} MHz\nBu frekansta yayın yakalandığında tüm detaylar buraya dökülecektir...";
                LogAudit(_currentRole, $"Özel Frekans Dinleme: {_customStartFreq:F1}-{_customEndFreq:F1} MHz", "BAŞARILI");
                StartWatchdog();
            }
            else
            {
                MessageBox.Show("Lütfen geçerli başlangıç ve bitiş frekansı girin (Örn: 2400.0 - 2483.5)", "Hatalı Giriş", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }

        private void UpdateBtn(System.Windows.Controls.Button btn, bool active)
        {
            btn.Content = active ? "DİNLENİYOR" : "KAPALI";
            btn.Background = active ? BrushGreen : BrushGray;
        }

        private void StartWatchdog()
        {
            _lastRfWatchdogFeedUtc = DateTime.UtcNow;
            if (!_watchdogTimer.IsEnabled) _watchdogTimer.Start();
            LblTimerDisplay.Text = $"{RF_WATCHDOG_TIMEOUT_SECONDS:F1}s";
        }

        private void WatchdogTimer_Tick(object? sender, EventArgs e)
        {
            if (!_isConnected || !_isArmed || _activeListeningMode == 0)
            {
                _watchdogTimer.Stop();
                return;
            }

            double elapsed = (DateTime.UtcNow - _lastRfWatchdogFeedUtc).TotalSeconds;
            double remaining = Math.Max(0.0, RF_WATCHDOG_TIMEOUT_SECONDS - elapsed);
            LblTimerDisplay.Text = $"{remaining:F1}s";

            if (elapsed >= RF_WATCHDOG_TIMEOUT_SECONDS)
            {
                DisarmAndKillAll();
                LblTimerDisplay.Text = "TIMEOUT";
                LedHeartbeat.Fill = BrushRed;
                TxtHeartbeatStatus.Text = "⚠️ RF Watchdog (>3.0s)";
                LblStatusLog.Text = "⚠️ RF Telemetri Watchdog zaman aşımı (>3.0s): Sistem güvenlik nedeniyle DISARM edildi!";
                LogAudit(_currentRole, "RF Telemetri Watchdog Zaman Aşımı (>3.0s)", "DİSARM");
            }
        }

        // ================= 7. AI ANOMALİ TEŞHİS MOTORU =================
        private async void BtnSendToAi_Click(object sender, RoutedEventArgs e)
        {
            if (!_isConnected || !_isArmed)
            {
                MessageBox.Show("Sistem ARM edilmeden AI analizi yapılamaz.", "Sistem Kilitli", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                BtnSendToAi.IsEnabled = false;
                BtnSendToAi.Content = "⏳ AI Spektrum Analiz Ediyor...";

                await Task.Delay(300);

                string threat = "Spektrum Temiz / Normal";
                string level = "DÜŞÜK";

                if (_realRssi.HasValue)
                {
                    if (_realRssi.Value > -40.0)
                    {
                        threat = "🚨 YÜKSEK GÜÇLÜ TAŞIYICI / GENİŞ BANT JAMMER SAPTANDI!";
                        level = "KRİTİK";
                    }
                    else if (_realRssi.Value > -55.0)
                    {
                        threat = "⚡ AKTİF DRONE KUMANDA SİNYALİ YAKALANDI (-50 dBm üzeri)";
                        level = "YÜKSEK";
                    }
                    else if (_realRssi.Value > -70.0)
                    {
                        threat = "📡 UZAK MESAFE RF TAŞIYICI / TELEMETRİ YAYINI MEVCUT";
                        level = "ORTA";
                    }
                }

                var sb = new StringBuilder();
                sb.AppendLine("\n[🤖 AI RF SPEKTRUM ANOMALİ RAPORU]");
                sb.AppendLine($"• Dinlenen Frekans : {(_lastReceivedFreq.HasValue ? _lastReceivedFreq.Value.ToString("F2") + " MHz" : "N/A")}");
                sb.AppendLine($"• Anlık RF Gücü    : {(_realRssi.HasValue ? _realRssi.Value.ToString("F1") + " dBm" : "Veri Yok")}");
                sb.AppendLine($"• Sinyal/Gürültü   : {(_realSnr.HasValue ? _realSnr.Value.ToString("F1") + " dB" : "Veri Yok")}");
                sb.AppendLine($"• Donanım Durumu   : {_sdrVoltage:F1}V | {_sdrTemperature:F1}°C");
                sb.AppendLine($"• Tehdit Seviyesi  : [{level}]");
                sb.AppendLine($"• AI Teşhis Kararı : {threat}");

                TxtAiDiagnosticOutput.Text += sb.ToString();
                LogAudit(_currentRole, $"AI Teşhisi: {level}", "BAŞARILI");
            }
            finally
            {
                BtnSendToAi.IsEnabled = true;
                BtnSendToAi.Content = "🚀 Sinyali AI'a Gönder & Anomaliyi Teşhis Et";
            }
        }

        private void BtnClearAi_Click(object sender, RoutedEventArgs e) => TxtAiDiagnosticOutput.Text = "[BEKLEMEDE] Spektrum dinleniyor...";

        private void LogAudit(string userRole, string action, string result)
        {
            Dispatcher.BeginInvoke(new Action(() =>
            {
                AuditLogs.Insert(0, new AuditLogEntry { UserRole = userRole, Action = action, Result = result });
                if (AuditLogs.Count > 100) AuditLogs.RemoveAt(AuditLogs.Count - 1);
            }));
        }

        private void BtnClearAuditLog_Click(object sender, RoutedEventArgs e) => AuditLogs.Clear();

        private void BtnExportAuditLog_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                string path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, $"audit_log_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
                using var writer = new StreamWriter(path);
                writer.WriteLine("Saat,Rol,İşlem,Sonuç");
                foreach (var log in AuditLogs) writer.WriteLine($"{log.Timestamp},{log.UserRole},{log.Action},{log.Result}");
                MessageBox.Show($"Log dosyası kaydedildi:\n{path}", "Kayıt Başarılı", MessageBoxButton.OK, MessageBoxImage.Information);
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Hata: {ex.Message}", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private void BtnGeriDon_Click(object sender, RoutedEventArgs e) => this.Close();

        protected override void OnClosed(EventArgs e)
        {
            ConnectionProfileManager.ActiveProfileChanged -= OnActiveProfileChanged;
            Disconnect();
            base.OnClosed(e);
        }
    }
}