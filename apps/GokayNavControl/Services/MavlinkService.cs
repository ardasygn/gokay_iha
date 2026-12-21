using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using GokayNavControl.Models;

namespace GokayNavControl.Services
{
    public class MavlinkService
    {
        private static MavlinkService? _instance;
        public static MavlinkService Instance => _instance ??= new MavlinkService();

        public TelemetryData Telemetry { get; } = new TelemetryData();

        private UdpClient? _udpClient;
        private IPEndPoint? _targetEndPoint;
        private CancellationTokenSource? _cts;
        private byte _seq = 0;

        private long _lastRxUtcTicks = 0;
        private DateTime _connectStartUtc = DateTime.MinValue;
        private volatile bool _isSessionActive = false;

        public string Host { get; set; }
        public int Port { get; set; } = 14550;
        public int RfPort { get; set; } = 14555;
        public string VideoStreamUrl { get; set; }

        public event Action<string>? LogMessage;
        public event Action? ManualControlSafetyStopped;
        public bool IsConnected => Telemetry.IsConnected;
        public bool IsSessionActive => _isSessionActive;

        /// <summary>
        /// GLOBAL_POSITION_INT (Msg 33) ayrıştırıldığında tutarlı bir konum anlık görüntüsüyle tetiklenir.
        /// Arka plan (UDP alma) iş parçacığından çağrılır; abone olan UI kodu kendi iş parçacığına geçmelidir.
        /// Yalnızca izleme/görselleştirme amaçlıdır.
        /// </summary>
        public event Action<GpsFix>? GlobalPositionReceived;

        private MavlinkService()
        {
            var profileSvc = ConnectionProfileService.Instance;
            Host = profileSvc.Host;
            Port = profileSvc.MavlinkPort;
            RfPort = profileSvc.RfPort;
            VideoStreamUrl = profileSvc.VideoUrl;
        }

        public void ApplyProfile(ConnectionProfile profile)
        {
            Host = profile.Host;
            Port = profile.MavlinkPort;
            RfPort = profile.RfPort;
            VideoStreamUrl = profile.VideoUrl;
        }

        public async Task<bool> ConnectAsync(string host, int port)
        {
            Disconnect();

            try
            {
                Host = host;
                Port = port;

                IPAddress ip;
                if (IPAddress.TryParse(host, out var directIp))
                {
                    ip = directIp;
                }
                else
                {
                    IPAddress[] ips = await Dns.GetHostAddressesAsync(host);
                    if (ips.Length == 0) throw new Exception("Host adresi çözümlenemedi.");
                    ip = ips[0];
                }

                _targetEndPoint = new IPEndPoint(ip, port);
                _udpClient = new UdpClient();
                _udpClient.Connect(_targetEndPoint);

                _cts = new CancellationTokenSource();
                var token = _cts.Token;

                Interlocked.Exchange(ref _lastRxUtcTicks, 0);
                _connectStartUtc = DateTime.UtcNow;
                _isSessionActive = true;

                Telemetry.IsConnected = false;
                Telemetry.IsLinkLost = false;
                Telemetry.ConnectionStatus = $"Bağlanıyor... ({host}:{port})";
                Log($"[GCS] UDP soketi açıldı, ilk telemetri bekleniyor: {host}:{port} (RF:{RfPort})");

                _ = Task.Run(() => ReceiveLoop(token), token);
                _ = Task.Run(() => HeartbeatLoop(token), token);
                _ = Task.Run(() => WatchdogLoop(token), token);

                return true;
            }
            catch (Exception ex)
            {
                _isSessionActive = false;
                Telemetry.IsConnected = false;
                Telemetry.IsLinkLost = false;
                Telemetry.ConnectionStatus = $"Hata: {ex.Message}";
                Log($"[HATA] Bağlantı başarısız: {ex.Message}");
                Disconnect();
                return false;
            }
        }

        public void Disconnect()
        {
            _isSessionActive = false;
            try
            {
                _cts?.Cancel();
                _udpClient?.Close();
                _udpClient?.Dispose();
            }
            catch { }
            finally
            {
                _udpClient = null;
                Interlocked.Exchange(ref _lastRxUtcTicks, 0);
                Telemetry.IsConnected = false;
                Telemetry.IsLinkLost = false;
                Telemetry.HasGpsFix = false;
                Telemetry.HasHeading = false;
                Telemetry.ClearLidarReading();
                Telemetry.ConnectionStatus = "Bağlantı Kesildi";
                ManualControlSafetyStopped?.Invoke();
                Log("[GCS] Bağlantı kapatıldı.");
            }
        }

        private async Task WatchdogLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _isSessionActive)
            {
                try
                {
                    await Task.Delay(500, token);
                }
                catch (OperationCanceledException)
                {
                    break;
                }

                if (!_isSessionActive) break;

                long lastTicks = Interlocked.Read(ref _lastRxUtcTicks);
                DateTime now = DateTime.UtcNow;
                double elapsedSec = lastTicks > 0
                    ? (now - new DateTime(lastTicks, DateTimeKind.Utc)).TotalSeconds
                    : (now - _connectStartUtc).TotalSeconds;

                if (elapsedSec > 3.0)
                {
                    bool shouldNotify = Telemetry.IsConnected || !Telemetry.IsLinkLost;
                    Telemetry.IsConnected = false;
                    Telemetry.IsLinkLost = true;
                    Telemetry.ConnectionStatus = "Bağlantı Koptu (>3 sn)";

                    if (shouldNotify)
                    {
                        ManualControlSafetyStopped?.Invoke();
                        Log("[WATCHDOG] >3 sn telemetri paketi alınamadı — Bağlantı Koptu, manuel kontrol güvenlik durumuna alındı.");
                    }
                }
            }
        }

        private async Task HeartbeatLoop(CancellationToken token)
        {
            // İlk kalp atışını hemen gönder (mavp2p veya sunucu IP/portumuzu anında öğrensin)
            try
            {
                byte[] firstPacket = BuildHeartbeatPacket();
                if (_udpClient != null)
                {
                    await _udpClient.SendAsync(firstPacket, firstPacket.Length);
                }
            }
            catch { }

            while (!token.IsCancellationRequested && _isSessionActive)
            {
                try
                {
                    await Task.Delay(1000, token);
                    // MAVLink 2.0 HEARTBEAT (GCS Type = 6, Autopilot = 8, MAVLink Version = 3)
                    byte[] packet = BuildHeartbeatPacket();
                    if (_udpClient != null && _isSessionActive)
                    {
                        await _udpClient.SendAsync(packet, packet.Length);
                    }
                }
                catch (OperationCanceledException) { break; }
                catch { }
            }
        }

        private async Task ReceiveLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _udpClient != null && _isSessionActive)
            {
                try
                {
                    var result = await _udpClient.ReceiveAsync(token);
                    byte[] data = result.Buffer;
                    if (data.Length > 0)
                    {
                        ParseIncomingPacket(data);
                    }
                }
                catch (OperationCanceledException) { break; }
                catch (Exception ex)
                {
                    Log($"[RX Hata] {ex.Message}");
                    try { await Task.Delay(200, token); } catch { break; }
                }
            }
        }

        private void MarkPacketReceived()
        {
            Interlocked.Exchange(ref _lastRxUtcTicks, DateTime.UtcNow.Ticks);
            bool wasOffline = !Telemetry.IsConnected || Telemetry.IsLinkLost;
            Telemetry.IsLinkLost = false;
            Telemetry.IsConnected = true;
            Telemetry.ConnectionStatus = $"Bağlandı ({Host}:{Port})";

            if (wasOffline)
            {
                Log($"[GCS] Canlı telemetri akışı aktif: {Host}:{Port}");
            }
        }

        private void ParseIncomingPacket(byte[] data)
        {
            // 1. JSON Telemetri kontrolü (Örn: AI Kamera köprüsünden gelen JSON paketleri)
            if (data[0] == '{')
            {
                try
                {
                    string json = Encoding.UTF8.GetString(data);
                    if (ParseJsonTelemetry(json))
                    {
                        MarkPacketReceived();
                    }
                    return;
                }
                catch { }
            }

            // 2. MAVLink 1.0 (0xFE) veya MAVLink 2.0 (0xFD) paketi
            if (data[0] == 0xFD && data.Length >= 12)
            {
                byte payloadLen = data[1];
                uint msgId = (uint)(data[7] | (data[8] << 8) | (data[9] << 16));
                int payloadOffset = 10;

                if (data.Length >= payloadOffset + payloadLen)
                {
                    MarkPacketReceived();
                    ProcessMavlinkPayload(msgId, data, payloadOffset, payloadLen);
                }
            }
            else if (data[0] == 0xFE && data.Length >= 8)
            {
                byte payloadLen = data[1];
                byte msgId = data[5];
                int payloadOffset = 6;

                if (data.Length >= payloadOffset + payloadLen)
                {
                    MarkPacketReceived();
                    ProcessMavlinkPayload(msgId, data, payloadOffset, payloadLen);
                }
            }
        }

        private void ProcessMavlinkPayload(uint msgId, byte[] data, int offset, int len)
        {
            if (len <= 0 || offset + len > data.Length) return;

            // MAVLink 2.0 son sıfır baytlarını (trailing zeros) kırpabilir; en az 64 baytlık sıfır tamponuna kopyala
            byte[] buf = new byte[Math.Max(64, len)];
            Array.Copy(data, offset, buf, 0, len);

            switch (msgId)
            {
                case 0: // HEARTBEAT
                    {
                        uint customMode = BitConverter.ToUInt32(buf, 0);
                        byte baseMode = buf[6];
                        bool armed = (baseMode & 128) != 0;
                        Telemetry.IsArmed = armed;
                        Telemetry.FlightMode = ResolveCustomMode(customMode);
                    }
                    break;

                case 1: // SYS_STATUS
                    {
                        ushort voltageMv = BitConverter.ToUInt16(buf, 14);
                        sbyte batteryRemaining = (sbyte)buf[30];

                        if (voltageMv != ushort.MaxValue)
                        {
                            Telemetry.BatteryVoltage = Math.Round(voltageMv / 1000.0, 1);
                        }
                        if (batteryRemaining >= 0 && batteryRemaining <= 100)
                        {
                            Telemetry.BatteryPercent = batteryRemaining;
                        }
                    }
                    break;

                case 24: // GPS_RAW_INT
                    {
                        int rawLat = BitConverter.ToInt32(buf, 8);
                        int rawLon = BitConverter.ToInt32(buf, 12);
                        byte fixType = buf[28];
                        byte satellitesVisible = buf[29];

                        if (satellitesVisible != 255)
                        {
                            Telemetry.Satellites = satellitesVisible;
                        }

                        Telemetry.GpsStatus = fixType switch
                        {
                            0 => "GPS YOK",
                            1 => "FIX YOK",
                            2 => "2D Fix",
                            3 => "3D Fix",
                            4 => "DGPS",
                            5 => "RTK Float",
                            6 => "RTK Fixed",
                            _ => $"Fix ({fixType})"
                        };

                        Telemetry.HasGpsFix = fixType >= 2
                            && (MapTelemetry.IsValidCoordinate(rawLat / 1e7, rawLon / 1e7)
                                || MapTelemetry.IsValidCoordinate(Telemetry.Latitude, Telemetry.Longitude));
                    }
                    break;

                case 30: // ATTITUDE
                    {
                        float rollRad = BitConverter.ToSingle(buf, 4);
                        float pitchRad = BitConverter.ToSingle(buf, 8);
                        float yawRad = BitConverter.ToSingle(buf, 12);

                        if (float.IsFinite(rollRad))
                        {
                            Telemetry.RollDeg = Math.Round(rollRad * (180.0 / Math.PI), 1);
                        }
                        if (float.IsFinite(pitchRad))
                        {
                            Telemetry.PitchDeg = Math.Round(pitchRad * (180.0 / Math.PI), 1);
                        }
                        if (float.IsFinite(yawRad))
                        {
                            double yawDeg = NormalizeAngle360(yawRad * (180.0 / Math.PI));
                            Telemetry.YawDeg = Math.Round(yawDeg, 1);
                            Telemetry.HasHeading = true;
                        }
                    }
                    break;

                case 33: // GLOBAL_POSITION_INT
                    {
                        int lat = BitConverter.ToInt32(buf, 4);
                        int lon = BitConverter.ToInt32(buf, 8);
                        int relativeAltMm = BitConverter.ToInt32(buf, 16);
                        short vx = BitConverter.ToInt16(buf, 20);
                        short vy = BitConverter.ToInt16(buf, 22);
                        short vz = BitConverter.ToInt16(buf, 24);
                        ushort hdg = BitConverter.ToUInt16(buf, 26);

                        double latDeg = lat / 1e7;
                        double lonDeg = lon / 1e7;
                        Telemetry.Latitude = latDeg;
                        Telemetry.Longitude = lonDeg;
                        Telemetry.AltitudeM = Math.Round(relativeAltMm / 1000.0, 1);
                        Telemetry.ClimbRateMps = Math.Round(-vz / 100.0, 1);
                        Telemetry.GroundSpeedMps = Math.Round(Math.Sqrt(vx * vx + vy * vy) / 100.0, 1);

                        bool validCoord = MapTelemetry.IsValidCoordinate(latDeg, lonDeg);
                        Telemetry.HasGpsFix = validCoord;

                        // hdg == UINT16_MAX (65535) → heading bilinmiyor; 655.4° göstermeyi engelle
                        double hdgForFix = double.NaN;
                        if (hdg != ushort.MaxValue)
                        {
                            double normalizedHdg = NormalizeAngle360(hdg / 100.0);
                            hdgForFix = normalizedHdg;
                            Telemetry.YawDeg = Math.Round(normalizedHdg, 1);
                            Telemetry.HasHeading = true;
                        }
                        else
                        {
                            Telemetry.HasHeading = false;
                        }

                        GlobalPositionReceived?.Invoke(new GpsFix(
                            latDeg,
                            lonDeg,
                            relativeAltMm / 1000.0,
                            hdgForFix,
                            DateTime.UtcNow));
                    }
                    break;

                case 74: // VFR_HUD
                    {
                        float airspeed = BitConverter.ToSingle(buf, 0);
                        float groundSpeed = BitConverter.ToSingle(buf, 4);
                        float alt = BitConverter.ToSingle(buf, 8);
                        float climb = BitConverter.ToSingle(buf, 12);
                        short heading = BitConverter.ToInt16(buf, 16);
                        ushort throttle = BitConverter.ToUInt16(buf, 18);
                        _ = airspeed;
                        _ = throttle;

                        if (float.IsFinite(groundSpeed))
                        {
                            Telemetry.GroundSpeedMps = Math.Round(groundSpeed, 1);
                        }
                        if (heading >= 0 && heading <= 360)
                        {
                            Telemetry.YawDeg = Math.Round(NormalizeAngle360(heading), 1);
                            Telemetry.HasHeading = true;
                        }
                        if (float.IsFinite(alt))
                        {
                            Telemetry.AltitudeM = Math.Round(alt, 1);
                        }
                        if (float.IsFinite(climb))
                        {
                            Telemetry.ClimbRateMps = Math.Round(climb, 1);
                        }
                    }
                    break;

                case 77: // COMMAND_ACK
                    {
                        ushort command = BitConverter.ToUInt16(buf, 0);
                        byte result = buf[2];
                        string ackText = FormatCommandAck(command, result);
                        Telemetry.LastCommandAckText = ackText;
                        Log($"[ACK] {ackText}");
                    }
                    break;

                case 132: // DISTANCE_SENSOR
                    {
                        ushort currentDistanceCm = BitConverter.ToUInt16(buf, 8);
                        if (currentDistanceCm > 0 && currentDistanceCm < ushort.MaxValue)
                        {
                            Telemetry.UpdateLidarReading(Math.Round(currentDistanceCm / 100.0, 2));
                        }
                    }
                    break;

                case 251: // NAMED_VALUE_INT
                    {
                        int value = BitConverter.ToInt32(buf, 4);
                        string name = Encoding.ASCII.GetString(buf, 8, 10).TrimEnd('\0').Trim();
                        if (name.Equals("MODULE_MODE", StringComparison.OrdinalIgnoreCase)
                            || name.Equals("ACTIVE_MOD", StringComparison.OrdinalIgnoreCase))
                        {
                            Telemetry.ActiveModuleMode = value switch
                            {
                                1 => "MODE1",
                                2 => "MODE2",
                                3 => "MODE3",
                                _ => "NONE"
                            };
                        }
                    }
                    break;

                case 253: // STATUSTEXT
                    {
                        byte severity = buf[0];
                        string text = Encoding.ASCII.GetString(buf, 1, Math.Min(50, buf.Length - 1)).TrimEnd('\0').Trim();
                        if (!string.IsNullOrWhiteSpace(text))
                        {
                            ParseStatusTextUpdates(text);
                            Log($"[STATUSTEXT/{severity}] {text}");
                        }
                    }
                    break;
            }
        }

        private bool ParseJsonTelemetry(string json)
        {
            try
            {
                using var doc = JsonDocument.Parse(json);
                var root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object) return false;

                if (root.TryGetProperty("mode", out var m) && m.ValueKind == JsonValueKind.String)
                    Telemetry.FlightMode = m.GetString() ?? Telemetry.FlightMode;

                if (root.TryGetProperty("armed", out var arm) && (arm.ValueKind == JsonValueKind.True || arm.ValueKind == JsonValueKind.False))
                    Telemetry.IsArmed = arm.GetBoolean();

                if (root.TryGetProperty("alt", out var a) && a.TryGetDouble(out double altVal) && double.IsFinite(altVal))
                    Telemetry.AltitudeM = altVal;

                if (root.TryGetProperty("speed", out var s) && s.TryGetDouble(out double spdVal) && double.IsFinite(spdVal))
                    Telemetry.GroundSpeedMps = spdVal;

                if (root.TryGetProperty("battery", out var b) && b.TryGetInt32(out int batPct))
                    Telemetry.BatteryPercent = Math.Clamp(batPct, 0, 100);

                if (root.TryGetProperty("battery_v", out var bv) && bv.TryGetDouble(out double batV) && double.IsFinite(batV))
                    Telemetry.BatteryVoltage = Math.Round(batV, 2);

                if (root.TryGetProperty("satellites", out var sat) && sat.TryGetInt32(out int satCount) && satCount >= 0 && satCount != 255)
                    Telemetry.Satellites = satCount;

                if (root.TryGetProperty("gps_status", out var gs) && gs.ValueKind == JsonValueKind.String)
                    Telemetry.GpsStatus = gs.GetString() ?? Telemetry.GpsStatus;

                if (root.TryGetProperty("lidar_dist", out var ld) && ld.TryGetDouble(out double ldVal) && double.IsFinite(ldVal) && ldVal > 0 && ldVal < 655.35)
                    Telemetry.UpdateLidarReading(Math.Round(ldVal, 2));

                if (root.TryGetProperty("ai_tag", out var ai) && ai.ValueKind == JsonValueKind.String)
                    Telemetry.AiDetectionText = ai.GetString() ?? Telemetry.AiDetectionText;

                if (root.TryGetProperty("module_mode", out var modEl))
                {
                    if (modEl.ValueKind == JsonValueKind.Number && modEl.TryGetInt32(out int modInt))
                        Telemetry.ActiveModuleMode = modInt.ToString();
                    else if (modEl.ValueKind == JsonValueKind.String)
                        Telemetry.ActiveModuleMode = modEl.GetString() ?? "NONE";
                }

                if (root.TryGetProperty("mission_phase", out var phaseEl) && phaseEl.ValueKind == JsonValueKind.String)
                    Telemetry.MissionPhase = phaseEl.GetString() ?? Telemetry.MissionPhase;

                if (root.TryGetProperty("control_authority", out var ctrlEl) && ctrlEl.ValueKind == JsonValueKind.String)
                    Telemetry.ControlAuthority = ctrlEl.GetString() ?? Telemetry.ControlAuthority;

                if (root.TryGetProperty("override_resume_ms", out var resEl) && resEl.TryGetInt32(out int resMs))
                    Telemetry.OverrideResumeMs = resMs;

                if (root.TryGetProperty("yaw", out var y) && y.TryGetDouble(out double yawVal) && double.IsFinite(yawVal) && Math.Abs(yawVal - 655.35) > 0.1 && Math.Abs(yawVal - 65535) > 0.1)
                {
                    Telemetry.YawDeg = Math.Round(NormalizeAngle360(yawVal), 1);
                    Telemetry.HasHeading = true;
                }

                if (root.TryGetProperty("lat", out var latEl) && root.TryGetProperty("lon", out var lonEl)
                    && latEl.TryGetDouble(out double latVal) && lonEl.TryGetDouble(out double lonVal))
                {
                    Telemetry.Latitude = latVal;
                    Telemetry.Longitude = lonVal;
                    Telemetry.HasGpsFix = MapTelemetry.IsValidCoordinate(latVal, lonVal);

                    double hdgVal = double.NaN;
                    if (root.TryGetProperty("hdg", out var hEl) && hEl.TryGetDouble(out double rawHdg)
                        && double.IsFinite(rawHdg) && Math.Abs(rawHdg - 655.35) > 0.1 && Math.Abs(rawHdg - 65535) > 0.1)
                    {
                        hdgVal = NormalizeAngle360(rawHdg);
                        Telemetry.YawDeg = Math.Round(hdgVal, 1);
                        Telemetry.HasHeading = true;
                    }
                    else if (Telemetry.HasHeading)
                    {
                        hdgVal = Telemetry.YawDeg;
                    }

                    GlobalPositionReceived?.Invoke(new GpsFix(latVal, lonVal, Telemetry.AltitudeM, hdgVal, DateTime.UtcNow));
                }

                return true;
            }
            catch
            {
                return false;
            }
        }

        private void ParseStatusTextUpdates(string text)
        {
            string upper = text.TrimEnd('\0', ' ').Trim().ToUpperInvariant();

            if (Regex.IsMatch(upper, @"\bMODE[_\s]?3\b")
                || Regex.IsMatch(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL|MODE)\b\s*[:=]\s*3\b"))
            {
                Telemetry.ActiveModuleMode = "MODE3";
            }
            else if (Regex.IsMatch(upper, @"\bMODE[_\s]?2\b")
                || Regex.IsMatch(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL|MODE)\b\s*[:=]\s*2\b"))
            {
                Telemetry.ActiveModuleMode = "MODE2";
            }
            else if (Regex.IsMatch(upper, @"\bMODE[_\s]?1\b")
                || Regex.IsMatch(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL|MODE)\b\s*[:=]\s*1\b"))
            {
                Telemetry.ActiveModuleMode = "MODE1";
            }
            else if (upper == "NONE"
                || Regex.IsMatch(upper, @"\b(MODULE_MODE|ACTIVE_MOD|ACTIVE_MODE|MODULE|MODUL|MODE)\b\s*[:=]\s*(NONE|0|OFF|IDLE|YOK)\b"))
            {
                Telemetry.ActiveModuleMode = "NONE";
            }

            foreach (string prefix in new[] { "PHASE:", "MISSION_PHASE:", "PHASE=", "FAZ:" })
            {
                int idx = upper.IndexOf(prefix, StringComparison.Ordinal);
                if (idx >= 0)
                {
                    string rest = text[(idx + prefix.Length)..].Trim();
                    int end = rest.IndexOfAny(new[] { ' ', ',', ';', '|' });
                    string phase = end > 0 ? rest[..end] : rest;
                    if (!string.IsNullOrWhiteSpace(phase))
                    {
                        Telemetry.MissionPhase = phase.ToUpperInvariant();
                    }
                    break;
                }
            }

            var ctrlMatch = Regex.Match(upper, @"\bCTRL\s*[:=]\s*(AUTO_NAV|EXT_YKI|MANUAL|COLLISION|FAILSAFE)\b");
            if (ctrlMatch.Success)
            {
                Telemetry.ControlAuthority = ctrlMatch.Groups[1].Value;
                var resMatch = Regex.Match(upper, @"\bRESUME_MS\s*[:=]\s*(\d+)\b");
                Telemetry.OverrideResumeMs = (resMatch.Success && int.TryParse(resMatch.Groups[1].Value, out int rms))
                    ? Math.Max(0, rms)
                    : 0;
            }
        }

        private static string FormatCommandAck(ushort command, byte result)
        {
            string cmdName = command switch
            {
                20 => "RTL",
                21 => "LAND",
                22 => "TAKEOFF",
                176 => "SET_MODE",
                400 => "ARM/DISARM",
                _ => $"CMD#{command}"
            };

            string resText = result switch
            {
                0 => "KABUL",
                1 => "GEÇİCİ RED",
                2 => "REDDEDİLDİ",
                3 => "DESTEKLENMİYOR",
                4 => "BAŞARISIZ",
                5 => "İŞLENİYOR",
                6 => "İPTAL",
                _ => $"SONUÇ({result})"
            };

            return $"{cmdName}: {resText}";
        }

        private static double NormalizeAngle360(double deg)
        {
            double h = deg % 360.0;
            if (h < 0) h += 360.0;
            return h;
        }

        private string ResolveCustomMode(uint modeNum)
        {
            return modeNum switch
            {
                0 => "STABILIZE",
                1 => "ACRO",
                2 => "ALT_HOLD",
                3 => "AUTO",
                4 => "GUIDED",
                5 => "LOITER",
                6 => "RTL",
                9 => "LAND",
                16 => "POSHOLD",
                _ => $"MODE_{modeNum}"
            };
        }

        // ================= KUMANDA PAKETİ (MANUAL_CONTROL - Msg 69) =================
        public async Task SendManualControlAsync(short pitch, short roll, short throttle, short yaw, ushort buttons = 0)
        {
            if (_udpClient == null || !Telemetry.IsConnected || Telemetry.IsLinkLost) return;

            try
            {
                byte[] payload = new byte[11];
                Array.Copy(BitConverter.GetBytes(pitch), 0, payload, 0, 2);
                Array.Copy(BitConverter.GetBytes(roll), 0, payload, 2, 2);
                Array.Copy(BitConverter.GetBytes(throttle), 0, payload, 4, 2);
                Array.Copy(BitConverter.GetBytes(yaw), 0, payload, 6, 2);
                Array.Copy(BitConverter.GetBytes(buttons), 0, payload, 8, 2);
                payload[10] = 1; // target = 1

                byte[] packet = WrapMavlink2(69, payload, 243);
                await _udpClient.SendAsync(packet, packet.Length);
            }
            catch (Exception ex)
            {
                Log($"[Kumanda Hatası] {ex.Message}");
            }
        }

        // ================= KOMUTLAR (ARM, TAKEOFF, LAND, RTL, MODE) =================
        public async Task SendArmDisarmAsync(bool arm)
        {
            Log(arm ? "[KOMUT] Motorlar ARM Ediliyor..." : "[KOMUT] Motorlar DİSARM Ediliyor...");
            await SendCommandLongAsync(400, arm ? 1.0f : 0.0f, 0, 0, 0, 0, 0, 0);
        }

        public async Task SendTakeoffAsync(float altM = 10.0f)
        {
            Log($"[KOMUT] Otonom Kalkış Gönderildi ({altM} metre)...");
            await SendSetModeGuidedAsync();
            await Task.Delay(100);
            await SendCommandLongAsync(22, 0, 0, 0, 0, 0, 0, altM);
        }

        public async Task SendLandAsync()
        {
            Log("[KOMUT] Güvenli İniş (LAND) Gönderildi...");
            await SendCommandLongAsync(21, 0, 0, 0, 0, 0, 0, 0);
        }

        public async Task SendRtlAsync()
        {
            Log("[KOMUT] Eve Dönüş (RTL) Gönderildi...");
            await SendCommandLongAsync(20, 0, 0, 0, 0, 0, 0, 0);
        }

        public async Task SendEmergencyStopAsync()
        {
            Log("[ACİL] ACİL MOTOR KESME TETİKLENDİ!");
            await SendCommandLongAsync(400, 0.0f, 21196.0f, 0, 0, 0, 0, 0); // 21196 = Force Disarm
        }

        public async Task SendSetModeGuidedAsync()
        {
            Log("[KOMUT] Mod Değiştiriliyor: GUIDED (Otonom)");
            await SendCommandLongAsync(176, 1.0f, 4.0f, 0, 0, 0, 0, 0); // 4 = GUIDED
        }

        public async Task SendSetModeManualAsync()
        {
            Log("[KOMUT] Mod Değiştiriliyor: LOITER / POSHOLD (Manuel Destekli)");
            await SendCommandLongAsync(176, 1.0f, 5.0f, 0, 0, 0, 0, 0); // 5 = LOITER
        }

        private async Task SendCommandLongAsync(ushort command, float p1, float p2, float p3, float p4, float p5, float p6, float p7)
        {
            if (_udpClient == null || !Telemetry.IsConnected) return;

            try
            {
                byte[] payload = new byte[33];
                Array.Copy(BitConverter.GetBytes(p1), 0, payload, 0, 4);
                Array.Copy(BitConverter.GetBytes(p2), 0, payload, 4, 4);
                Array.Copy(BitConverter.GetBytes(p3), 0, payload, 8, 4);
                Array.Copy(BitConverter.GetBytes(p4), 0, payload, 12, 4);
                Array.Copy(BitConverter.GetBytes(p5), 0, payload, 16, 4);
                Array.Copy(BitConverter.GetBytes(p6), 0, payload, 20, 4);
                Array.Copy(BitConverter.GetBytes(p7), 0, payload, 24, 4);
                Array.Copy(BitConverter.GetBytes(command), 0, payload, 28, 2);
                payload[30] = 1; // target_system
                payload[31] = 1; // target_component
                payload[32] = 0; // confirmation

                byte[] packet = WrapMavlink2(76, payload, 152);
                await _udpClient.SendAsync(packet, packet.Length);
            }
            catch (Exception ex)
            {
                Log($"[Komut Hatası] {ex.Message}");
            }
        }

        private byte[] BuildHeartbeatPacket()
        {
            byte[] payload = new byte[9];
            // custom_mode = 0
            payload[4] = 6;  // type = MAV_TYPE_GCS
            payload[5] = 8;  // autopilot = MAV_AUTOPILOT_INVALID
            payload[6] = 0;  // base_mode = 0
            payload[7] = 4;  // system_status = MAV_STATE_ACTIVE
            payload[8] = 3;  // mavlink_version = 3

            return WrapMavlink2(0, payload, 50);
        }

        private byte[] WrapMavlink2(uint msgId, byte[] payload, byte crcExtra)
        {
            byte len = (byte)payload.Length;
            byte[] packet = new byte[10 + len + 2];

            packet[0] = 0xFD;       // MAVLink 2.0 Magic
            packet[1] = len;
            packet[2] = 0;          // incompat_flags
            packet[3] = 0;          // compat_flags
            packet[4] = _seq++;
            packet[5] = 255;        // sysid (GCS)
            packet[6] = 190;        // compid (GCS)
            packet[7] = (byte)(msgId & 0xFF);
            packet[8] = (byte)((msgId >> 8) & 0xFF);
            packet[9] = (byte)((msgId >> 16) & 0xFF);

            Array.Copy(payload, 0, packet, 10, len);

            ushort crc = ComputeCrc(packet, 1, 9 + len, crcExtra);
            packet[10 + len] = (byte)(crc & 0xFF);
            packet[10 + len + 1] = (byte)((crc >> 8) & 0xFF);

            return packet;
        }

        private ushort ComputeCrc(byte[] buffer, int start, int length, byte crcExtra)
        {
            ushort crc = 0xFFFF;
            for (int i = start; i < start + length; i++)
            {
                byte tmp = (byte)(buffer[i] ^ (byte)(crc & 0xFF));
                tmp = (byte)(tmp ^ (tmp << 4));
                crc = (ushort)((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
            }

            byte tmpExtra = (byte)(crcExtra ^ (byte)(crc & 0xFF));
            tmpExtra = (byte)(tmpExtra ^ (tmpExtra << 4));
            crc = (ushort)((crc >> 8) ^ (tmpExtra << 8) ^ (tmpExtra << 3) ^ (tmpExtra >> 4));

            return crc;
        }

        private void Log(string msg)
        {
            LogMessage?.Invoke($"[{DateTime.Now:HH:mm:ss}] {msg}");
        }
    }
}
