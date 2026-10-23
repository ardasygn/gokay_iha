using System.Net;
using System.Net.Sockets;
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

        public string Host { get; set; } = "dronekontrol.ardas.online";
        public int Port { get; set; } = 14550;
        public string VideoStreamUrl { get; set; } = "rtsp://kamera.ardas.online:8554/live/kamera";

        public event Action<string>? LogMessage;
        public bool IsConnected => Telemetry.IsConnected;

        /// <summary>
        /// GLOBAL_POSITION_INT (Msg 33) ayrıştırıldığında tutarlı bir konum anlık görüntüsüyle tetiklenir.
        /// Arka plan (UDP alma) iş parçacığından çağrılır; abone olan UI kodu kendi iş parçacığına geçmelidir.
        /// Yalnızca izleme/görselleştirme amaçlıdır.
        /// </summary>
        public event Action<GpsFix>? GlobalPositionReceived;

        private MavlinkService()
        {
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

                Telemetry.IsConnected = true;
                Telemetry.ConnectionStatus = $"Bağlandı ({host}:{port})";
                Log($"[GCS] UDP Bağlantısı kuruldu: {host}:{port}");

                _ = Task.Run(() => ReceiveLoop(token), token);
                _ = Task.Run(() => HeartbeatLoop(token), token);

                return true;
            }
            catch (Exception ex)
            {
                Telemetry.IsConnected = false;
                Telemetry.ConnectionStatus = $"Hata: {ex.Message}";
                Log($"[HATA] Bağlantı başarısız: {ex.Message}");
                Disconnect();
                return false;
            }
        }

        public void Disconnect()
        {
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
                Telemetry.IsConnected = false;
                Telemetry.ConnectionStatus = "Bağlantı Kesildi";
                Log("[GCS] Bağlantı kapatıldı.");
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

            while (!token.IsCancellationRequested && Telemetry.IsConnected)
            {
                await Task.Delay(1000, token);
                try
                {
                    // MAVLink 2.0 HEARTBEAT (GCS Type = 6, Autopilot = 8, MAVLink Version = 3)
                    byte[] packet = BuildHeartbeatPacket();
                    if (_udpClient != null)
                    {
                        await _udpClient.SendAsync(packet, packet.Length);
                    }
                }
                catch { }
            }
        }

        private async Task ReceiveLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _udpClient != null)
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
                    await Task.Delay(200, token);
                }
            }
        }

        private void ParseIncomingPacket(byte[] data)
        {
            // 1. JSON Telemetri kontrolü (Örn: AI Kamera köprüsünden gelen JSON paketleri)
            if (data[0] == '{')
            {
                try
                {
                    string json = System.Text.Encoding.UTF8.GetString(data);
                    ParseJsonTelemetry(json);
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
                    ProcessMavlinkPayload(msgId, data, payloadOffset, payloadLen);
                }
            }
        }

        private void ProcessMavlinkPayload(uint msgId, byte[] data, int offset, int len)
        {
            switch (msgId)
            {
                case 0: // HEARTBEAT
                    if (len >= 9)
                    {
                        uint customMode = BitConverter.ToUInt32(data, offset);
                        byte baseMode = data[offset + 6];
                        bool armed = (baseMode & 128) != 0;
                        Telemetry.IsArmed = armed;
                        Telemetry.FlightMode = ResolveCustomMode(customMode);
                    }
                    break;

                case 33: // GLOBAL_POSITION_INT
                    if (len >= 28)
                    {
                        int lat = BitConverter.ToInt32(data, offset + 4);
                        int lon = BitConverter.ToInt32(data, offset + 8);
                        int altMm = BitConverter.ToInt32(data, offset + 12);
                        int relativeAltMm = BitConverter.ToInt32(data, offset + 16);
                        short vx = BitConverter.ToInt16(data, offset + 20);
                        short vy = BitConverter.ToInt16(data, offset + 22);
                        short vz = BitConverter.ToInt16(data, offset + 24);
                        ushort hdg = BitConverter.ToUInt16(data, offset + 26);

                        Telemetry.Latitude = lat / 1e7;
                        Telemetry.Longitude = lon / 1e7;
                        Telemetry.AltitudeM = Math.Round(relativeAltMm / 1000.0, 1);
                        Telemetry.ClimbRateMps = Math.Round(-vz / 100.0, 1);
                        Telemetry.GroundSpeedMps = Math.Round(Math.Sqrt(vx * vx + vy * vy) / 100.0, 1);
                        Telemetry.YawDeg = Math.Round(hdg / 100.0, 1);

                        // hdg == UINT16_MAX (65535) → heading bilinmiyor
                        GlobalPositionReceived?.Invoke(new GpsFix(
                            lat / 1e7,
                            lon / 1e7,
                            relativeAltMm / 1000.0,
                            hdg == ushort.MaxValue ? double.NaN : hdg / 100.0,
                            DateTime.UtcNow));
                    }
                    break;

                case 74: // VFR_HUD
                    if (len >= 20)
                    {
                        float groundSpeed = BitConverter.ToSingle(data, offset + 4);
                        short heading = BitConverter.ToInt16(data, offset + 8);
                        ushort throttle = BitConverter.ToUInt16(data, offset + 10);
                        float alt = BitConverter.ToSingle(data, offset + 12);
                        float climb = BitConverter.ToSingle(data, offset + 16);

                        Telemetry.GroundSpeedMps = Math.Round(groundSpeed, 1);
                        Telemetry.YawDeg = heading;
                        Telemetry.AltitudeM = Math.Round(alt, 1);
                        Telemetry.ClimbRateMps = Math.Round(climb, 1);
                    }
                    break;

                case 1: // SYS_STATUS
                    if (len >= 31)
                    {
                        ushort voltageMv = BitConverter.ToUInt16(data, offset + 14);
                        sbyte batteryRemaining = (sbyte)data[offset + 30];

                        Telemetry.BatteryVoltage = Math.Round(voltageMv / 1000.0, 1);
                        if (batteryRemaining >= 0 && batteryRemaining <= 100)
                        {
                            Telemetry.BatteryPercent = batteryRemaining;
                        }
                    }
                    break;
            }
        }

        private void ParseJsonTelemetry(string json)
        {
            try
            {
                using var doc = System.Text.Json.JsonDocument.Parse(json);
                var root = doc.RootElement;
                if (root.TryGetProperty("mode", out var m)) Telemetry.FlightMode = m.GetString() ?? Telemetry.FlightMode;
                if (root.TryGetProperty("armed", out var arm)) Telemetry.IsArmed = arm.GetBoolean();
                if (root.TryGetProperty("alt", out var a)) Telemetry.AltitudeM = a.GetDouble();
                if (root.TryGetProperty("speed", out var s)) Telemetry.GroundSpeedMps = s.GetDouble();
                if (root.TryGetProperty("battery", out var b)) Telemetry.BatteryPercent = b.GetInt32();
                if (root.TryGetProperty("lidar_dist", out var ld)) Telemetry.LidarDistanceM = ld.GetDouble();
                if (root.TryGetProperty("ai_tag", out var ai)) Telemetry.AiDetectionText = ai.GetString() ?? Telemetry.AiDetectionText;
                if (root.TryGetProperty("yaw", out var y)) Telemetry.YawDeg = y.GetDouble();
                if (root.TryGetProperty("lat", out var latEl) && root.TryGetProperty("lon", out var lonEl))
                {
                    double latVal = latEl.GetDouble();
                    double lonVal = lonEl.GetDouble();
                    Telemetry.Latitude = latVal;
                    Telemetry.Longitude = lonVal;
                    double hdgVal = root.TryGetProperty("hdg", out var hEl) ? hEl.GetDouble() : Telemetry.YawDeg;
                    GlobalPositionReceived?.Invoke(new GpsFix(latVal, lonVal, Telemetry.AltitudeM, hdgVal, DateTime.UtcNow));
                }
            }
            catch { }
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
            if (_udpClient == null || !Telemetry.IsConnected) return;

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
