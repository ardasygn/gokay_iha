using System.ComponentModel;
using System.Runtime.CompilerServices;

namespace GokayNavControl.Models
{
    public class TelemetryData : INotifyPropertyChanged
    {
        private string _flightMode = "BEKLENİYOR";
        private bool _isArmed = false;
        private double _altitudeM = 0.0;
        private double _climbRateMps = 0.0;
        private double _groundSpeedMps = 0.0;
        private int _batteryPercent = 0;
        private double _batteryVoltage = 0.0;
        private int _satellites = 0;
        private string _gpsStatus = "GPS BEKLENİYOR";
        private bool _hasGpsFix = false;
        private double _latitude = 0.0;
        private double _longitude = 0.0;
        private double _lidarDistanceM = 0.0;
        private bool _hasLidarData = false;
        private string _lidarStatusText = "LiDAR VERİSİ YOK";
        private string _aiDetectionText = "HEDEF ARANIYOR...";
        private double _pitchDeg = 0.0;
        private double _rollDeg = 0.0;
        private double _yawDeg = 0.0;
        private bool _hasHeading = false;
        private bool _isConnected = false;
        private bool _isLinkLost = false;
        private string _connectionStatus = "Bağlantı Bekleniyor";
        private int _pingMs = 0;
        private string _activeModuleMode = "NONE";
        private string _missionPhase = "IDLE";
        private string _controlAuthority = "AUTO_NAV";
        private int _overrideResumeMs = 0;
        private string _lastCommandAckText = "KOMUT YOK";

        public string FlightMode
        {
            get => _flightMode;
            set => SetField(ref _flightMode, value);
        }

        public bool IsArmed
        {
            get => _isArmed;
            set
            {
                if (SetField(ref _isArmed, value))
                {
                    OnPropertyChanged(nameof(ArmStatusText));
                    OnPropertyChanged(nameof(ArmStatusColor));
                }
            }
        }

        public string ArmStatusText => IsArmed ? "ARM EDİLDİ (GÜÇ AKTİF)" : "DİSARM (GÜVENLİ)";
        public string ArmStatusColor => IsArmed ? "#10B981" : "#EF4444";

        public double AltitudeM
        {
            get => _altitudeM;
            set => SetField(ref _altitudeM, value);
        }

        public double ClimbRateMps
        {
            get => _climbRateMps;
            set => SetField(ref _climbRateMps, value);
        }

        public double GroundSpeedMps
        {
            get => _groundSpeedMps;
            set => SetField(ref _groundSpeedMps, value);
        }

        public int BatteryPercent
        {
            get => _batteryPercent;
            set => SetField(ref _batteryPercent, value);
        }

        public double BatteryVoltage
        {
            get => _batteryVoltage;
            set => SetField(ref _batteryVoltage, value);
        }

        public int Satellites
        {
            get => _satellites;
            set => SetField(ref _satellites, value);
        }

        public string GpsStatus
        {
            get => _gpsStatus;
            set => SetField(ref _gpsStatus, value);
        }

        public bool HasGpsFix
        {
            get => _hasGpsFix;
            set => SetField(ref _hasGpsFix, value);
        }

        public double Latitude
        {
            get => _latitude;
            set => SetField(ref _latitude, value);
        }

        public double Longitude
        {
            get => _longitude;
            set => SetField(ref _longitude, value);
        }

        public bool HasLidarData
        {
            get => _hasLidarData;
            set
            {
                if (SetField(ref _hasLidarData, value))
                {
                    RefreshLidarStatusText();
                }
            }
        }

        public double LidarDistanceM
        {
            get => _lidarDistanceM;
            set
            {
                if (SetField(ref _lidarDistanceM, value))
                {
                    RefreshLidarStatusText();
                }
            }
        }

        public void UpdateLidarReading(double distanceM)
        {
            _hasLidarData = true;
            _lidarDistanceM = distanceM;
            OnPropertyChanged(nameof(HasLidarData));
            OnPropertyChanged(nameof(LidarDistanceM));
            RefreshLidarStatusText();
        }

        public void ClearLidarReading()
        {
            _hasLidarData = false;
            _lidarDistanceM = 0.0;
            OnPropertyChanged(nameof(HasLidarData));
            OnPropertyChanged(nameof(LidarDistanceM));
            RefreshLidarStatusText();
        }

        private void RefreshLidarStatusText()
        {
            if (!_hasLidarData)
            {
                LidarStatusText = "LiDAR VERİSİ YOK";
                return;
            }

            if (_lidarDistanceM < 3.5)
            {
                LidarStatusText = $"DİKKAT! YAKIN ENGEL ({_lidarDistanceM:F1} m)";
            }
            else if (_lidarDistanceM < 8.0)
            {
                LidarStatusText = $"ENGEL ALGISI ({_lidarDistanceM:F1} m)";
            }
            else
            {
                LidarStatusText = $"ROTA GÜVENLİ ({_lidarDistanceM:F1} m)";
            }
        }

        public string LidarStatusText
        {
            get => _lidarStatusText;
            set => SetField(ref _lidarStatusText, value);
        }

        public string AiDetectionText
        {
            get => _aiDetectionText;
            set => SetField(ref _aiDetectionText, value);
        }

        public double PitchDeg
        {
            get => _pitchDeg;
            set => SetField(ref _pitchDeg, value);
        }

        public double RollDeg
        {
            get => _rollDeg;
            set => SetField(ref _rollDeg, value);
        }

        public double YawDeg
        {
            get => _yawDeg;
            set => SetField(ref _yawDeg, value);
        }

        public bool HasHeading
        {
            get => _hasHeading;
            set => SetField(ref _hasHeading, value);
        }

        public bool IsConnected
        {
            get => _isConnected;
            set
            {
                if (SetField(ref _isConnected, value))
                {
                    OnPropertyChanged(nameof(ConnectionBadgeColor));
                }
            }
        }

        public bool IsLinkLost
        {
            get => _isLinkLost;
            set
            {
                if (SetField(ref _isLinkLost, value))
                {
                    OnPropertyChanged(nameof(ConnectionBadgeColor));
                    OnPropertyChanged(nameof(LinkAlertText));
                }
            }
        }

        public string LinkAlertText => IsLinkLost
            ? "⚠️ BAĞLANTI KOPTU (>3 sn) — GÜVENLİK DURUMU AKTİF"
            : string.Empty;

        public string ConnectionStatus
        {
            get => _connectionStatus;
            set => SetField(ref _connectionStatus, value);
        }

        public string ConnectionBadgeColor => IsConnected ? "#10B981" : "#EF4444";

        public int PingMs
        {
            get => _pingMs;
            set => SetField(ref _pingMs, value);
        }

        public string ActiveModuleMode
        {
            get => _activeModuleMode;
            set
            {
                string normalized = NormalizeModuleMode(value);
                if (SetField(ref _activeModuleMode, normalized))
                {
                    OnPropertyChanged(nameof(ActiveModuleDisplayText));
                    OnPropertyChanged(nameof(ActiveModuleBadgeColor));
                }
            }
        }

        public string ActiveModuleDisplayText => ActiveModuleMode switch
        {
            "MODE1" => "MODÜL: MODE1",
            "MODE2" => "MODÜL: MODE2",
            "MODE3" => "MODÜL: MODE3",
            _ => "MODÜL: NONE"
        };

        public string ActiveModuleBadgeColor => ActiveModuleMode switch
        {
            "MODE1" => "#22D3EE",
            "MODE2" => "#F59E0B",
            "MODE3" => "#A855F7",
            _ => "#64748B"
        };

        public string MissionPhase
        {
            get => _missionPhase;
            set => SetField(ref _missionPhase, string.IsNullOrWhiteSpace(value) ? "IDLE" : value.Trim());
        }

        public string ControlAuthority
        {
            get => _controlAuthority;
            set
            {
                string normalized = string.IsNullOrWhiteSpace(value) ? "AUTO_NAV" : value.Trim().ToUpperInvariant();
                if (SetField(ref _controlAuthority, normalized))
                {
                    OnPropertyChanged(nameof(ControlAuthorityDisplayText));
                    OnPropertyChanged(nameof(ControlAuthorityBadgeColor));
                    OnPropertyChanged(nameof(IsExternalControlOverride));
                    OnPropertyChanged(nameof(ControlAuthorityBannerText));
                }
            }
        }

        public int OverrideResumeMs
        {
            get => _overrideResumeMs;
            set
            {
                int clamped = value < 0 ? 0 : value;
                if (SetField(ref _overrideResumeMs, clamped))
                {
                    OnPropertyChanged(nameof(ControlAuthorityDisplayText));
                    OnPropertyChanged(nameof(ControlAuthorityBannerText));
                }
            }
        }

        public bool IsExternalControlOverride =>
            ControlAuthority == "EXT_YKI" || ControlAuthority == "COLLISION" || ControlAuthority == "FAILSAFE";

        public string ControlAuthorityDisplayText => ControlAuthority switch
        {
            "EXT_YKI" => OverrideResumeMs > 0
                ? $"⚠ HARİCİ YKI ({OverrideResumeMs / 1000.0:F1}s)"
                : "⚠ HARİCİ YKI",
            "MANUAL" => "KONTROL: MANUEL",
            "COLLISION" => "🛡 ENGEL KAÇINMA",
            "FAILSAFE" => "⛔ FAILSAFE",
            _ => "KONTROL: OTONOM NAV"
        };

        public string ControlAuthorityBadgeColor => ControlAuthority switch
        {
            "EXT_YKI" => "#F59E0B",
            "MANUAL" => "#38BDF8",
            "COLLISION" => "#EF4444",
            "FAILSAFE" => "#DC2626",
            _ => "#10B981"
        };

        public string ControlAuthorityBannerText => ControlAuthority switch
        {
            "EXT_YKI" => OverrideResumeMs > 0
                ? $"⚠ KONTROL HARİCİ YKI'DA — KOMUT KESİLİRSE {OverrideResumeMs / 1000.0:F1} SN SONRA OTONOM NAV KALDIĞI YERDEN DEVAM EDECEK"
                : "⚠ KONTROL HARİCİ YKI'DA — KOMUT KESİLİNCE 2.0 SN SONRA OTONOM NAV KALDIĞI YERDEN DEVAM EDECEK",
            "COLLISION" => "🛡 ENGEL KAÇINMA HAKEMİ AKTİF — ÇARPIŞMA ÖNLEME YÖNLENDİRMESİ",
            "FAILSAFE" => "⛔ GÜVENLİK FAILSAFE DEVREDE — KONTROL KORUMA MODUNDA",
            _ => string.Empty
        };

        public string LastCommandAckText
        {
            get => _lastCommandAckText;
            set => SetField(ref _lastCommandAckText, value);
        }

        public static string NormalizeModuleMode(string? raw)
        {
            if (string.IsNullOrWhiteSpace(raw)) return "NONE";
            return raw.Trim().ToUpperInvariant() switch
            {
                "1" or "MODE1" or "MODE_1" or "MOD1" or "MODUL1" => "MODE1",
                "2" or "MODE2" or "MODE_2" or "MOD2" or "MODUL2" => "MODE2",
                "3" or "MODE3" or "MODE_3" or "MOD3" or "MODUL3" => "MODE3",
                _ => "NONE"
            };
        }

        public event PropertyChangedEventHandler? PropertyChanged;

        protected void OnPropertyChanged([CallerMemberName] string? propertyName = null)
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
        }

        protected bool SetField<T>(ref T field, T value, [CallerMemberName] string? propertyName = null)
        {
            if (EqualityComparer<T>.Default.Equals(field, value)) return false;
            field = value;
            OnPropertyChanged(propertyName);
            return true;
        }
    }
}
