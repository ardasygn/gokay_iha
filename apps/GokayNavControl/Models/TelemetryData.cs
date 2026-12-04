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
        private int _batteryPercent = 100;
        private double _batteryVoltage = 24.8;
        private int _satellites = 14;
        private string _gpsStatus = "3D Fix";
        private double _latitude = -35.363261;
        private double _longitude = 149.165230;
        private double _lidarDistanceM = 99.0;
        private string _lidarStatusText = "TEMİZ (Mesafe > 20m)";
        private string _aiDetectionText = "HEDEF ARANIYOR...";
        private double _pitchDeg = 0.0;
        private double _rollDeg = 0.0;
        private double _yawDeg = 0.0;
        private bool _isConnected = false;
        private string _connectionStatus = "Bağlantı Bekleniyor";
        private int _pingMs = 0;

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

        public double LidarDistanceM
        {
            get => _lidarDistanceM;
            set
            {
                if (SetField(ref _lidarDistanceM, value))
                {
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
